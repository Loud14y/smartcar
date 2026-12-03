/**
 * esp32_ds4_bridge.ino  ——  PS4 DualShock 4 → STM32 遥控桥
 * ============================================================================
 *  硬件：ESP32-WROOM-32 / DevKit V1（必须有蓝牙经典，C3/S3 不行）
 *  固件：Arduino IDE + ESP32 core + Bluepad32 库
 *  作用：连 DS4 → 读摇杆/扳机/按键 → 打包成 12 字节帧 → UART2 发给 STM32
 *
 *  接线（和 STM32F103C8T6 对接，4 根线）：
 *  ┌─────────────┬──────────────┬─────────────┐
 *  │ ESP32       │ 方向         │ STM32       │
 *  ├─────────────┼──────────────┼─────────────┤
 *  │ GPIO17 TX2  │ ──────────▶  │ PA3 USART2_RX │
 *  │ GPIO16 RX2  │ ◀──────────  │ PA2 USART2_TX │
 *  │ GND         │ ──────────   │ GND         │
 *  │ 5V          │ 独立降压供电 │ (不要从这里取电) │
 *  └─────────────┴──────────────┴─────────────┘
 *
 *  ★ ESP32 供电：现在在电脑上调，用 USB 线就行。
 *    装车后必须用独立 5V 降压，绝对不要从 STM32 的 5V 引脚取电
 *    （ESP32 发射瞬间要 500 mA，会把 STM32 拉复位）。
 *
 *  三个输出通道（同时都有，互不影响）：
 *    1. Serial（USB，GPIO1）  —— 人看的调试打印
 *    2. Serial2（GPIO17）     —— 给 STM32 的二进制帧
 *    3. 板载 LED              —— 连上 = 常亮，未连 = 慢闪
 * ============================================================================
 */

#include <Bluepad32.h>

/* ======================== 你可以改的配置 ======================== */

/* 板载 LED 引脚：WROOM-32 DevKit 是 GPIO2。
 * 有些板子/新版 core 里没定义 LED_BUILTIN，这里兜个底。 */
#ifndef LED_BUILTIN
#define LED_BUILTIN   2
#endif

/* 串口引脚（WROOM-32 默认，一般不用改） */
#define PIN_UART_TX   17        /* ESP32 TX2 → STM32 PA3 (RX) */
#define PIN_UART_RX   16        /* ESP32 RX2 ← STM32 PA2 (TX)，我们只发不收 */

/* 摇杆方向：装车后如果前后/左右反了，把对应项改成 0 */
#define INVERT_Y      1         /* DS4 摇杆往上推，axisY 是负数；翻正让"前"为正 */
#define INVERT_X      0         /* 左右反了改成 1 */

/* 摇杆死区：DS4 中位有 ±20 左右的漂移，这个范围内的值强制归零 */
#define DEADZONE      15

/* 发送频率（Hz）。50 Hz = 20 ms 一帧，和 STM32 的 200 ms 超时匹配 */
#define SEND_HZ       50

/* 急停按键：用 DS4 的 □ 键。
 * Bluepad32 4.x 把 DS4 的按键映射成 Xbox 布局：
 *     DS4 □  →  ctl->x()
 *     DS4 ×  →  ctl->a()
 *     DS4 ○  →  ctl->b()
 *     DS4 △  →  ctl->y()
 * 注意：Bluepad32 4.x 里【没有】BP32_BUTTON_xxx 这种宏，
 * 只能用 build_buttons() 里 ctl->x() 那一类查询函数。
 * 这段代码已在真机上用 arduino-cli 编译通过。 */

/* 记住配对（装车必须为 0）：
 *   0 = 上电自动连回上次的手柄，不用重新配对
 *   1 = 每次上电清空配对，强制按 PS+SHARE 重新配（只用于调试） */
#define FORGET_KEYS_ON_BOOT   0
/* ================================================================ */

static ControllerPtr myControllers[BP32_MAX_GAMEPADS];

static uint32_t s_seq        = 0;
static uint32_t s_last_send  = 0;
static uint32_t s_last_print = 0;
static uint32_t s_last_blink = 0;
static bool     s_led_on     = false;

/* ------------------------------------------------------------------
 * CRC-8：多项式 0x07，初值 0x00
 * 必须和 STM32 那边 rc_protocol.c 里的 rc_crc8() 一模一样
 * ------------------------------------------------------------------ */
static uint8_t crc8(const uint8_t *data, uint16_t len)
{
    uint8_t crc = 0x00;
    while (len--) {
        crc ^= *data++;
        for (uint8_t i = 0; i < 8; i++) {
            crc = (crc & 0x80u) ? (uint8_t)((crc << 1) ^ 0x07u)
                                : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

/* ------------------------------------------------------------------
 * 把 -512~511 的原始值映射成 -100~100，并加死区
 * ------------------------------------------------------------------ */
static int8_t axis_to_pct(int32_t raw, bool invert)
{
    int32_t v = raw;

    if (v > 511)  v = 511;
    if (v < -512) v = -512;

    if (invert) v = -v;

    /* 死区 */
    if (v > -DEADZONE && v < DEADZONE) return 0;

    /* -512..511 → -100..100（整数运算，不用 float） */
    int32_t pct = (v * 100) / 512;
    if (pct > 100)  pct = 100;
    if (pct < -100) pct = -100;
    return (int8_t)pct;
}

/* ------------------------------------------------------------------
 * 按键：把 Bluepad32 的位图翻译成我们自己的 16 位定义
 * ------------------------------------------------------------------
 *  bit0 □   bit1 ×   bit2 ○   bit3 △
 *  bit4 L1  bit5 R1  bit6 L3  bit7 R3
 *  bit8 SHARE  bit9 OPTIONS  bit10 PS
 *  bit11 十字上  bit12 十字下  bit13 十字左  bit14 十字右
 * ------------------------------------------------------------------ */
static uint16_t build_buttons(ControllerPtr ctl)
{
    /* 想换急停键？改 0x0001 这一行对应哪个 ctl->xxx() 就行。 */
    uint8_t dp = ctl->dpad();   /* 十字键位图：上=0x01 下=0x02 右=0x04 左=0x08 */
    uint16_t b = 0;

    if (ctl->x())          b |= 0x0001;   /* □   */
    if (ctl->a())          b |= 0x0002;   /* ×   */
    if (ctl->b())          b |= 0x0004;   /* ○   */
    if (ctl->y())          b |= 0x0008;   /* △   */
    if (ctl->l1())         b |= 0x0010;   /* L1  */
    if (ctl->r1())         b |= 0x0020;   /* R1  */
    if (ctl->thumbL())     b |= 0x0040;   /* L3  */
    if (ctl->thumbR())     b |= 0x0080;   /* R3  */
    if (ctl->miscSelect()) b |= 0x0100;   /* SHARE   */
    if (ctl->miscStart())  b |= 0x0200;   /* OPTIONS */
    if (ctl->miscSystem()) b |= 0x0400;   /* PS      */
    if (dp & 0x01)         b |= 0x0800;   /* 十字 上 */
    if (dp & 0x02)         b |= 0x1000;   /* 十字 下 */
    if (dp & 0x08)         b |= 0x2000;   /* 十字 左 */
    if (dp & 0x04)         b |= 0x4000;   /* 十字 右 */
    return b;
}

/* ------------------------------------------------------------------
 * 组帧并发送
 * ------------------------------------------------------------------
 * [0]AA [1]55 [2]seq [3]lx [4]ly [5]rx [6]ry
 * [7]btnL [8]btnH [9]l2 [10]r2 [11]crc8(对[2]..[10])
 * ------------------------------------------------------------------ */
static void send_frame(ControllerPtr ctl)
{
    uint8_t  f[12];
    int8_t   lx, ly, rx, ry;
    uint16_t btn;
    uint8_t  l2, r2;

    lx = axis_to_pct(ctl->axisX(),  INVERT_X != 0);
    ly = axis_to_pct(ctl->axisY(),  INVERT_Y != 0);
    rx = axis_to_pct(ctl->axisRX(), INVERT_X != 0);
    ry = axis_to_pct(ctl->axisRY(), INVERT_Y != 0);

    btn = build_buttons(ctl);

    /* DS4 扳机原始值 0~1023，压缩到 0~255 */
    l2 = (uint8_t)(ctl->brake()    / 4);
    r2 = (uint8_t)(ctl->throttle() / 4);

    f[0]  = 0xAA;
    f[1]  = 0x55;
    f[2]  = (uint8_t)(s_seq++);
    f[3]  = (uint8_t)lx;
    f[4]  = (uint8_t)ly;
    f[5]  = (uint8_t)rx;
    f[6]  = (uint8_t)ry;
    f[7]  = (uint8_t)(btn & 0xFF);
    f[8]  = (uint8_t)(btn >> 8);
    f[9]  = l2;
    f[10] = r2;
    f[11] = crc8(&f[2], 9);

    Serial2.write(f, sizeof(f));

    /* 每 200 ms 打一次，方便你肉眼核对 */
    uint32_t now = millis();
    if (now - s_last_print >= 200) {
        s_last_print = now;
        Serial.printf("[PAD] ly=%+4d rx=%+4d l2=%3d r2=%3d btn=%04X\r\n",
                      ly, rx, l2, r2, btn);
        Serial.printf("[TX ] ");
        for (uint8_t i = 0; i < sizeof(f); i++) {
            Serial.printf("%02X ", f[i]);
        }
        Serial.printf("\r\n");
    }
}

/* ------------------------------------------------------------------ */
void onConnectedController(ControllerPtr ctl)
{
    for (int i = 0; i < BP32_MAX_GAMEPADS; i++) {
        if (myControllers[i] == nullptr) {
            myControllers[i] = ctl;
            Serial.printf("\r\n[OK] 手柄已连接! 槽位 %d\r\n", i);
            Serial.printf("     型号: %s\r\n",
                          ctl->getModelName().c_str());
            Serial.printf("     电量: %d%%\r\n", ctl->battery());
            ctl->setPlayerLEDs(0x01);
            ctl->playDualRumble(0, 250, 0x80, 0x40);


            return;
        }
    }
    Serial.println("[!!] 没有空槽位了");
}

void onDisconnectedController(ControllerPtr ctl)
{
    for (int i = 0; i < BP32_MAX_GAMEPADS; i++) {
        if (myControllers[i] == ctl) {
            myControllers[i] = nullptr;
            Serial.printf("\r\n[--] 手柄断开 (槽位 %d)\r\n", i);

        }
    }
}

/* ------------------------------------------------------------------ */
void setup()
{
    Serial.begin(115200);
    delay(300);

    Serial.println();
    Serial.println("=====================================");
    Serial.println("  DS4 -> STM32 遥控桥  (Bluepad32)");
    Serial.println("=====================================");

    /* UART2：115200 8N1，TX=GPIO17，RX=GPIO16 */
    Serial2.begin(115200, SERIAL_8N1, PIN_UART_RX, PIN_UART_TX);
    Serial.println("UART2 已启动: TX=GPIO17 -> STM32 PA3");

#if FORGET_KEYS_ON_BOOT
    Serial.println("清除配对信息 (调好后把这行注释掉)");
    BP32.forgetBluetoothKeys();
#endif

    BP32.setup(&onConnectedController, &onDisconnectedController);
    BP32.enableNewBluetoothConnections(true);

    Serial.println();
    Serial.println("等待手柄... 请【同时按住 PS 键 + SHARE 键】约 3 秒,");
    Serial.println("直到灯条【双闪】再松手。");
    Serial.println();
}

void loop()
{
    /* 每次 update() 返回 true 表示这一轮有数据更新 */
    bool updated = BP32.update();

    if (updated) {
        for (int i = 0; i < BP32_MAX_GAMEPADS; i++) {

            ControllerPtr ctl = myControllers[i];
            if (ctl == nullptr)            continue;
            if (!ctl->isConnected())       continue;
            if (!ctl->isGamepad())         continue;

            uint32_t now = millis();
            if (now - s_last_send >= (1000u / SEND_HZ)) {
                s_last_send = now;
                send_frame(ctl);
            }
        }
    }

    /* 状态灯：连上常亮，没连上慢闪 */
    bool connected = (myControllers[0] != nullptr);
    if (connected) {
        digitalWrite(LED_BUILTIN, HIGH);
    } else if (millis() - s_last_blink >= 500) {
        s_last_blink = millis();
        s_led_on = !s_led_on;
        digitalWrite(LED_BUILTIN, s_led_on ? HIGH : LOW);
    }

    /* 让出 CPU 给蓝牙协议栈，这个延时不能删 */
    delay(1);
}
