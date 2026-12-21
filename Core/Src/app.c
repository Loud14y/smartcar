#include "config.h"
#include "app.h"
#include "chassis.h"
#include "servo.h"
#include "arm.h"

static rc_frame_t s_isr_frame;
static volatile uint32_t s_last_ms;
static volatile uint8_t  s_frame_new;
static uint8_t           s_have_frame;
static uint8_t           s_manual;

/* OPTIONS 半速：点按翻转（tap on / tap off） */
static uint8_t           s_half;       /* 0 = 全速，1 = 半速 */
static uint8_t           s_opt_prev;   /* 上一拍的 OPTIONS 状态，做边沿检测 */

static rc_frame_t  s_frame;
static app_state_t s_state;

void app_init(void)
{
    s_last_ms    = 0;
    s_frame_new  = 0;
    s_have_frame = 0;
    s_manual     = 0;
    s_half       = 0;
    s_opt_prev   = 0;
    s_state      = APP_FAILSAFE;
}

void app_set_manual(uint8_t on)
{
    s_manual = on;
    if (on) {
        chassis_stop();
        arm_safe();
    }
}

/* 中断里调用：只存副本，不做任何计算 */
void app_on_frame(const rc_frame_t *f, uint32_t now)
{
    s_isr_frame = *f;
    s_last_ms   = now;
    s_frame_new = 1;
}

/* ------------------------------------------------------------
 * 10ms 任务：状态机 → 摇杆解析 → 底盘混控 → 机械臂
 * ------------------------------------------------------------ */
void app_task_10ms(uint32_t now)
{
    int32_t vx, vy, w, scale;

    /* 中断 → 主循环的安全交接，12 字节整体拷贝要在关中断下完成 */
    if (s_frame_new) {
        __disable_irq();
        s_frame = s_isr_frame;
        s_frame_new = 0;
        __enable_irq();
        s_have_frame = 1;
    }

    /* 手动模式：遥控全部失效，只让舵机把已有目标走完 */
    if (s_manual) {
        servo_task_10ms();
        return;
    }

    /* ---- OPTIONS 点按开关：只在按下的那一拍翻转一次 ---- */
    if (s_have_frame && ((uint32_t)(now - s_last_ms) <= APP_TIMEOUT_MS)) {
        if (s_frame.btn & BTN_HALF) {
            if (!s_opt_prev) {
                s_half = (uint8_t)(s_half ? 0u : 1u);
            }
            s_opt_prev = 1u;
        } else {
            s_opt_prev = 0u;
        }
    } else {
        s_opt_prev = 0u;
    }
    arm_set_slow(s_half);

    if ((!s_have_frame) ||
        ((uint32_t)(now - s_last_ms) > APP_TIMEOUT_MS)) {
        /* 断线/从未收到：最危险，优先级最高 */
        chassis_stop();
        arm_safe();
        s_state = APP_FAILSAFE;
    } else if (s_frame.btn & BTN_ESTOP) {
        chassis_stop();
        arm_safe();
        s_state = APP_ESTOP;
    } else if (s_frame.btn & BTN_BRAKE) {
        chassis_stop();
        arm_safe();
        s_state = APP_BRAKE;
    } else {
        /* ---- 左摇杆：操控方向即车头正方向 ---- */
        vx =  (int32_t)s_frame.ly * 10;      /* 上推 = 前进 */
        vy = -(int32_t)s_frame.lx * 10;      /* 右推 = 右移（vy 正方向是左） */

        /* ---- 十字键：以车尾为正方向 ---- */
        {
            int32_t dv = 0;
            int32_t dh = 0;

            if (s_frame.btn & BTN_DPAD_UP)    dv += 1;
            if (s_frame.btn & BTN_DPAD_DOWN)  dv -= 1;
            if (s_frame.btn & BTN_DPAD_RIGHT) dh += 1;
            if (s_frame.btn & BTN_DPAD_LEFT)  dh -= 1;

            if ((dv != 0) || (dh != 0)) {
                vx = -dv * 1000;             /* 十字上 = 后退 */
#if DPAD_MIRROR_LR
                vy = dh * 1000;              /* 十字右 = 左移（180° 镜像） */
#else
                vy = -dh * 1000;             /* 左右与左摇杆一致 */
#endif
            }
        }

        /* ---- 右摇杆左右：原地转向 ---- */
        w = -(int32_t)s_frame.rx * 10;   /* 右推 = 右转（已按实车对调） */

        /* ---- OPTIONS 半速（已改为点按开关） ---- */
        scale = s_half ? 500 : 1000;

        chassis_set((int16_t)(vx * scale / 1000),
                    (int16_t)(vy * scale / 1000),
                    (int16_t)(w  * scale / 1000));
        chassis_task_10ms();

        arm_update(&s_frame);

        s_state = APP_RUN;
    }

    /* 舵机无论如何都要推进（急停时保持当前姿态，不会突然掉下来） */
    servo_task_10ms();
}

app_state_t app_state(void)
{
    return s_state;
}

/* 是否处于手动模式（串口命令台接管） */
uint8_t app_manual(void)
{
    return s_manual;
}
