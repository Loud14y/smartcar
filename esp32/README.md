# esp32/ —— 手柄接收端固件

DS4 手柄 → Bluetooth Classic → ESP32 → UART 12 字节帧 → STM32。

## 文件

```
esp32_ds4_bridge/
└── esp32_ds4_bridge.ino      Arduino 工程（294 行，713089 B / 54%）
```

## 开发环境

| 项 | 版本 / 路径 |
|---|---|
| Arduino IDE | 2.x（`D:\tools\Arduino_ide\Arduino IDE\Arduino IDE.exe`） |
| 开发板包 | **`esp32_bluepad32` 4.1.0**（Ricardo Quesada） |
| 工具链 | xtensa-esp32-elf-gcc **esp-2021r2-patch5 8.4.0** |
| 开发板 | `ESP32 Arduino + Bluepad32` → **ESP32 Dev Module** |

> ⚠️ **不能用库管理器里的 "Bluepad32 for NINA-W10 boards"** —— 那个是给 u-blox NINA 模块（Nano 33 IoT）用的，没有蓝牙经典协议栈，ESP32 上用不了。
> 正确的做法是装**开发板支持包** `esp32_bluepad32`。

## 它做四件事

1. `BP32.update()` 收手柄数据
2. 读摇杆 / 按键 / 扳机
3. 拼 12 字节帧 + CRC8（poly 0x07）
4. `Serial2.write()` 发给 STM32

## 接线

| ESP32 | 方向 | STM32 |
|---|---|---|
| **GPIO17**（TX2） | → | **PA3**（USART2_RX） |
| GND | — | GND（必须共地） |
| VIN | ← | 5V（或独立 USB 供电） |

> **GPIO16（RX2）不用接** —— STM32 不回数据。

## 帧格式（与 STM32 侧逐字节一致）

```
[0] AA  [1] 55  [2] seq
[3] lx  [4] ly  [5] rx  [6] ry      (-100 ~ +100)
[7] btnL [8] btnH                   (16 位按键位图)
[9] l2  [10] r2                     (0 ~ 255)
[11] crc8 = CRC([2]..[10])          (poly 0x07, init 0x00)
```

## 按键位图（16 位，已全部用满）

| 位 | 掩码 | 手柄键 |
|---|---|---|
| 0 | 0x0001 | □ |
| 1 | 0x0002 | × |
| 2 | 0x0004 | ○ |
| 3 | 0x0008 | △ |
| 4 | 0x0010 | L1 |
| 5 | 0x0020 | R1 |
| 6 | 0x0040 | L3（按左摇杆） |
| 7 | 0x0080 | R3（按右摇杆） |
| 8 | 0x0100 | SHARE |
| 9 | 0x0200 | OPTIONS |
| 10 | 0x0400 | PS |
| 11 | 0x0800 | 十字 上 |
| 12 | 0x1000 | 十字 下 |
| 13 | 0x2000 | 十字 左 |
| 14 | 0x4000 | 十字 右 |
| 15 | 0x8000 | 备用 |

## 可调参数（在 .ino 顶部）

| 宏 | 默认 | 说明 |
|---|---|---|
| `PIN_UART_TX` | 17 | 发给 STM32 的脚 |
| `PIN_UART_RX` | 16 | 不用 |
| `INVERT_Y` | 1 | 左摇杆上下取反 |
| `INVERT_X` | 0 | 左摇杆左右取反 |
| `DEADZONE` | 15 | 摇杆死区（%） |
| `SEND_HZ` | 50 | 发送频率 |
| `FORGET_KEYS_ON_BOOT` | **0** | 0 = 上电自动连回上次的手柄（**装车必须 0**） |

## 编译上传

```bash
# 用 arduino-cli（比 IDE 快）
arduino-cli compile --fqbn esp32-bluepad32:esp32:esp32 \
  --upload -p COM7 esp32_ds4_bridge
```

## 配对

**按住 PS + SHARE 约 3 秒**，直到手柄灯条**双闪**，松手。

连上后串口会打印：

```
[OK] 手柄已连接! 槽位 0
     型号: DualShock 4
     电量: 85%
```

## 调试

串口 115200，每 200 ms 打印一行：

```
[PAD] ly=  +0 rx=  +0 l2=  0 r2=  0 btn=0000
[TX ] AA 55 07 00 2D 00 00 00 00 00 00 89
```

`[TX ]` 是真正发出去的 12 字节，可以直接和 STM32 侧对账。
