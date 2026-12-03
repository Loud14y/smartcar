# smartcar — 六轮底盘 + 五舵机机械臂

STM32F103C8T6 固件：DS4 手柄 → ESP32（Bluetooth Classic）→ UART 12 字节帧 → STM32 → 6 路 TT 电机 + PCA9685 五路舵机。

## 硬件

| 部件 | 型号 / 数量 |
|---|---|
| 主控 | STM32F103C8T6（蓝板，72 MHz） |
| 电机驱动 | TB6612FNG × 3（每片 A/B 两通道，共 6 路） |
| 舵机驱动 | PCA9685（I2C，16 路） |
| 电池 | 2S 7.4 V 5000 mAh，带保护板 |
| 遥控 | PS4 DualShock 4 + ESP32-WROOM-32（Bluepad32） |
| 底盘 | 4 个 45° 麦轮 + 2 个中间全向轮，6 个 TT 减速电机 |
| 舵机 | MG996R ×2、MG995 ×2、MG90S ×1 + 360° 连续舵机（云台） |

---

## 引脚分配 v3

按 TB6612 模块 8P 排针顺序（GND / PWMB / BIN2 / BIN1 / STBY / AIN1 / AIN2 / PWMA）顺序排布，
让模块能直接压在蓝板排针上，减少飞线。

### 前轴 TB6612 #1

| 模块脚 | STM32 | 用途 |
|---|---|---|
| PWMB | **PA0** | TIM2_CH1，右前 R1 调速 |
| BIN2 | **PA1** | 右前 R1 方向 |
| BIN1 | **PA2** | 右前 R1 方向 |
| STBY | （公共线） | 见下方 STBY |
| AIN1 | **PA4** | 左前 L1 方向 |
| AIN2 | **PA5** | 左前 L1 方向 |
| PWMA | **PA6** | TIM3_CH1，左前 L1 调速 |

> PA3 在这个位置出现，但它被留给 **USART2_RX（ESP32 数据）**，
> 模块的 STBY 脚抽出来做公共线后，这个孔位让 PA3 穿过，不接。

### 中轴 TB6612 #2

| 模块脚 | STM32 | 用途 |
|---|---|---|
| PWMB | **PB6** | TIM4_CH1，右中 R2 调速 |
| BIN2 | **PB5** | 右中 R2 方向 |
| BIN1 | **PB4** | 右中 R2 方向 |
| STBY | **PB3** | 公共 STBY |
| AIN1 | **PA15** | 左中 L2 方向 |
| AIN2 | **PA12** | 左中 L2 方向 |
| PWMA | **PA11** | TIM1_CH4，左中 L2 调速 |

### 后轴 TB6612 #3（3 + 3 分开）

| 模块脚 | STM32 | 用途 |
|---|---|---|
| PWMB | **PB9** | TIM4_CH4，右后 R3 调速 |
| BIN2 | **PB8** | 右后 R3 方向 |
| BIN1 | **PB7** | 右后 R3 方向 |
| AIN1 | **PA7** | 左后 L3 方向 |
| AIN2 | **PB0** | 左后 L3 方向 |
| PWMA | **PB1** | TIM3_CH4，左后 L3 调速 |

### 其它

| 功能 | 引脚 |
|---|---|
| STBY（三片并联一根） | **PB3** |
| PCA9685 | **PB10** = SCL、**PB11** = SDA（I2C2，100 kHz） |
| 调试串口 | USART1 **PA9**(TX) / **PA10**(RX)，115200 |
| 遥控串口 | USART2 **PA3**(RX) ← ESP32 GPIO17，115200 |
| LED | **PC13** |
| SWD | PA13 / PA14 |

### 六路 PWM 汇总（全部 20 kHz）

| 电机 | 定时器 | 引脚 | PSC / ARR |
|---|---|---|---|
| M1 左前 | TIM3_CH1 | PA6 | 3 / 899 |
| M2 右前 | TIM2_CH1 | PA0 | 3 / 899 |
| M3 左中 | TIM1_CH4 | PA11 | 3 / 899 |
| M4 右中 | TIM4_CH1 | PB6 | 3 / 899 |
| M5 左后 | TIM3_CH4 | PB1 | 3 / 899 |
| M6 右后 | TIM4_CH4 | PB9 | 3 / 899 |

`72 MHz / (3+1) / (899+1) = 20 kHz`

> 用到了 4 个定时器（TIM1/2/3/4）。TIM1 是高级定时器，必须置 `BDTR.MOE` 输出才会真的出去 —— 这段在 `motor.c` 里手写了，不依赖 CubeMX。

### 注意事项

- **PA11 / PA12 是 USB D− / D+**，占用后板载 USB 口不可用（SWD 烧录不受影响）
- **PA15 / PB3 / PB4 是 JTAG 脚**，靠 `AFIO->MAPR` 的 SWJ_CFG=010（只留 SWD）释放
- **PB12 ~ PB15 没有定时器通道**，所以 #3 的 A/B 通道只能拆成 3 + 3
- STBY 不要直接接 3.3V，否则急停失灵

---

## 串口协议（12 字节，CRC8 poly 0x07）

```
[0] AA  [1] 55  [2] seq
[3] lx  [4] ly  [5] rx  [6] ry      (-100 ~ +100)
[7] btnL [8] btnH                   (16 位按键位图)
[9] l2  [10] r2                     (0 ~ 255)
[11] crc8 = CRC([2]..[10])
```

---

## 手柄功能

| 按键 | 功能 |
|---|---|
| **左摇杆 ↑↓ / ←→** | 前进后退 / 左右平移（**以车头为正方向**） |
| **十字键 ↑↓ / ←→** | 前进后退 / 左右平移（**以车尾为正方向**，即 180° 镜像） |
| **右摇杆 ←→** | 原地左转 / 右转 |
| **右摇杆 ↑↓** | 车斗仰起 / 倾倒（CH11） |
| **L1 / L2(扳机)** | 夹爪张开 / 闭合（CH12） |
| **R2(扳机) / R1** | 机械臂前伸 / 后缩（CH14） |
| **△ / ×** | 机械臂抬升 / 下降（CH13） |
| **□ / ○** | 云台左转 / 右转（CH15，360° 连续舵机） |
| **L3（按下左摇杆）** | **急停**：六轮滑行停止 |
| **R3（按下右摇杆）** | 刹车：六轮停车 |
| **OPTIONS（按住）** | 半速保护（50%） |
| **SHARE** | 五个舵机全部回中 |

> 十字键的左右也做了镜像（`config.h` 的 `DPAD_MIRROR_LR`）。
> 如果只想"前后反、左右不反"，把 `DPAD_MIRROR_LR` 改成 0。

---

## 串口命令台（USART1，115200）

| 命令 | 作用 |
|---|---|
| `?` | 帮助 |
| `m <1-6> <v>` | 单电机，v = -1000~1000 |
| `a <v>` | 六电机同速 |
| `s` | 滑行停止 |
| `b` | 短路制动 |
| `e` / `d` | 使能 / 切断 STBY |
| `sv <1-5> <p>` | 单舵机，p = -100~100 |
| `st` | 打印状态 |
| `x` | 退出手动，回到遥控 |

> 发过 `m` / `a` / `b` / `sv` 后进入**手动模式**，遥控被完全屏蔽，必须发 `x` 才交回。

---

## 编译与烧录

```bash
# 需要 STM32CubeCLT（含 arm-none-eabi-gcc、CMake、Ninja）
cmake --preset Debug
cmake --build build/Debug
```

```bash
STM32_Programmer_CLI -c port=SWD mode=UR -w build/Debug/smartcar.elf -v -rst
```

资源占用：FLASH 27416 B（41.83%）、RAM 2872 B（14.02%）

---

## 目录结构

```
Core/Inc/config.h        参数中心：引脚、行程、按键、限流
Core/Src/motor.c         六路电机（自配 TIM1~TIM4 + GPIO）
Core/Src/chassis.c       混控矩阵 + 斜坡 + 归一化
Core/Src/arm.c           五关节增量控制
Core/Src/servo.c         舵机目标管理
Core/Src/servo_profile.c 梯形速度曲线
Core/Src/pca9685.c       I2C 舵机驱动芯片
Core/Src/proto.c         12 字节帧解析 + CRC8
Core/Src/app.c           状态机与安全逻辑
Core/Src/console.c       串口命令台
Core/Src/dbg.c           格式化输出
esp32/esp32_ds4_bridge/  ESP32 端固件（DS4 + Bluepad32，发给 STM32 的 12 字节帧）
```

详细的架构说明、设计决策与答辩要点见 **[技术答辩.md](技术答辩.md)**。
