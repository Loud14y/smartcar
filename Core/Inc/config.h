//
// config.h —— 全工程唯一的参数中心
// 改引脚、改方向、改行程、改按键，都只改这一个文件
//
// 引脚分配依据《六轮工程车·引脚分配 v3》：
// 按 TB6612 模块 8P 排针顺序（GND/PWMB/BIN2/BIN1/STBY/AIN1/AIN2/PWMA）顺序排布，
// 让模块能直接压在蓝板排针上，减少飞线。
//

#ifndef CONFIG_H
#define CONFIG_H

#include "main.h"

/* ============================================================
 * 电机 M1：左前 L1（TB6612 #1 的 A 通道，前轴）
 * ============================================================ */
#define M1_PWM_TIM     TIM3
#define M1_PWM_CH      1
#define M1_PWM_PORT    GPIOA
#define M1_PWM_PIN     GPIO_PIN_6
#define M1_IN1_PORT    GPIOA
#define M1_IN1_PIN     GPIO_PIN_4
#define M1_IN2_PORT    GPIOA
#define M1_IN2_PIN     GPIO_PIN_5
#define M1_INVERT      0

/* ============================================================
 * 电机 M2：右前 R1（TB6612 #1 的 B 通道，前轴）
 * ============================================================ */
#define M2_PWM_TIM     TIM2
#define M2_PWM_CH      1
#define M2_PWM_PORT    GPIOA
#define M2_PWM_PIN     GPIO_PIN_0
#define M2_IN1_PORT    GPIOA
#define M2_IN1_PIN     GPIO_PIN_2
#define M2_IN2_PORT    GPIOA
#define M2_IN2_PIN     GPIO_PIN_1
#define M2_INVERT      1

/* ============================================================
 * 电机 M3：左中 L2（TB6612 #2 的 A 通道，中轴）
 * ============================================================ */
#define M3_PWM_TIM     TIM1
#define M3_PWM_CH      4
#define M3_PWM_PORT    GPIOA
#define M3_PWM_PIN     GPIO_PIN_11
#define M3_IN1_PORT    GPIOA
#define M3_IN1_PIN     GPIO_PIN_15
#define M3_IN2_PORT    GPIOA
#define M3_IN2_PIN     GPIO_PIN_12
#define M3_INVERT      0

/* ============================================================
 * 电机 M4：右中 R2（TB6612 #2 的 B 通道，中轴）
 * ============================================================ */
#define M4_PWM_TIM     TIM4
#define M4_PWM_CH      1
#define M4_PWM_PORT    GPIOB
#define M4_PWM_PIN     GPIO_PIN_6
#define M4_IN1_PORT    GPIOB
#define M4_IN1_PIN     GPIO_PIN_4
#define M4_IN2_PORT    GPIOB
#define M4_IN2_PIN     GPIO_PIN_5
#define M4_INVERT      0

/* ============================================================
 * 电机 M5：左后 L3（TB6612 #3 的 A 通道，后轴）
 * ============================================================ */
#define M5_PWM_TIM     TIM3
#define M5_PWM_CH      4
#define M5_PWM_PORT    GPIOB
#define M5_PWM_PIN     GPIO_PIN_1
#define M5_IN1_PORT    GPIOA
#define M5_IN1_PIN     GPIO_PIN_7
#define M5_IN2_PORT    GPIOB
#define M5_IN2_PIN     GPIO_PIN_0
#define M5_INVERT      0

/* ============================================================
 * 电机 M6：右后 R3（TB6612 #3 的 B 通道，后轴）
 * ============================================================ */
#define M6_PWM_TIM     TIM4
#define M6_PWM_CH      4
#define M6_PWM_PORT    GPIOB
#define M6_PWM_PIN     GPIO_PIN_9
#define M6_IN1_PORT    GPIOB
#define M6_IN1_PIN     GPIO_PIN_7
#define M6_IN2_PORT    GPIOB
#define M6_IN2_PIN     GPIO_PIN_8
#define M6_INVERT      1

/* ============================================================
 * 公共：三片 TB6612 的 STBY 并联到 PB3（一根串三片）
 * 不要把 STBY 直接接 3.3V，否则急停/断电功能失效
 * ============================================================ */
#define MOTOR_STBY_PORT   GPIOB
#define MOTOR_STBY_PIN    GPIO_PIN_3

/* 最小占空比（千分比）。0 = 关闭；低速不起转时改成 40~60 */
#define MOTOR_MIN_DUTY    0

/* 六路 PWM 统一 20 kHz：72MHz / (PSC+1) / (ARR+1) = 72M/4/900 */
#define MOTOR_PWM_PSC     3
#define MOTOR_PWM_ARR     899

/* ============================================================
 * 底盘运动学参数
 * ============================================================ */
#define CHASSIS_ACCEL        60    /* 每 10ms 允许变化量（满量程 1000） */
#define CHASSIS_OMEGA_GAIN   800   /* 旋转权重，实车再调 */
#define CHASSIS_MAX          1000

#define DPAD_MIRROR_LR       1

/* ============================================================
 * 舵机
 * ============================================================ */
#define SERVO_NUM         5

/* 舵机逻辑通道 1~5 → PCA9685 物理输出通道 */
#define SERVO_CH_LIST   { 11, 12, 13, 14, 15 }

/* 每一路的行程（us），顺序与 SERVO_CH_LIST 一致
 *   CH11~CH14 = 180 度舵机 -> 1000/1500/1900
 *   CH15      = 360 度连续舵机 -> 1000/1500/2000（1500 停止）
 */
#define SERVO_MIN_LIST   { 1150, 1000, 700, 800, 1000 }
#define SERVO_MID_LIST   { 1900, 1930, 1500, 1500, 1700}
#define SERVO_MAX_LIST   { 2500, 1930, 2190, 1800 , 2000 }
#define SERVO_MIN_US      1000
#define SERVO_MID_US      1500
#define SERVO_MAX_US      2000
#define SERVO_VMAX        800     /* us/s */
#define SERVO_ACCEL       4000    /* us/s^2 */

#define PCA9685_I2C_ADDR  0x40
#define PCA9685_PWM_HZ    50

/* ============================================================
 * 安全
 * ============================================================ */
#define APP_TIMEOUT_MS    200

/* 12 字节帧按键位（必须和 esp32_ds4_bridge.ino 的 build_buttons 一致） */
#define BTN_SQUARE      0x0001u   /* □ */
#define BTN_CROSS       0x0002u   /* × */
#define BTN_CIRCLE      0x0004u   /* ○ */
#define BTN_TRIANGLE    0x0008u   /* △ */
#define BTN_L1          0x0010u
#define BTN_R1          0x0020u
#define BTN_L3          0x0040u   /* 按下左摇杆 */
#define BTN_R3          0x0080u   /* 按下右摇杆 */
#define BTN_SHARE       0x0100u
#define BTN_OPTIONS     0x0200u
#define BTN_PS          0x0400u
#define BTN_DPAD_UP     0x0800u
#define BTN_DPAD_DOWN   0x1000u
#define BTN_DPAD_LEFT   0x2000u
#define BTN_DPAD_RIGHT  0x4000u

/* 功能键分配（想换键只改这四行） */
#define BTN_ESTOP       BTN_L3      /* 急停：按下左摇杆 */
#define BTN_BRAKE       BTN_R3      /* 刹车：按下右摇杆 */
#define BTN_HALF        BTN_OPTIONS /* 半速：点按切换（按一下半速，再按一下恢复） */

/* 机械臂动作速率 */
#define ARM_STICK_DZ     8
#define ARM_STICK_RATE   1500    /* us/s */
#define ARM_BTN_RATE     800     /* us/s */

/* 云台是 360 度连续旋转舵机：脉宽 = 转速，停点因个体/电压而异 */
#define ARM_PAN_STOP_US    1700
#define ARM_PAN_SPEED_US   120    /* 偏离停点的幅度，越大转越快 */

/* 半速（OPTIONS 点按）时云台的偏移幅度。
 * 连续舵机：速度 = 脉宽偏离停点多少，偏移小于死区就完全不转。
 * 所以半速不用"除以 2"，而是一个独立的、高于死区的固定偏移；
 * 先用 pz 把零点校准到两个方向都正常，再调这个值决定慢速档多快。 */
#define ARM_PAN_SLOW_US   70    /* 半速档偏移（us），太小会不动，太大会太快 */

/* ---------------- CH13 / CH14 联动电子限位 ----------------
 * CH14（前后）越往前伸，机械臂越容易顶到车斗，所以 CH13（升降）的
 * 允许最高点跟着线性降低：
 *     CH14 <= 1500  ->  CH13 上限 = 2000（正常）
 *     CH14 =  1900  ->  CH13 上限 =  850
 * 中间线性插值。CH14 回到 1500 以下时自动恢复。
 */
#define ARM_LINK_EXT_START  1600   /* CH14 超过这个值开始联动 */
#define ARM_LINK_EXT_SPAN    250   /* 1500 -> 1900 的跨度（us） */
#define ARM_LINK_LIFT_DROP  1350   /* 这段跨度内 CH13 上限下降量（2000 -> 850） */

#endif /* CONFIG_H */
