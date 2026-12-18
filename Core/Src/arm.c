//
// arm.c —— 五自由度机械臂
//
// 舵机全部挂在 PCA9685 上（CH11~CH15），STM32 只给"目标脉宽"，
// 真正的平滑由 servo_profile.c 的梯形曲线负责。
//
// 关节映射（逻辑通道 → 物理通道见 config.h 的 SERVO_CH_LIST）：
//
//   逻辑 1 → CH11  车斗仰起/倾倒     右摇杆 上 / 下（模拟量，松手停住）
//   逻辑 2 → CH12  夹爪               L1 张开 / L2 闭合
//   逻辑 3 → CH13  机械臂升降         △ 抬升 / × 下降
//   逻辑 4 → CH14  机械臂前伸/后缩    R2 前伸 / R1 后缩
//   逻辑 5 → CH15  云台（360°连续）   □ 左转 / ○ 右转
//
//   SHARE = 全部回中
//
// 为什么用"增量式"而不是直接给角度：
//   按键只有"按下/松开"两个状态，没有中间值。
//   所以设计成"按住就以固定速率朝一个方向走，松开就停在当前角度"，
//   用户才能把机械臂停在任意位置。
//

#include "config.h"
#include "arm.h"
#include "servo.h"

typedef struct {
    uint8_t  ch;          /* 逻辑通道 0~4，对应 CH11~CH15 */
    uint16_t min_us;
    uint16_t max_us;
    uint16_t home_us;
    uint8_t  mirror;      /* 1 = 对称安装，输出取反 */
    int16_t  pos;
} arm_joint_t;

#define ARM_DUMP    0     /* CH11 车斗 */
#define ARM_GRIP    1     /* CH12 夹爪 */
#define ARM_LIFT    2     /* CH13 机械臂升降 */
#define ARM_EXT     3     /* CH14 机械臂前后 */
#define ARM_PAN     4     /* CH15 云台 */
#define ARM_JOINTS  5

static arm_joint_t J[ARM_JOINTS] = {
    /* ch  min   max   home  mirror  pos */
    {  0, 500, 2500, 1500, 0, 800 },   /* CH11 车斗 */
    {  1, 850, 1750, 1500, 0, 1500 },   /* CH12 夹爪 */
    {  2, 700, 2500, 1500, 0, 1275 },   /* CH13 升降：归中下调 45 度 */
    {  3, 800, 2150, 1500, 0, 1500 },   /* CH14 前后 */
    {  4, 1000, 2000, 1800, 0, 1500 }    /* CH15 云台 360 度，中位实测 1620 */
};

static uint8_t s_slow = 0;          /* 半速开关（OPTIONS 键），对全部关节生效 */

void arm_set_slow(uint8_t on)
{
    s_slow = on ? 1u : 0u;
}

/* 软限位：保证不会发出超出行程的脉宽（保护齿轮的第一道防线） */
static void clamp_pos(arm_joint_t *j)
{
    if (j->pos < (int16_t)j->min_us) j->pos = (int16_t)j->min_us;
    if (j->pos > (int16_t)j->max_us) j->pos = (int16_t)j->max_us;
}

/* 按固定速率移动一段：input 是 -100~+100 的方向，rate 是 us/s */
static void move_joint(uint8_t idx, int32_t input, int32_t rate)
{
    int32_t d;

    if (input == 0) return;

    if (s_slow) rate /= 2;
    d = rate * input / 10000;          /* rate 是 us/s，10ms 周期 → /1000/100 */
    if (d == 0) d = (input > 0) ? 1 : -1;   /* 保证一定能动一点点 */

    J[idx].pos = (int16_t)((int32_t)J[idx].pos + d);
    clamp_pos(&J[idx]);
}

static void apply(void)
{
    uint8_t i;

    for (i = 0; i < ARM_JOINTS; i++) {
        uint16_t us = (uint16_t)J[i].pos;

        if (J[i].mirror) {
            us = (uint16_t)(J[i].min_us + J[i].max_us - us);
        }
        if (J[i].ch == ARM_PAN) {
            servo_set_us_now(J[i].ch, us);      /* 360 度连续舵机：脉宽即转速，不做斜坡 */
        } else {
            servo_set_target_us(J[i].ch, us);
        }
    }
}

void arm_init(void)
{
    uint8_t i;

    for (i = 0; i < ARM_JOINTS; i++) {
        J[i].pos = (int16_t)J[i].home_us;
    }
    apply();
}

void arm_home(void)
{
    uint8_t i;

    for (i = 0; i < ARM_JOINTS; i++) {
        J[i].pos = (int16_t)J[i].home_us;
    }
    apply();
}

/* ============================================================
 * 每 10ms 调用一次
 * ============================================================ */
void arm_update(const rc_frame_t *f)
{
    uint16_t btn = f->btn;
    int32_t  in;

    /* ---- CH11 车斗：右摇杆 上=仰起(+) / 下=倾倒(-) ---- */
    in = f->ry;
    if ((in > -ARM_STICK_DZ) && (in < ARM_STICK_DZ)) {
        in = 0;
    }
    move_joint(ARM_DUMP, in, ARM_STICK_RATE);

    /* ---- CH12 夹爪：L1 张开(+) / L2 闭合(-) ---- */
    in = 0;
    if (btn & BTN_L1)  in -= 100;   /* L1 闭合 */
    if (f->l2 > 128u)  in += 100;   /* L2 张开 */
    move_joint(ARM_GRIP, in, ARM_BTN_RATE);

    /* ---- CH13 升降：△ 抬升(+) / × 下降(-) ---- */
    in = 0;
    if (btn & BTN_TRIANGLE) in += 100;
    if (btn & BTN_CROSS)    in -= 100;
    move_joint(ARM_LIFT, in, ARM_BTN_RATE);

    /* ---- CH14 前后：R2 前伸(+) / R1 后缩(-) ---- */
    in = 0;
    if (btn & BTN_R1)  in -= 100;
    if (f->r2 > 128u)  in += 100;
    move_joint(ARM_EXT, in, ARM_BTN_RATE);

    /* ---- CH13 / CH14 联动限位 ----
     * CH14 前伸超过 ARM_LINK_EXT_START 后，CH13 的最高点按比例下降，
     * 避免机械臂抬得太高撞到车斗。CH14 收回后自动恢复。
     */
    {
        int32_t ext      = (int32_t)J[ARM_EXT].pos;
        int32_t lift_max = (int32_t)J[ARM_LIFT].max_us;

        if (ext > ARM_LINK_EXT_START) {
            lift_max -= (ext - ARM_LINK_EXT_START) * ARM_LINK_LIFT_DROP
                        / ARM_LINK_EXT_SPAN;
        }

        if (lift_max < (int32_t)J[ARM_LIFT].min_us) {
            lift_max = (int32_t)J[ARM_LIFT].min_us;
        }

        if ((int32_t)J[ARM_LIFT].pos > lift_max) {
            J[ARM_LIFT].pos = (int16_t)lift_max;
        }
    }

    /* ---- CH15 云台：360° 连续舵机，只控转速，松开立刻停 ----
     * 1500 = 停；>1500 正转（右），<1500 反转（左）
     * 方向反了就把这两行的 +/- 对调
     */
    {
        uint16_t us = ARM_PAN_STOP_US;
        uint16_t spd = ARM_PAN_SPEED_US;

        if (s_slow) spd = (uint16_t)(spd / 2u);

        if (btn & BTN_SQUARE) us = (uint16_t)(ARM_PAN_STOP_US + spd);  /* □ 左转 */
        if (btn & BTN_CIRCLE) us = (uint16_t)(ARM_PAN_STOP_US - spd);  /* ○ 右转 */

        J[ARM_PAN].pos = (int16_t)us;
        servo_set_us_now(ARM_PAN, us);      /* 按下即转、松开即停 */
    }

    /* ---- SHARE：全部回中 ---- */
    if (btn & BTN_HOME) {
        arm_home();
    }

    apply();
}
