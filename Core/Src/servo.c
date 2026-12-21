#include "config.h"
#include "servo.h"
#include "pca9685.h"
#include "servo_profile.h"

typedef struct {
    servo_prof_t prof;
    int16_t      last_us;
    uint8_t      invert;
} servo_ch_t;

static servo_ch_t s_ch[SERVO_NUM];
static uint8_t    s_ok;
static uint8_t    s_health_cnt;
static uint8_t    s_fail;

/* 逻辑通道 i → PCA9685 物理通道 */
static const uint8_t s_map[SERVO_NUM] = SERVO_CH_LIST;

/* 每一路的行程（us） */
static const uint16_t s_min[SERVO_NUM] = SERVO_MIN_LIST;
static const uint16_t s_mid[SERVO_NUM] = SERVO_MID_LIST;
static const uint16_t s_max[SERVO_NUM] = SERVO_MAX_LIST;

void servo_init(void)
{
    uint8_t i;

    s_ok = pca9685_init();

    for (i = 0; i < SERVO_NUM; i++) {
        s_ch[i].invert  = 0;          /* 某一路反了改成 1 */
        s_ch[i].last_us = (int16_t)s_mid[i];

        servo_prof_init(&s_ch[i].prof, (int32_t)s_mid[i], SERVO_VMAX, SERVO_ACCEL);

        if (s_ok) {
            pca9685_set_us(s_map[i], s_mid[i]);
        }
    }
}

uint8_t servo_ok(void)
{
    return s_ok;
}
/* PCA9685 被电源冲击复位后：重新初始化，并按记忆值重发全部通道 */
static void servo_reinit(void)
{
    uint8_t i;

    if (pca9685_recover() == 0u) {
        return;
    }
    s_ok = 1;
    for (i = 0; i < SERVO_NUM; i++) {
        if (pca9685_set_us(s_map[i], (uint16_t)s_ch[i].prof.pos) == 0u) {
            s_ch[i].last_us = (int16_t)s_ch[i].prof.pos;
        }
    }
}

void servo_set_norm(uint8_t ch, int16_t pos)
{
    int32_t us;

    if (ch >= SERVO_NUM) {
        return;
    }

    if (pos >  100) pos =  100;
    if (pos < -100) pos = -100;

    if (s_ch[ch].invert) {
        pos = -pos;
    }

    if (pos >= 0) {
        us = (int32_t)s_mid[ch] +
             ((int32_t)pos * ((int32_t)s_max[ch] - (int32_t)s_mid[ch])) / 100;
    } else {
        us = (int32_t)s_mid[ch] +
             ((int32_t)pos * ((int32_t)s_mid[ch] - (int32_t)s_min[ch])) / 100;
    }

    servo_prof_set_target(&s_ch[ch].prof, us);
}

void servo_task_10ms(void)
{
    uint8_t i;

    /* 每 500ms 体检一次：PCA9685 被电机冲击拉低复位后自动恢复 */
    s_health_cnt++;
    if (s_health_cnt >= 50u) {
        s_health_cnt = 0;
        if (!s_ok || !pca9685_check()) {
            s_ok = 0;   /* 先停写，避免每次写超时拖慢 10ms 主循环 */
            servo_reinit();
        }
    }
    if (!s_ok) {
        return;
    }

    for (i = 0; i < SERVO_NUM; i++) {
        servo_prof_update(&s_ch[i].prof, 10);

        if (s_ch[i].prof.pos != (int32_t)s_ch[i].last_us) {
            if (pca9685_set_us(s_map[i], (uint16_t)s_ch[i].prof.pos) == 0) {
                s_ch[i].last_us = (int16_t)s_ch[i].prof.pos;
            } else {
                s_fail = 1;
            }
        }
    }

    /* 写失败立刻修总线，不等 500ms 体检 */
    if (s_fail) {
        s_fail = 0;
        s_ok = 0;
        servo_reinit();
    }
}

/* 直接按微秒设置目标（arm 层用），会夹到全局行程内 */
void servo_set_target_us(uint8_t ch, uint16_t us)
{
    if (ch >= SERVO_NUM) {
        return;
    }

    if (us < (int32_t)s_min[ch]) us = (int32_t)s_min[ch];
    if (us > (int32_t)s_max[ch]) us = (int32_t)s_max[ch];

    servo_prof_set_target(&s_ch[ch].prof, (int32_t)us);
}

/* 立刻生效，不走梯形斜坡。360 度连续舵机用它：速度 = 脉宽，不需要"加速过程" */
void servo_set_us_now(uint8_t ch, uint16_t us)
{
    if (ch >= SERVO_NUM) {
        return;
    }

    if (us < s_min[ch]) us = s_min[ch];
    if (us > s_max[ch]) us = s_max[ch];

    /* 把曲线状态直接对齐到目标，避免下一拍 servo_task_10ms 又把它拉回去 */
    s_ch[ch].prof.pos    = (int32_t)us;
    s_ch[ch].prof.vel    = 0;
    s_ch[ch].prof.target = (int32_t)us;

    if (s_ok && s_ch[ch].last_us != (int16_t)us) {
        if (pca9685_set_us(s_map[ch], us) == 0) {
            s_ch[ch].last_us = (int16_t)us;
        } else {
            s_fail = 1;
        }
    }
}

int16_t servo_get_us(uint8_t ch)
{
    if (ch >= SERVO_NUM) {
        return -1;
    }
    return (int16_t)s_ch[ch].prof.pos;
}

/* 按标准 180 度舵机换算：1000us=0 度，1500us=90 度，2000us=180 度
 * 与 config.h 里人为收窄的 SERVO_MIN/MAX_LIST 无关，方便肉眼判断机械位置 */
int16_t servo_get_deg(uint8_t ch)
{
    int32_t us, deg;

    if (ch >= SERVO_NUM) {
        return -1;
    }

    us  = s_ch[ch].prof.pos;
    deg = (us - 1000) * 180 / 1000;

    if (deg < 0)   deg = 0;
    if (deg > 180) deg = 180;

    return (int16_t)deg;
}
