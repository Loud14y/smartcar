//
// motor.c —— 六路电机驱动（TB6612FNG × 3）
//
// 这一层把"要转多快、往哪转"翻译成 GPIO 方向电平 + 定时器 CCR。
// 定时器和 GPIO 全部在这里自己配（不依赖 CubeMX 的 TIM3/TIM4 配置），
// 因为六路 PWM 分散在 TIM1/TIM2/TIM3/TIM4 四个定时器上，
// 在 CubeMX 里点太多次，不如代码里一次写清楚。
//

#include "main.h"
#include "config.h"
#include "motor.h"

/* ------------------------------------------------------------
 * 硬件描述表（编译期常量，不占 RAM）
 * ------------------------------------------------------------ */
typedef struct {
    TIM_TypeDef  *tim;
    uint8_t       ch;
    GPIO_TypeDef *pwm_port;
    uint16_t      pwm_pin;
    GPIO_TypeDef *in1_port;
    uint16_t      in1_pin;
    GPIO_TypeDef *in2_port;
    uint16_t      in2_pin;
    uint8_t       invert;
} motor_hw_t;

static const motor_hw_t HW[MOTOR_NUM] = {
    /*             TIM       CH  PWM端口   PWM脚          IN1端口  IN1脚            IN2端口  IN2脚            INV */
    { M1_PWM_TIM, M1_PWM_CH, M1_PWM_PORT, M1_PWM_PIN, M1_IN1_PORT, M1_IN1_PIN, M1_IN2_PORT, M1_IN2_PIN, M1_INVERT },
    { M2_PWM_TIM, M2_PWM_CH, M2_PWM_PORT, M2_PWM_PIN, M2_IN1_PORT, M2_IN1_PIN, M2_IN2_PORT, M2_IN2_PIN, M2_INVERT },
    { M3_PWM_TIM, M3_PWM_CH, M3_PWM_PORT, M3_PWM_PIN, M3_IN1_PORT, M3_IN1_PIN, M3_IN2_PORT, M3_IN2_PIN, M3_INVERT },
    { M4_PWM_TIM, M4_PWM_CH, M4_PWM_PORT, M4_PWM_PIN, M4_IN1_PORT, M4_IN1_PIN, M4_IN2_PORT, M4_IN2_PIN, M4_INVERT },
    { M5_PWM_TIM, M5_PWM_CH, M5_PWM_PORT, M5_PWM_PIN, M5_IN1_PORT, M5_IN1_PIN, M5_IN2_PORT, M5_IN2_PIN, M5_INVERT },
    { M6_PWM_TIM, M6_PWM_CH, M6_PWM_PORT, M6_PWM_PIN, M6_IN1_PORT, M6_IN1_PIN, M6_IN2_PORT, M6_IN2_PIN, M6_INVERT }
};

static int16_t s_speed[MOTOR_NUM];

/* ------------------------------------------------------------
 * GPIO 底层：pin 必须是单个位
 * ------------------------------------------------------------ */
static uint32_t pin_index(uint16_t pin)
{
    uint32_t i;
    for (i = 0; i < 16u; i++) {
        if (pin == (uint16_t)(1u << i)) {
            return i;
        }
    }
    return 16u;   /* 非法 */
}

/* 复用推挽输出，50MHz：MODE=11, CNF=10 -> 0b1011 */
static void pin_mode_af(GPIO_TypeDef *g, uint16_t pin)
{
    uint32_t i = pin_index(pin);

    if (i >= 16u) return;

    if (i < 8u) {
        uint32_t sh = i * 4u;
        g->CRL = (g->CRL & ~(0xFu << sh)) | (0xBu << sh);
    } else {
        uint32_t sh = (i - 8u) * 4u;
        g->CRH = (g->CRH & ~(0xFu << sh)) | (0xBu << sh);
    }
}

/* 通用推挽输出，50MHz：MODE=11, CNF=00 -> 0b0011 */
static void pin_mode_out(GPIO_TypeDef *g, uint16_t pin)
{
    uint32_t i = pin_index(pin);

    if (i >= 16u) return;

    if (i < 8u) {
        uint32_t sh = i * 4u;
        g->CRL = (g->CRL & ~(0xFu << sh)) | (0x3u << sh);
    } else {
        uint32_t sh = (i - 8u) * 4u;
        g->CRH = (g->CRH & ~(0xFu << sh)) | (0x3u << sh);
    }
}

static void pin_write(GPIO_TypeDef *g, uint16_t pin, uint8_t on)
{
    if (on) {
        g->BSRR = pin;
    } else {
        g->BRR = pin;
    }
}

/* ------------------------------------------------------------
 * 定时器底层：四个定时器统一 20kHz
 * ------------------------------------------------------------ */
static void tim_base(TIM_TypeDef *t)
{
    t->CR1   = 0;
    t->PSC   = (uint16_t)MOTOR_PWM_PSC;
    t->ARR   = (uint16_t)MOTOR_PWM_ARR;
    t->CCR1  = 0;
    t->CCR2  = 0;
    t->CCR3  = 0;
    t->CCR4  = 0;
    t->CCMR1 = 0;
    t->CCMR2 = 0;
    t->CCER  = 0;
    t->EGR   = TIM_EGR_UG;   /* 立刻把 PSC/ARR 装进影子寄存器 */
    t->SR    = 0;
}

/* PWM 模式 1（CNT < CCR 时输出高），使能预装载 */
static void tim_ch_pwm(TIM_TypeDef *t, uint8_t ch)
{
    if (ch == 1u) {
        t->CCMR1 = (uint16_t)((t->CCMR1 & ~0x0070u) | 0x0060u | 0x0008u);
        t->CCER |= 0x0001u;
    } else if (ch == 2u) {
        t->CCMR1 = (uint16_t)((t->CCMR1 & ~0x7000u) | 0x6000u | 0x0800u);
        t->CCER |= 0x0010u;
    } else if (ch == 3u) {
        t->CCMR2 = (uint16_t)((t->CCMR2 & ~0x0070u) | 0x0060u | 0x0008u);
        t->CCER |= 0x0100u;
    } else {
        t->CCMR2 = (uint16_t)((t->CCMR2 & ~0x7000u) | 0x6000u | 0x0800u);
        t->CCER |= 0x1000u;
    }
}

static void tim_start(TIM_TypeDef *t)
{
    t->CR1 |= (uint16_t)(TIM_CR1_ARPE | TIM_CR1_CEN);

    /* 高级定时器必须先置 MOE，输出才会真的出去 */
    if (t == TIM1) {
        t->BDTR |= (uint16_t)TIM_BDTR_MOE;
    }
}

static void set_ccr(TIM_TypeDef *t, uint8_t ch, uint16_t ccr)
{
    if (ch == 1u) {
        t->CCR1 = ccr;
    } else if (ch == 2u) {
        t->CCR2 = ccr;
    } else if (ch == 3u) {
        t->CCR3 = ccr;
    } else {
        t->CCR4 = ccr;
    }
}

/* ------------------------------------------------------------
 * 内部：把一路电机设置为 -1000 ~ +1000
 * ------------------------------------------------------------ */
static void motor_apply(motor_id_t id, int16_t permille)
{
    const motor_hw_t *h = &HW[id];
    int32_t  p = permille;
    uint32_t period;
    uint32_t ccr;

    if (h->invert) {
        p = -p;
    }

    if (p > 0) {
        /* 正转：IN1=1, IN2=0 */
        pin_write(h->in1_port, h->in1_pin, 1);
        pin_write(h->in2_port, h->in2_pin, 0);
    } else if (p < 0) {
        /* 反转：IN1=0, IN2=1 */
        pin_write(h->in1_port, h->in1_pin, 0);
        pin_write(h->in2_port, h->in2_pin, 1);
        p = -p;
    } else {
        /* 0：两脚都低 = 滑行停止 */
        pin_write(h->in1_port, h->in1_pin, 0);
        pin_write(h->in2_port, h->in2_pin, 0);
    }

    period = (uint32_t)MOTOR_PWM_ARR + 1u;      /* 900 */
    ccr    = (uint32_t)p * period / 1000u;

    if ((p > 0) && (ccr < (uint32_t)MOTOR_MIN_DUTY)) {
        ccr = (uint32_t)MOTOR_MIN_DUTY;
    }

    set_ccr(h->tim, h->ch, (uint16_t)ccr);
}

/* ------------------------------------------------------------
 * 初始化：时钟 → 引脚 → 定时器 → 关 STBY → 清零 → 开 PWM → 开 STBY
 * ------------------------------------------------------------ */
void motor_init(void)
{
    uint8_t i;

    /* 1. 时钟 */
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPBEN |
                    RCC_APB2ENR_IOPCEN | RCC_APB2ENR_AFIOEN;
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN | RCC_APB1ENR_TIM3EN | RCC_APB1ENR_TIM4EN;

    /* 2. 关 JTAG，保留 SWD：释放 PA15 / PB3 / PB4 当普通 IO */
    AFIO->MAPR = (AFIO->MAPR & ~(0x7u << 24)) | (0x2u << 24);

    /* 3. STBY 先拉低，防止上电瞬间乱转 */
    pin_mode_out(MOTOR_STBY_PORT, MOTOR_STBY_PIN);
    pin_write(MOTOR_STBY_PORT, MOTOR_STBY_PIN, 0);

    /* 4. 六路 PWM 引脚设为复用推挽，十二个方向脚设为通用输出 */
    for (i = 0; i < MOTOR_NUM; i++) {
        pin_mode_af(HW[i].pwm_port, HW[i].pwm_pin);

        pin_mode_out(HW[i].in1_port, HW[i].in1_pin);
        pin_mode_out(HW[i].in2_port, HW[i].in2_pin);

        pin_write(HW[i].in1_port, HW[i].in1_pin, 0);
        pin_write(HW[i].in2_port, HW[i].in2_pin, 0);
    }

    /* 5. 四个定时器统一基底 20kHz */
    tim_base(TIM1);
    tim_base(TIM2);
    tim_base(TIM3);
    tim_base(TIM4);

    /* 6. 按电机表打开对应通道 */
    for (i = 0; i < MOTOR_NUM; i++) {
        tim_ch_pwm(HW[i].tim, HW[i].ch);
    }

    /* 7. 启动计数器，并把六路 CCR 清零 */
    for (i = 0; i < MOTOR_NUM; i++) {
        s_speed[i] = 0;
        motor_apply((motor_id_t)i, 0);
    }
    tim_start(TIM1);
    tim_start(TIM2);
    tim_start(TIM3);
    tim_start(TIM4);

    /* 8. 最后才使能 STBY，避免上电抖动 */
    HAL_Delay(1);
    pin_write(MOTOR_STBY_PORT, MOTOR_STBY_PIN, 1);
}

/* ------------------------------------------------------------
 * 总使能：0 = 切断所有电机（STBY 低）
 * ------------------------------------------------------------ */
void motor_enable(uint8_t on)
{
    uint8_t i;

    if (on) {
        pin_write(MOTOR_STBY_PORT, MOTOR_STBY_PIN, 1);
    } else {
        for (i = 0; i < MOTOR_NUM; i++) {
            s_speed[i] = 0;
            motor_apply((motor_id_t)i, 0);
        }
        pin_write(MOTOR_STBY_PORT, MOTOR_STBY_PIN, 0);
    }
}

/* ------------------------------------------------------------
 * 设置单路转速：-1000 ~ +1000
 * ------------------------------------------------------------ */
void motor_set(motor_id_t id, int16_t permille)
{
    if (id >= MOTOR_NUM) {
        return;
    }

    if (permille >  1000) permille =  1000;
    if (permille < -1000) permille = -1000;

    s_speed[id] = permille;
    motor_apply(id, permille);
}

/* ------------------------------------------------------------
 * 单路滑行停止
 * ------------------------------------------------------------ */
void motor_stop(motor_id_t id)
{
    motor_set(id, 0);
}

/* ------------------------------------------------------------
 * 单路短路制动：IN1=IN2=1，PWM=0
 * 电机绕组被短接，靠反电动势快速消耗动能
 * ------------------------------------------------------------ */
void motor_brake(motor_id_t id)
{
    const motor_hw_t *h;

    if (id >= MOTOR_NUM) {
        return;
    }

    h = &HW[id];
    s_speed[id] = 0;

    pin_write(h->in1_port, h->in1_pin, 1);
    pin_write(h->in2_port, h->in2_pin, 1);
    set_ccr(h->tim, h->ch, 0);
}

/* ------------------------------------------------------------
 * 六轮滑行停止
 * ------------------------------------------------------------ */
void motor_stop_all(void)
{
    uint8_t i;

    for (i = 0; i < MOTOR_NUM; i++) {
        motor_set((motor_id_t)i, 0);
    }
}

/* ------------------------------------------------------------
 * 读当前设定值
 * ------------------------------------------------------------ */
int16_t motor_get(motor_id_t id)
{
    if (id >= MOTOR_NUM) {
        return 0;
    }
    return s_speed[id];
}
