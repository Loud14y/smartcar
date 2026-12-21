#include "config.h"
#include "i2c.h"
#include "pca9685.h"

#define REG_MODE1   0x00
#define REG_MODE2   0x01
#define REG_LED0    0x06
#define REG_ALL     0xFA
#define REG_PRE     0xFE

static uint8_t s_ready;

static uint16_t period_us(void)
{
    return (uint16_t)(1000000u / PCA9685_PWM_HZ);   /* 50Hz → 20000us */
}

static uint8_t pca_write(uint8_t reg, uint8_t val)
{
    uint8_t buf[2];
    buf[0] = reg;
    buf[1] = val;

    if (HAL_I2C_Master_Transmit(&hi2c2,
                                (uint16_t)(PCA9685_I2C_ADDR << 1),
                                buf, 2, 5) != HAL_OK) {
        return 1;
    }
    return 0;
}

uint8_t pca9685_init(void)
{
    s_ready = 0;

    if (pca_write(REG_MODE2, 0x04)) return 0;   /* 推挽输出 */
    if (pca_write(REG_MODE1, 0x10)) return 0;   /* 睡眠，才能写预分频 */
    if (pca_write(REG_PRE, 121))    return 0;   /* 50Hz */
    if (pca_write(REG_MODE1, 0x00)) return 0;   /* 唤醒 */
    HAL_Delay(1);
    if (pca_write(REG_MODE1, 0xA0)) return 0;   /* RESTART + 地址自增 */

    s_ready = 1;
    return 1;
}

uint8_t pca9685_ready(void)
{
    return s_ready;
}

uint8_t pca9685_set_us(uint8_t ch, uint16_t us)
{
    uint8_t  buf[5];
    uint32_t cnt;
    uint32_t period;

    if ((!s_ready) || (ch > 15u)) {
        return 1;
    }

    period = (uint32_t)period_us();
    cnt = ((uint32_t)us * 4096u + period / 2u) / period;
    if (cnt > 4095u) {
        cnt = 4095u;
    }

    buf[0] = (uint8_t)(REG_LED0 + 4u * ch);
    buf[1] = 0x00;                                   /* ON_L */
    buf[2] = 0x00;                                   /* ON_H */
    buf[3] = (uint8_t)(cnt & 0xFFu);                 /* OFF_L */
    buf[4] = (uint8_t)((cnt >> 8) & 0x0Fu);          /* OFF_H */

    return (HAL_I2C_Master_Transmit(&hi2c2,
                                    (uint16_t)(PCA9685_I2C_ADDR << 1),
                                    buf, 5, 5) == HAL_OK) ? 0u : 1u;
}

uint8_t pca9685_set_all_us(uint16_t us)
{
    uint8_t  buf[5];
    uint32_t cnt;
    uint32_t period;

    if (!s_ready) {
        return 1;
    }

    period = (uint32_t)period_us();
    cnt = ((uint32_t)us * 4096u + period / 2u) / period;
    if (cnt > 4095u) {
        cnt = 4095u;
    }

    buf[0] = REG_ALL;
    buf[1] = 0x00;
    buf[2] = 0x00;
    buf[3] = (uint8_t)(cnt & 0xFFu);
    buf[4] = (uint8_t)((cnt >> 8) & 0x0Fu);

    return (HAL_I2C_Master_Transmit(&hi2c2,
                                    (uint16_t)(PCA9685_I2C_ADDR << 1),
                                    buf, 5, 5) == HAL_OK) ? 0u : 1u;
}
/* 读回 PRE_SCALE 判断芯片是否还活着（被电源拉低复位后它会变回默认 0x1E=30）
 * 返回 1 = 正常，0 = 被复位或总线异常 */
uint8_t pca9685_check(void)
{
    uint8_t pre = 0;

    if (!s_ready) {
        return 0;
    }
    if (HAL_I2C_Mem_Read(&hi2c2, (uint16_t)(PCA9685_I2C_ADDR << 1), REG_PRE,
                         I2C_MEMADD_SIZE_8BIT, &pre, 1, 5) != HAL_OK) {
        return 0;
    }
    return (pre == 121u) ? 1u : 0u;
}

/* ---- I2C 总线卡死恢复 ----
 * 电机干扰会让 PCA9685 把 SDA 拉低不放（或 STM32 的 I2C 外设卡住），
 * 之后所有读写都超时，舵机保持最后脉宽（僵住）。这里把 PB10/PB11 临时改成
 * 普通开漏 GPIO，补 9 个 SCL 时钟 + 一个 STOP，再重新初始化 I2C 和 PCA9685。
 */
static void i2c_bus_recover(void)
{
    GPIO_InitTypeDef g;
    uint8_t i;
    volatile uint32_t d;

    HAL_I2C_DeInit(&hi2c2);

    g.Pin   = GPIO_PIN_10 | GPIO_PIN_11;
    g.Mode  = GPIO_MODE_OUTPUT_OD;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &g);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10 | GPIO_PIN_11, GPIO_PIN_SET);

    for (i = 0; i < 9u; i++) {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_RESET);
        d = 2000u; while (d--) { }
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_SET);
        d = 2000u; while (d--) { }
    }

    /* STOP：SCL 高时 SDA 由低到高 */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_11, GPIO_PIN_RESET);
    d = 2000u; while (d--) { }
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_SET);
    d = 2000u; while (d--) { }
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_11, GPIO_PIN_SET);
    d = 2000u; while (d--) { }

    HAL_I2C_MspInit(&hi2c2);
    HAL_I2C_Init(&hi2c2);
}

/* 恢复总线并重新初始化 PCA9685，1=成功
 * 快速路径：芯片没掉电复位（PRE_SCALE 仍是 121）时只唤醒+重启，不进入睡眠，
 * PWM 输出不中断，避免舵机瞬间失力导致夹爪抽搐、松手掉矿。 */
uint8_t pca9685_recover(void)
{
    uint8_t pre = 0;

    s_ready = 0;
    i2c_bus_recover();

    if ((HAL_I2C_Mem_Read(&hi2c2, (uint16_t)(PCA9685_I2C_ADDR << 1), REG_PRE,
                          I2C_MEMADD_SIZE_8BIT, &pre, 1, 5) == HAL_OK) && (pre == 121u)) {
        if ((pca_write(REG_MODE1, 0x00) == 0) && (pca_write(REG_MODE1, 0xA0) == 0)) {
            s_ready = 1;
            return 1;
        }
    }
    return pca9685_init();
}
