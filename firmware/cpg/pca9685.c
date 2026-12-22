/* pca9685.c - PCA9685 驱动：寄存器只写，超时 1 ms，失败不计后果由上层决定 */
#include "pca9685.h"
#include "board.h"

#define PCA9685_REG_MODE1    0x00u   /* PCA9685_REG_MODE1（模式寄存器 1）*/
#define PCA9685_REG_MODE2    0x01u   /* PCA9685_REG_MODE2（模式寄存器 2）*/
#define PCA9685_REG_LED0     0x06u   /* PCA9685_REG_LED0（通道 0 的 ON_L 起始地址，每通道 4 字节）*/
#define PCA9685_REG_PRESCALE 0xFEu   /* PCA9685_REG_PRESCALE（预分频寄存器）*/
#define PCA9685_I2C_TIMEOUT  1u      /* PCA9685_I2C_TIMEOUT（单次写超时）单位 ms，绝不能用 HAL_MAX_DELAY */
#define PCA9685_PRESCALE_50HZ 121u   /* PCA9685_PRESCALE_50HZ（50 Hz 预分频）= 25 MHz/(4096*50) - 1 */

/* pca9685_write —— 写一个寄存器
 * 输入：d（器件句柄），reg（寄存器地址），val（写入值）
 * 输出：返回 HAL 状态，HAL_OK 表示成功
 */
static HAL_StatusTypeDef pca9685_write(pca9685_t *d, uint8_t reg, uint8_t val)
{
    return HAL_I2C_Mem_Write(&g_hi2c1, (uint16_t)(d->addr << 1), reg, I2C_MEMADD_SIZE_8BIT,
                             &val, 1u, PCA9685_I2C_TIMEOUT);
}

int pca9685_init(pca9685_t *d, uint8_t addr7)
{
    uint8_t attempt;   /* attempt（第几次尝试）0 直接试，1 总线恢复后重试 */

    d->addr = addr7;

    /* 第一笔写不通通常是总线被拉低或 I2C 外设停在 BUSY：恢复一次再试，仍不通行才算失败 */
    for (attempt = 0u; attempt < 2u; ++attempt) {
        if (pca9685_write(d, PCA9685_REG_MODE1, 0x10u) != HAL_OK) {   /* 先睡眠才能改预分频 */
            board_i2c1_recover();
            continue;
        }
        if (pca9685_write(d, PCA9685_REG_PRESCALE, PCA9685_PRESCALE_50HZ) != HAL_OK) return -1;
        if (pca9685_write(d, PCA9685_REG_MODE2, 0x04u) != HAL_OK) return -1;   /* 推挽输出 */
        /* 唤醒并开自动增量：一次写可以连写 4 个通道寄存器 */
        if (pca9685_write(d, PCA9685_REG_MODE1, 0x20u) != HAL_OK) return -1;
        HAL_Delay(1u);
        return 0;
    }
    return -1;
}

int pca9685_set_us(pca9685_t *d, uint8_t ch, uint16_t us)
{
    uint8_t buf[4];                              /* buf（buffer，缓冲区）ON_L/ON_H/OFF_L/OFF_H 四个寄存器值*/
    uint16_t off;                                /* off（关断时刻计数，0..4095）*/

    /* 通道号越界直接拒绝 */
    if (ch > 15u) return -1;
    /* off（关断计数值）= us（microsecond，脉宽单位微秒）* 4096 / 20000，50 Hz 周期 20 ms */
    off = (uint16_t)(((uint32_t)us * 4096u) / 20000u);

    buf[0] = 0x00u;                              /* ON_L：高电平从计数 0 开始 */
    buf[1] = 0x00u;                              /* ON_H */
    buf[2] = (uint8_t)(off & 0xFFu);             /* OFF_L */
    buf[3] = (uint8_t)(off >> 8);                /* OFF_H */
    if (HAL_I2C_Mem_Write(&g_hi2c1, (uint16_t)(d->addr << 1),
                          (uint8_t)(PCA9685_REG_LED0 + 4u * ch), I2C_MEMADD_SIZE_8BIT,
                          buf, 4u, PCA9685_I2C_TIMEOUT) != HAL_OK) return -1;
    return 0;
}

int pca9685_all_off(pca9685_t *d)
{
    uint8_t ch;   /* ch（channel，通道号）0..15 */

    /* 逐通道写 OFF_H 的关断位 */
    for (ch = 0u; ch < 16u; ++ch) {
        if (pca9685_write(d, (uint8_t)(PCA9685_REG_LED0 + 4u * ch + 3u), 0x10u) != HAL_OK) return -1;
    }
    return 0;
}
