/* pca9685.h - 执行层器件驱动：PCA9685 16 路 12 位 PWM（Pulse Width Modulation，脉宽调制）控制器 */
#ifndef PCA9685_H
#define PCA9685_H

#include <stdint.h>

/* pca9685_t —— 一片 PCA9685 的句柄 */
typedef struct {
    uint8_t addr;   /* addr（7 位 I2C（Inter-Integrated Circuit，集成电路总线）地址），0x40 或 0x41 */
} pca9685_t;

/* pca9685_init —— 配 50 Hz 输出：进睡眠、写预分频、开自动增量、设推挽输出
 * 输入：d（器件句柄），addr7（7 位 I2C 地址）
 * 输出：写进 d->addr（器件地址）与 PCA9685 的 MODE1（模式寄存器 1）、MODE2（模式寄存器 2）、PRESCALE（预分频）寄存器
 * 返回：0 = 成功，-1 = I2C 写失败
 */
int pca9685_init(pca9685_t *d, uint8_t addr7);

/* pca9685_set_us —— 给一个通道设定高电平宽度
 * 输入：d（器件句柄），ch（通道号 0..15，越界忽略），us（高电平宽度，单位 us，内部按 50 Hz 换算成 4096 分之一周期）
 * 输出：写进 PCA9685 该通道的 LEDn_ON_L..LEDn_OFF_H 四个寄存器
 * 返回：0 = 成功，-1 = I2C 写失败或通道越界
 */
int pca9685_set_us(pca9685_t *d, uint8_t ch, uint16_t us);

/* pca9685_all_off —— 16 路全部关断（输出常低），用于上电与故障兜底
 * 输入：d（器件句柄）
 * 输出：写进 PCA9685 各通道 LEDn_OFF_H（关断位）= 0x10
 * 返回：0 = 成功，-1 = I2C 写失败
 */
int pca9685_all_off(pca9685_t *d);

#endif
