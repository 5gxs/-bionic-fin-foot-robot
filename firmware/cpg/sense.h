/* sense.h - 感知层：母线电压采样与足底支撑状态（切片无 FSR，先按全部支撑处理） */
#ifndef SENSE_H
#define SENSE_H

#include <stdint.h>
#include "robot_cfg.h"

/* sense_init —— 初始化母线电压采样通道（ADC1 通道 0 / PA0）
 * 输入：无
 * 输出：写进 ADC1 的预分频、通道与自校准寄存器；不启动连续转换
 */
void sense_init(void);

/* sense_vbus —— 读一次母线电压：连采 8 次取平均，再按分压比与 3.3 V 基准还原
 * 输入：无
 * 输出：返回母线电压，单位 V（分压 10k:3.3k，系数 4.0303）；分压未接时返回 0
 */
float sense_vbus(void);

/* sense_support_mask —— 取足底支撑位图
 * 输入：无
 * 输出：返回 bit i（i = 腿号）= 1 表示该腿仍有支撑；切片没有 FSR（Force Sensing Resistor，力敏电阻），
 *       固定返回全部腿都支撑
 */
uint32_t sense_support_mask(void);

#endif
