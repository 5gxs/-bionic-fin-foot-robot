/* sense.c - 感知层实现：母线分压采样 + 支撑位图占位 */
#include "sense.h"
#include "board.h"

#define VBUS_R_TOP   10000.0f   /* VBUS_R_TOP（分压上臂电阻）单位 Ohm */
#define VBUS_R_BOT   3300.0f    /* VBUS_R_BOT（分压下臂电阻）单位 Ohm */
#define VBUS_SCALE   ((VBUS_R_TOP + VBUS_R_BOT) / VBUS_R_BOT)   /* VBUS_SCALE（还原系数）= 4.0303 */
#define ADC_VREF     3.3f       /* ADC_VREF（ADC 基准电压）单位 V */
#define ADC_FULL     4096.0f    /* ADC_FULL（12 位满量程码值）= 2^12 */

void sense_init(void)
{
    board_adc1_init();
}

float sense_vbus(void)
{
    uint32_t acc = 0u;   /* acc（8 次采样累加和）*/
    uint8_t  i;          /* i（采样序号）0..7 */

    /* 连采 8 次取平均：UBEC 纹波 35 mVp-p 经分压后约 8.7 mV，单次会跳 ±5 LSB */
    for (i = 0u; i < 8u; ++i) acc += board_adc1_read();

    return ((float)acc / 8.0f) * (ADC_VREF / ADC_FULL) * VBUS_SCALE;
}

uint32_t sense_support_mask(void)
{
    /* 没有 FSR 时按全部腿都踩实处理，整机换成真实采样后这里读 ADC */
    return (ROBOT_N_FSR == 0) ? ((1u << ROBOT_N_LEGS) - 1u) : 0u;
}
