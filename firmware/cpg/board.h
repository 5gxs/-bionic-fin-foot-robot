/* board.h - 支撑层硬件初始化：时钟、LED、串口、DWT（Data Watchpoint and Trace，数据观察点与跟踪单元）计时、TIM2（Timer 2，通用定时器 2）节拍 */
#ifndef BOARD_H
#define BOARD_H

#include "stm32f1xx_hal.h"

extern UART_HandleTypeDef g_huart1;   /* g_huart1（串口句柄）USART1（Universal Synchronous/Asynchronous Receiver/Transmitter 1，通用同步异步收发器 1），230400-8-N-1 */
extern uint32_t g_cyc_per_us;         /* g_cyc_per_us（cycles per microsecond，每微秒 DWT 计数）= 主频/1e6，72 MHz 时为 72 */
extern I2C_HandleTypeDef g_hi2c1;     /* g_hi2c1（I2C 句柄）PB6/PB7，400 kHz，接 PCA9685 */
extern ADC_HandleTypeDef g_hadc1;     /* g_hadc1（ADC 句柄）PA0，12 位，采样母线分压 */

/* board_clock_init —— 先试外部晶振 8 MHz x9 = 72 MHz，失败退回内部 RC/2 x16 = 64 MHz
 * 输入：无
 * 输出：写进 RCC（Reset and Clock Control，复位与时钟控制）的 PLL（Phase-Locked Loop，锁相环）源与倍频、
 *       AHB（Advanced High-performance Bus，高性能总线）/APB（Advanced Peripheral Bus，外设总线）分频，
 *       并把实际生效的 72 MHz / 64 MHz / 8 MHz 写进时钟标签
 */
void board_clock_init(void);

/* board_clock_tag —— 取实际生效的时钟标签，供开机横幅打印
 * 输入：无
 * 输出：返回指向 "HSE72M"、"HSI64M(HSE_FAIL)" 或 "HSI8M(RAW)" 的常量字符串
 */
const char *board_clock_tag(void);

/* board_gpio_init —— 把 PC13（Port C pin 13，板载 LED）配成推挽输出
 * 输入：无
 * 输出：写进 RCC 的 GPIOC（General Purpose Input/Output port C，通用输入输出 C 端口）时钟使能位与 PC13 的推挽输出配置
 */
void board_gpio_init(void);

/* board_uart1_init —— 配 USART1 为 230400-8-N-1：先手写 PA9/PA10 与时钟，再调 HAL（Hardware Abstraction Layer，硬件抽象层）
 * 输入：无
 * 输出：写进 g_huart1（串口句柄）的 Instance = USART1、波特率 230400、8 数据位、1 停止位、无校验、收发模式
 */
void board_uart1_init(void);

/* board_uart1_txdma_init —— 给 USART1 发送挂上 DMA1 Channel4（日志走 DMA，不占 CPU 逐字节等）
 * 输入：无
 * 输出：写进 DMA1_Channel4 的配置（内存→外设、字节、普通模式）、g_huart1.hdmatx 链接与 NVIC 优先级 6
 */
void board_uart1_txdma_init(void);

/* board_dwt_init —— 打开 DWT 周期计数器并算每微秒计数
 * 输入：无
 * 输出：写进 g_cyc_per_us（cycles per microsecond，每微秒 DWT 计数）= 主频/1e6，算得 0 时按 72 兜底；DWT 周期计数清零
 */
void board_dwt_init(void);

/* board_tim2_init —— 把 TIM2 配成 5 ms 更新中断（裸寄存器，不用 HAL 定时器模块）
 * 输入：无
 * 输出：写进 TIM2 的 PSC（预分频）= 主频/1e6 - 1、ARR（重装值）= 5000 - 1、DIER（中断使能寄存器）的 UIE（更新中断使能）= 1、
 *       CR1（控制寄存器 1）的 CEN（计数器使能）= 1；并在 NVIC（Nested Vectored Interrupt Controller，嵌套向量中断控制器）里
 *       写 TIM2_IRQn 的优先级 6（≥ configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY 5，ISR 里才能调 FromISR）与使能位
 */
void board_tim2_init(void);

/* board_i2c1_init —— 把 PB6/PB7 配成 I2C1 复用开漏，总线 400 kHz
 * 输入：无
 * 输出：写进 RCC 的 GPIOB 与 I2C1 时钟使能位、PB6/PB7 的复用开漏配置与 g_hi2c1（I2C 句柄）的速率设置
 */
void board_i2c1_init(void);

/* board_i2c1_recover —— 总线卡死（SDA 被按住或外设停在 BUSY）时的软件恢复
 * 输入：无
 * 输出：DeInit → 9 个 SCL 脉冲 + STOP → 重新 Init，成功与否由调用方后续读写判断
 */
void board_i2c1_recover(void);

/* board_adc1_init —— 把 PA0 配成模拟输入，ADC1 单次软件触发、12 位、239.5 周期采样，并做自校准
 * 输入：无
 * 输出：写进 RCC 的 ADC1 预分频（PCLK2/6 = 12 MHz）与时钟使能位、PA0 的模拟输入配置与 g_hadc1（ADC 句柄）的通道设置
 */
void board_adc1_init(void);

/* board_adc1_read —— 启动一次转换并等它完成，返回原始码值
 * 输入：无
 * 输出：返回 0..4095（12 位原始码值）；转换超时返回 0
 */
uint16_t board_adc1_read(void);

/* board_error_loop —— 不可恢复错误的统一出口：8 Hz 快闪
 * 输入：无
 * 输出：不返回
 */
void board_error_loop(void);

#endif
