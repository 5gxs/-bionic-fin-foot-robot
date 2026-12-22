/* board.c - 支撑层硬件初始化，手写寄存器/HAL 调用，不依赖 CubeMX 生成的 MSP 模板 */
#include "board.h"
#include "stm32f1xx_hal_adc_ex.h"

UART_HandleTypeDef g_huart1;        /* g_huart1（串口句柄）USART1 的配置与运行状态 */
uint32_t g_cyc_per_us = 72u;        /* g_cyc_per_us（每微秒 DWT 计数）先给 72 MHz 的默认值 */
I2C_HandleTypeDef g_hi2c1;          /* g_hi2c1（I2C 句柄）PCA9685 所在总线 */
ADC_HandleTypeDef g_hadc1;          /* g_hadc1（ADC 句柄）母线电压采样 */

static DMA_HandleTypeDef s_hdma_usart1_tx;   /* s_hdma_usart1_tx（USART1 发送 DMA 句柄）USART1_TX 固定挂 DMA1 Channel4 */

static const char *g_clk_tag = "NONE";   /* g_clk_tag（时钟源标签）实际生效的时钟 */

void board_clock_init(void)
{
    RCC_OscInitTypeDef osc = {0};   /* osc（振荡器与 PLL 配置）*/
    RCC_ClkInitTypeDef clk = {0};   /* clk（总线分频与时钟源配置）*/

    clk.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                       | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider  = RCC_SYSCLK_DIV1;           /* HCLK（AHB 时钟）= 72 MHz */
    clk.APB1CLKDivider = RCC_HCLK_DIV2;             /* APB1 = 36 MHz，TIM2 挂这里 */
    clk.APB2CLKDivider = RCC_HCLK_DIV1;             /* APB2 = 72 MHz，USART1 挂这里 */

    osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    osc.HSEState       = RCC_HSE_ON;
    osc.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
    osc.PLL.PLLState   = RCC_PLL_ON;
    osc.PLL.PLLSource  = RCC_PLLSOURCE_HSE;
    osc.PLL.PLLMUL     = RCC_PLL_MUL9;              /* 8 MHz * 9 = 72 MHz */
    /* 外部晶振与总线时钟都成功才采用 72 MHz */
    if (HAL_RCC_OscConfig(&osc) == HAL_OK) {
        if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_2) == HAL_OK) {
            g_clk_tag = "HSE72M";
            return;
        }
    }

    HAL_RCC_DeInit();                               /* 复位时钟树，避免残留配置干扰 */
    osc.OscillatorType      = RCC_OSCILLATORTYPE_HSI;
    osc.HSIState            = RCC_HSI_ON;
    osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    osc.PLL.PLLState        = RCC_PLL_ON;
    osc.PLL.PLLSource       = RCC_PLLSOURCE_HSI_DIV2;   /* HSI/2 = 4 MHz 进 PLL */
    osc.PLL.PLLMUL          = RCC_PLL_MUL16;            /* 4 MHz * 16 = 64 MHz */
    if (HAL_RCC_OscConfig(&osc) == HAL_OK) {
        if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_2) == HAL_OK) {
            g_clk_tag = "HSI64M(HSE_FAIL)";
            return;
        }
    }
    g_clk_tag = "HSI8M(RAW)";                       /* 两条都失败：仍在 8 MHz，靠横幅告知 */
}

const char *board_clock_tag(void)
{
    return g_clk_tag;
}

void board_gpio_init(void)
{
    GPIO_InitTypeDef gpio = {0};        /* gpio（引脚配置）*/
    __HAL_RCC_GPIOC_CLK_ENABLE();       /* 不开时钟则写配置无效 */
    gpio.Pin   = GPIO_PIN_13;           /* PC13（板载 LED）*/
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;   /* 推挽输出，低电平点亮 */
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOC, &gpio);
}

void board_uart1_init(void)
{
    GPIO_InitTypeDef gpio = {0};        /* gpio（引脚配置）*/

    __HAL_RCC_USART1_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    /* PA9 = USART1_TX，复用推挽 */
    gpio.Pin   = GPIO_PIN_9;
    gpio.Mode  = GPIO_MODE_AF_PP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &gpio);
    /* PA10 = USART1_RX，浮空输入 */
    gpio.Pin  = GPIO_PIN_10;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &gpio);

    g_huart1.Instance          = USART1;
    g_huart1.Init.BaudRate     = 230400u;
    g_huart1.Init.WordLength   = UART_WORDLENGTH_8B;
    g_huart1.Init.StopBits     = UART_STOPBITS_1;
    g_huart1.Init.Parity       = UART_PARITY_NONE;
    g_huart1.Init.Mode         = UART_MODE_TX_RX;
    g_huart1.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    g_huart1.Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(&g_huart1) != HAL_OK) board_error_loop();
}

void board_uart1_txdma_init(void)
{
    __HAL_RCC_DMA1_CLK_ENABLE();            /* DMA1 时钟不开则寄存器写不进 */

    s_hdma_usart1_tx.Instance                 = DMA1_Channel4;   /* USART1_TX 的 DMA 请求线固定是 DMA1 Channel4（RM0008 请求映射表） */
    s_hdma_usart1_tx.Init.Direction           = DMA_MEMORY_TO_PERIPH;
    s_hdma_usart1_tx.Init.PeriphInc           = DMA_PINC_DISABLE;   /* 外设地址固定为 USART1->DR */
    s_hdma_usart1_tx.Init.MemInc              = DMA_MINC_ENABLE;    /* 内存地址逐字节递增 */
    s_hdma_usart1_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    s_hdma_usart1_tx.Init.MemDataAlignment    = DMA_MDATAALIGN_BYTE;
    s_hdma_usart1_tx.Init.Mode                = DMA_NORMAL;        /* 普通模式：发完一块就停，由 log 任务再起下一块 */
    s_hdma_usart1_tx.Init.Priority            = DMA_PRIORITY_MEDIUM;
    if (HAL_DMA_Init(&s_hdma_usart1_tx) != HAL_OK) board_error_loop();
    __HAL_LINKDMA(&g_huart1, hdmatx, s_hdma_usart1_tx);   /* HAL_UART_Transmit_DMA 靠 g_huart1.hdmatx 找这个 DMA */

    HAL_NVIC_SetPriority(DMA1_Channel4_IRQn, 6u, 0u);   /* 6 ≥ 5：允许在 DMA 中断里走 HAL 回调（回调用 FromISR 通知 log 任务） */
    HAL_NVIC_EnableIRQ(DMA1_Channel4_IRQn);
}

/* DMA1_Channel4_IRQHandler —— USART1 发送 DMA 传完 / 出错时进，交给 HAL 的 DMA 中断处理 */
void DMA1_Channel4_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&s_hdma_usart1_tx);
}

void board_dwt_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0u;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;
    g_cyc_per_us = SystemCoreClock / 1000000u;      /* g_cyc_per_us = 主频/1e6 */
    if (g_cyc_per_us == 0u) g_cyc_per_us = 72u;     /* 防除零兜底 */
}

void board_tim2_init(void)
{
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;
    TIM2->PSC  = (uint16_t)((SystemCoreClock / 1000000u) - 1u);   /* 72-1，得 1 MHz 计数 */
    TIM2->ARR  = 5000u - 1u;                                      /* 5000 个数 = 5 ms */
    TIM2->CNT  = 0u;
    TIM2->EGR  = TIM_EGR_UG;
    TIM2->SR   = (uint16_t)~TIM_SR_UIF;
    TIM2->DIER |= TIM_DIER_UIE;
    NVIC_SetPriority(TIM2_IRQn, 6u);                              /* 优先级 6：≥ configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY(5)，ISR 里才能调 xTaskNotifyGiveFromISR */
    NVIC_EnableIRQ(TIM2_IRQn);
    TIM2->CR1  |= TIM_CR1_CEN;
}

void board_i2c1_init(void)
{
    GPIO_InitTypeDef gpio = {0};   /* gpio（引脚配置）*/

    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_I2C1_CLK_ENABLE();
    /* PB6 = SCL，PB7 = SDA，复用开漏，外部 4.7 kOhm 上拉 */
    gpio.Pin   = GPIO_PIN_6 | GPIO_PIN_7;
    gpio.Mode  = GPIO_MODE_AF_OD;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &gpio);

    g_hi2c1.Instance             = I2C1;
    g_hi2c1.Init.ClockSpeed      = 400000u;
    g_hi2c1.Init.DutyCycle       = I2C_DUTYCYCLE_2;
    g_hi2c1.Init.OwnAddress1     = 0u;
    g_hi2c1.Init.AddressingMode  = I2C_ADDRESSINGMODE_7BIT;
    g_hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    g_hi2c1.Init.OwnAddress2     = 0u;
    g_hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    g_hi2c1.Init.NoStretchMode   = I2C_NOSTRETCH_DISABLE;
    if (HAL_I2C_Init(&g_hi2c1) != HAL_OK) board_error_loop();
}

/* board_i2c1_recover —— 把卡死的 I2C1 总线捞回来
 * 输入：无
 * 输出：I2C1 重新初始化；PB6/PB7 期间临时当 GPIO 开漏用，打完 9 个 SCL 时钟并补一个 STOP
 */
void board_i2c1_recover(void)
{
    GPIO_InitTypeDef gpio = {0};   /* gpio（引脚配置）*/
    uint8_t          i;            /* i（时钟脉冲计数）0..8 */

    HAL_I2C_DeInit(&g_hi2c1);
    /* 交回 GPIO 开漏：从机若把 SDA 按住不放，只有靠 SCL 时钟把它逐位吐出来 */
    gpio.Pin   = GPIO_PIN_6 | GPIO_PIN_7;
    gpio.Mode  = GPIO_MODE_OUTPUT_OD;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &gpio);

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);       /* 先放 SDA */
    for (i = 0u; i < 9u; ++i) {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
        HAL_Delay(1u);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
        HAL_Delay(1u);
    }
    /* 补 STOP：SCL 高电平期间 SDA 由低跳高 */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET);
    HAL_Delay(1u);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
    HAL_Delay(1u);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);
    HAL_Delay(1u);

    board_i2c1_init();
    HAL_Delay(1u);
}

void board_adc1_init(void)
{
    GPIO_InitTypeDef      gpio = {0};   /* gpio（引脚配置）*/
    ADC_ChannelConfTypeDef ch  = {0};   /* ch（channel，通道配置）*/

    __HAL_RCC_ADC_CONFIG(RCC_ADCPCLK2_DIV6);   /* ADC 时钟 = PCLK2/6 = 12 MHz，低于 14 MHz 上限 */
    __HAL_RCC_ADC1_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    /* PA0 模拟输入，接 10k/3.3k 分压中点 */
    gpio.Pin  = GPIO_PIN_0;
    gpio.Mode = GPIO_MODE_ANALOG;
    HAL_GPIO_Init(GPIOA, &gpio);

    g_hadc1.Instance                   = ADC1;
    g_hadc1.Init.ScanConvMode          = ADC_SCAN_DISABLE;
    g_hadc1.Init.ContinuousConvMode    = DISABLE;
    g_hadc1.Init.DiscontinuousConvMode = DISABLE;
    g_hadc1.Init.ExternalTrigConv      = ADC_SOFTWARE_START;
    g_hadc1.Init.DataAlign             = ADC_DATAALIGN_RIGHT;
    g_hadc1.Init.NbrOfConversion       = 1u;
    if (HAL_ADC_Init(&g_hadc1) != HAL_OK) board_error_loop();

    ch.Channel      = ADC_CHANNEL_0;
    ch.Rank         = ADC_REGULAR_RANK_1;
    ch.SamplingTime = ADC_SAMPLETIME_239CYCLES_5;
    if (HAL_ADC_ConfigChannel(&g_hadc1, &ch) != HAL_OK) board_error_loop();
    HAL_ADCEx_Calibration_Start(&g_hadc1);
}

uint16_t board_adc1_read(void)
{
    /* 启动一次转换，2 ms 内没完成就当 0（分压未接时也走这条路）*/
    if (HAL_ADC_Start(&g_hadc1) != HAL_OK) return 0u;
    if (HAL_ADC_PollForConversion(&g_hadc1, 2u) != HAL_OK) return 0u;
    return (uint16_t)HAL_ADC_GetValue(&g_hadc1);
}

void board_error_loop(void)
{
    for (;;) {
        HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
        /* 空转约 200000 次形成约 125 ms 延时，即 8 Hz 快闪 */
        for (volatile uint32_t i = 0; i < 200000u; ++i) { }
    }
}
