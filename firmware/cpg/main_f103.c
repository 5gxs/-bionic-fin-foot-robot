/* main_f103.c - 入口：外设与各层初始化、打印表头，然后把控制权交给 FreeRTOS（app.c / log.c） */
#include "stm32f1xx_hal.h"
#include "board.h"
#include "app.h"
#include "log.h"
#include <stdio.h>

int main(void)
{
    uint8_t i;   /* i（翻转次数）0..5，共 6 次 = 3 个闪烁周期 */

    HAL_Init();
    board_clock_init();
    board_gpio_init();

    /* 开串口之前先快闪 3 下：闪 = MCU（Microcontroller Unit，微控制器）活着且时钟 OK，不闪 = 卡在时钟或更早 */
    for (i = 0u; i < 6u; ++i) {
        HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
        HAL_Delay(60);
    }
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);

    board_uart1_init();
    board_uart1_txdma_init();   /* 日志走 DMA，必须在调度器里给串口发数据前就挂好 */
    board_i2c1_init();
    app_init();

    board_dwt_init();
    printf("DIAG cyc_per_us=%lu coreclk=%lu\r\n",
           (unsigned long)g_cyc_per_us, (unsigned long)SystemCoreClock);
    log_header();

    /* 从这里起交给 FreeRTOS：app_start 里建队列与三个任务（ctrl/comm/log）并启动调度器，不会返回；
     * TIM2 的 5 ms 节拍在 ctrl 任务入口里才打开。调度器若因堆不够起不来才会回到这里。 */
    app_start();
    for (;;) {
        HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
        HAL_Delay(125);
    }
}

#ifdef __MICROLIB
/* fputc —— MicroLIB 下 printf 的字符出口，逐个字节走串口
 * 输入：ch（待发送字符），f（流指针，未用）
 * 输出：返回已发送字符
 */
int fputc(int ch, FILE *f)
{
    (void)f;
    HAL_UART_Transmit(&g_huart1, (uint8_t *)&ch, 1, 10);
    return ch;
}
#else
/* _write —— 非 MicroLIB 时的字符出口
 * 输入：fd（文件描述符，未用），ptr（缓冲区首地址），len（字节数）
 * 输出：返回实际发送的字节数
 */
int _write(int fd, char *ptr, int len)
{
    (void)fd;
    HAL_UART_Transmit(&g_huart1, (uint8_t *)ptr, (uint16_t)len, 100);
    return len;
}
#endif
