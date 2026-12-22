/* cmd.c - 串口命令层：单字符立即执行，带参命令以回车结束，逐字符解析不阻塞 */
#include "cmd.h"
#include "board.h"
#include <stddef.h>

#define CMD_BUF_LEN 12u                 /* CMD_BUF_LEN（带参命令缓冲区长度）够放 "p4.5" 这种 */
#define CMD_RX_LEN  64u                 /* CMD_RX_LEN（接收环形缓冲长度）必须是 2 的幂 */
#define CMD_RX_MASK (CMD_RX_LEN - 1u)   /* CMD_RX_MASK（下标回绕掩码）= 63 */

static char    s_buf[CMD_BUF_LEN];   /* s_buf（带参命令缓冲区）存字母 + 数字 */
static uint8_t s_len;                /* s_len（已存字符数）*/
static volatile char     s_rx[CMD_RX_LEN];   /* s_rx（接收环形缓冲）中断只写头、主循环只写尾 */
static volatile uint8_t  s_rx_head;          /* s_rx_head（环形缓冲写入下标）只有中断改 */
static volatile uint8_t  s_rx_tail;          /* s_rx_tail（环形缓冲读出下标）只有主循环改 */
static volatile uint32_t s_rx_total;         /* s_rx_total（累计收到的字节数）中断里加 1 */
static volatile uint16_t s_rx_sr;            /* s_rx_sr（最近一次读数据前的 USART1 状态寄存器值）中断里刷新 */

/* cmd_parse_float —— 把字符串解析成浮点数，支持可选负号与小数点
 * 输入：p（字符串起点）
 * 输出：返回解析出的数值；非法字符处停止
 */
static float cmd_parse_float(const char *p)
{
    float   v = 0.0f;   /* v（整数部分）*/
    float   f = 0.1f;   /* f（小数位权）*/
    uint8_t neg = 0u;   /* neg（负号标志）*/

    /* 负号 */
    if (*p == '-') { neg = 1u; ++p; }
    /* 整数部分 */
    while (*p >= '0' && *p <= '9') { v = v * 10.0f + (float)(*p - '0'); ++p; }
    /* 小数部分 */
    if (*p == '.') {
        ++p;
        while (*p >= '0' && *p <= '9') { v += (float)(*p - '0') * f; f *= 0.1f; ++p; }
    }
    return neg ? -v : v;
}

/* cmd_run —— 把缓冲区里的命令翻译成事件
 * 输入：无
 * 输出：返回 cmd_msg_t；缓冲区首字符不认识时 ev = CMD_NONE
 */
static cmd_msg_t cmd_run(void)
{
    cmd_msg_t m;   /* m（解析结果）*/

    m.ev = CMD_NONE;
    m.value = 0.0f;
    m.ch = 0u;
    if (s_len == 0u) return m;

    /* 双参命令：u<通道>,<脉宽> —— 手动点动某一路，用来认通道号与机械中位 */
    if (s_len > 1u && s_buf[0] == 'u') {
        const char *q = &s_buf[1];   /* q（游标）从通道号开始 */
        uint32_t ch = 0u;            /* ch（通道号） */
        while (*q >= '0' && *q <= '9') { ch = ch * 10u + (uint32_t)(*q - '0'); ++q; }
        if (*q == ',') { m.ev = CMD_SET_US; m.value = cmd_parse_float(q + 1); m.ch = (uint8_t)ch; }
        return m;
    }

    /* 带参命令：p 角频率、a 俯仰幅值、b 切片样机偏航偏置、w 行走摆幅、h 行走抬腿高度 */
    if (s_len > 1u && s_buf[0] == 'p') { m.ev = CMD_SET_OMEGA; m.value = cmd_parse_float(&s_buf[1]); return m; }
    if (s_len > 1u && s_buf[0] == 'a') { m.ev = CMD_SET_AATT;  m.value = cmd_parse_float(&s_buf[1]); return m; }
    if (s_len > 1u && s_buf[0] == 'b') { m.ev = CMD_SET_BETA;  m.value = cmd_parse_float(&s_buf[1]); return m; }
    if (s_len > 1u && s_buf[0] == 'w') { m.ev = CMD_SET_AYAW;  m.value = cmd_parse_float(&s_buf[1]); return m; }
    if (s_len > 1u && s_buf[0] == 'h') { m.ev = CMD_SET_HLIFT; m.value = cmd_parse_float(&s_buf[1]); return m; }
    if (s_len > 1u && s_buf[0] == 'k') { m.ev = CMD_SET_KNEE;  m.value = cmd_parse_float(&s_buf[1]); return m; }

    /* 单字符命令只认第一个字符 */
    switch (s_buf[0]) {
    case 'x': m.ev = CMD_DIV_1;       break;
    case 'n': m.ev = CMD_DIV_4;       break;
    case 't': m.ev = CMD_DIV_20;      break;
    case '1': m.ev = CMD_ST_LAND;     break;
    case '2': m.ev = CMD_ST_SHALLOW;  break;
    case '3': m.ev = CMD_ST_HALF;     break;
    case '4': m.ev = CMD_ST_SWIM;     break;
    case '5': m.ev = CMD_ST_GRASP;    break;
    case 'A': m.ev = CMD_SUP_AUTO;    break;
    case 'F': m.ev = CMD_SUP_LOST;    break;
    case 'G': m.ev = CMD_SUP_ALL;     break;
    case 'o': m.ev = CMD_SERVO_OFF;   break;
    case 'O': m.ev = CMD_SERVO_ON;    break;
    case 'R': m.ev = CMD_RESTART;     break;
    case 'U': m.ev = CMD_MAN_OFF;     break;
    case '?': m.ev = CMD_HELP;        break;
    default:  break;
    }
    return m;
}

cmd_msg_t cmd_poll(void)
{
    char ch;   /* ch（character，取出的字符）来自环形缓冲，不碰外设寄存器 */

    /* 缓冲空就返回空事件，不阻塞主循环 */
    if (s_rx_tail == s_rx_head) {
        cmd_msg_t none = {CMD_NONE, 0.0f};
        return none;
    }
    ch = s_rx[s_rx_tail];
    s_rx_tail = (uint8_t)((s_rx_tail + 1u) & CMD_RX_MASK);

    /* 回车或换行才算一条命令结束 */
    if (ch == '\r' || ch == '\n') {
        cmd_msg_t m = cmd_run();
        s_len = 0u;
        s_buf[0] = '\0';
        return m;
    }
    /* 留一个位置给字符串结尾，写满就丢弃，避免读到上一条的残留字节 */
    if (s_len < CMD_BUF_LEN - 1u) {
        s_buf[s_len++] = ch;
        s_buf[s_len] = '\0';
    }

    {
        cmd_msg_t none = {CMD_NONE, 0.0f};
        return none;
    }
}

uint32_t cmd_rx_total(void)
{
    return s_rx_total;
}

uint16_t cmd_rx_sr(void)
{
    return s_rx_sr;
}

/* cmd_init —— 打开 USART1 接收中断，让每个字节进环形缓冲，主循环再慢慢解析
 * 输入：无
 * 输出：写进 s_rx_head（写入下标）、s_rx_tail（读出下标）置 0；使能 RXNE 中断与 NVIC（Nested Vectored Interrupt Controller，嵌套向量中断控制器）通道
 */
void cmd_init(void)
{
    __HAL_UART_ENABLE_IT(&g_huart1, UART_IT_RXNE);
    HAL_NVIC_SetPriority(USART1_IRQn, 6u, 0u);   /* 优先级 6（RTOS 版）：与 TIM2 同级，≤ 5 才允许在 ISR 里调 FreeRTOS 的 FromISR */
    HAL_NVIC_EnableIRQ(USART1_IRQn);
}

/* USART1_IRQHandler —— 串口接收中断：只把 DR（Data Register，数据寄存器）里的字节搬进环形缓冲
 * 输入：无
 * 输出：写进 s_rx（接收环形缓冲）与 s_rx_head（写入下标）；刷新 s_rx_total（累计字节数）、s_rx_sr（状态寄存器值）；缓冲满时该字节丢弃
 */
void USART1_IRQHandler(void)
{
    uint16_t sr = (uint16_t)g_huart1.Instance->SR;   /* sr（status register，状态寄存器）先读，配合读 DR 一并清 RXNE 与 ORE */
    char     ch = (char)(g_huart1.Instance->DR & 0xFFu);
    uint8_t  head = s_rx_head;                       /* head（本次写入位置）中断里独享 */

    s_rx_sr = sr;
    if ((sr & 0x0020u) != 0u) {                      /* bit5 = RXNE：收到一个字节就搬进环形缓冲 */
        ++s_rx_total;
        if (head != (uint8_t)((s_rx_tail + CMD_RX_LEN - 1u) & CMD_RX_MASK)) {
            s_rx[head] = ch;
            s_rx_head = (uint8_t)((head + 1u) & CMD_RX_MASK);
        }
    }

    /* bit6 = TC（发送完成）：DMA 发完最后一块时 HAL 打开了 TCIE，这里做 HAL 的 UART_EndTransmit_IT 同样三件事
     * （关 TCIE、gState 回 READY、回调 HAL_UART_TxCpltCallback 通知 log 任务）。
     * 不调 HAL_UART_IRQHandler：那条路会在 ORE/FE/NE 标志下走接收错误分支，把 RXNEIE 关掉，命令就收不到了。 */
    if (((sr & 0x0040u) != 0u) && ((g_huart1.Instance->CR1 & USART_CR1_TCIE) != 0u)) {
        __HAL_UART_DISABLE_IT(&g_huart1, UART_IT_TC);
        g_huart1.gState = HAL_UART_STATE_READY;
        HAL_UART_TxCpltCallback(&g_huart1);
    }
}
