/* log.h - 日志层：串口 CSV（Comma-Separated Values，逗号分隔值）表头与数据行 */
#ifndef LOG_H
#define LOG_H

#include <stdint.h>

#include "app.h"

/* log_status_t —— 一行日志里由主循环侧提供的附加状态 */
typedef struct {
    uint8_t  st;       /* st（state，状态机编号），0..4 */
    uint32_t sf;       /* sf（safety flags，异常标志），高 16 位为母线标志、低 16 位为关节标志 */
    uint16_t vb;       /* vb（voltage bus，母线电压），单位 mV */
    uint16_t us[3];    /* us（microsecond，脉宽），前三个关节最近一次下发的脉宽，单位 us */
} log_status_t;

/* log_header —— 打印 19 列表头
 * 输入：无
 * 输出：经串口发送一行 "n,t,x,y,s,c,r,d,th1,th2,th3,psi,t_us,st,sf,vb,us1,us2,us3"
 */
void log_header(void);

/* log_msg_t 里的种类标签 */
#define LOG_KIND_DATA 0u   /* 一拍数据行（19 列） */
#define LOG_KIND_STAT 1u   /* 1 s 窗口统计（STAT 行） */
#define LOG_KIND_TEXT 2u   /* 命令回显等普通文本 */
#define LOG_TEXT_MAX  128u /* 一条文本最多 128 字节（含结尾 0） */

/* log_stat_t —— STAT 行要的 1 s 窗口统计（抖动用 us，isr 是 ctrl 任务一拍的最大耗时） */
typedef struct {
    uint32_t n;        /* 打印时刻的节拍号 */
    uint32_t min;      /* 窗口内 TIM2 间隔最小值，us */
    uint32_t max;      /* 窗口内 TIM2 间隔最大值，us */
    uint32_t mean;     /* 窗口内 TIM2 间隔均值，us */
    uint32_t isr;      /* 窗口内 ctrl 任务一拍的最大耗时，us */
    uint32_t ovr;      /* 超拍次数（间隔 > OVR_US） */
    uint32_t div;      /* 当前打印降频系数 */
    uint32_t rx;       /* 累计收到的串口字节数 */
    uint32_t sr;       /* 最近一次 USART1 状态寄存器值 */
    /* 以下由 ctrl 任务在发 STAT 时采样：MEM 行用（栈水位单位 word=4 B） */
    uint16_t stk_ctrl; /* ctrl 任务栈高水位（剩余最小值） */
    uint16_t stk_log;  /* log 任务的 */
    uint16_t stk_comm; /* comm 任务的 */
    uint16_t stk_idle; /* idle 任务的 */
    uint16_t heap_free;/* xPortGetFreeHeapSize()，字节 */
    uint16_t heap_min; /* xPortGetMinimumEverFreeHeapSize()，字节 */
    uint32_t hb_gap;   /* 本窗口心跳任务相邻两次唤醒的最大间隔，ms */
} log_stat_t;

/* log_msg_t —— ctrl / comm 任务投给 log 任务的一条消息（整条按值进队列） */
typedef struct {
    uint8_t kind;      /* LOG_KIND_DATA / LOG_KIND_STAT / LOG_KIND_TEXT */
    union {
        struct {
            app_frame_t  f;    /* 这一拍的快照 */
            log_status_t st;   /* 附加状态 */
        } data;
        log_stat_t stat;
        char text[LOG_TEXT_MAX];
    } u;
} log_msg_t;

/* log_format_data —— 把一拍数据格式化成 19 列 CSV 一行（带 \r\n）
 * 输入：buf（输出缓冲），size（缓冲字节数），f（快照，只读），s（附加状态，只读）
 * 输出：返回写进 buf 的字节数（不含结尾 0）；缓冲不够时返回 0
 */
uint16_t log_format_data(char *buf, uint16_t size, const app_frame_t *f, const log_status_t *s);

/* log_format_stat —— 把 1 s 窗口统计格式化成 "STAT n=...,min=...,...\r\n" 一行
 * 输入：buf（输出缓冲），size（缓冲字节数），st（统计值，只读）
 * 输出：返回写进 buf 的字节数（不含结尾 0）；缓冲不够时返回 0
 */
uint16_t log_format_stat(char *buf, uint16_t size, const log_stat_t *st);

/* log_format_mem —— 把栈水位/堆/心跳间隔格式化成 "MEM stk_c=..,..,hb=..\r\n" 一行
 * 输入：buf（输出缓冲），size（缓冲字节数），st（统计值，只读）
 * 输出：返回写进 buf 的字节数（不含结尾 0）；缓冲不够时返回 0
 */
uint16_t log_format_mem(char *buf, uint16_t size, const log_stat_t *st);

#endif
