/* log.c - 日志层：19 列 CSV 的表头与数据行，前 13 列格式一旦改动老解析脚本就会失效
 * RTOS 版不再直接 printf，而是把一行格式化进调用方给的缓冲，由 log 任务用串口 DMA 发出去。 */
#include "log.h"
#include <stdio.h>

void log_header(void)
{
    printf("n,t,x,y,s,c,r,d,th1,th2,th3,psi,t_us,st,sf,vb,us1,us2,us3\r\n");
}

uint16_t log_format_data(char *buf, uint16_t size, const app_frame_t *f, const log_status_t *s)
{
    int n = snprintf(buf, (size_t)size,
                     "%lu,%.4f,%.6f,%.6f,%.6f,%.6f,%.6f,%.3f,%.4f,%.4f,%.4f,%.4f,%lu,%u,%04lX,%u,%u,%u,%u\r\n",
                     (unsigned long)f->n, (double)f->t,
                     (double)f->x, (double)f->y, (double)f->s, (double)f->c, (double)f->r, (double)f->d,
                     (double)f->th1, (double)f->th2, (double)f->th3, (double)f->psi,
                     (unsigned long)f->t_us,
                     (unsigned)s->st, (unsigned long)s->sf, (unsigned)s->vb,
                     (unsigned)s->us[0], (unsigned)s->us[1], (unsigned)s->us[2]);
    if (n <= 0 || n >= (int)size) return 0u;   /* 截断就当没发，不发半行 */
    return (uint16_t)n;
}

uint16_t log_format_stat(char *buf, uint16_t size, const log_stat_t *st)
{
    int n = snprintf(buf, (size_t)size,
                     "STAT n=%lu,min=%lu,max=%lu,mean=%lu,isr=%lu,ovr=%lu,div=%lu,rx=%lu,sr=%04lX\r\n",
                     (unsigned long)st->n, (unsigned long)st->min, (unsigned long)st->max,
                     (unsigned long)st->mean, (unsigned long)st->isr, (unsigned long)st->ovr,
                     (unsigned long)st->div, (unsigned long)st->rx, (unsigned long)st->sr);
    if (n <= 0 || n >= (int)size) return 0u;
    return (uint16_t)n;
}

uint16_t log_format_mem(char *buf, uint16_t size, const log_stat_t *st)
{
    int n = snprintf(buf, (size_t)size,
                     "MEM stk_c=%u,stk_l=%u,stk_m=%u,stk_i=%u,heap=%u,hmin=%u,hb=%lu\r\n",
                     (unsigned)st->stk_ctrl, (unsigned)st->stk_log, (unsigned)st->stk_comm, (unsigned)st->stk_idle,
                     (unsigned)st->heap_free, (unsigned)st->heap_min, (unsigned long)st->hb_gap);
    if (n <= 0 || n >= (int)size) return 0u;
    return (uint16_t)n;
}
