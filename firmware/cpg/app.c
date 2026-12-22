/* app.c - 应用层（FreeRTOS 10.3.1 版，三个任务）
 *   ctrl 任务（优先级 5）：等 TIM2 的 5 ms 通知 → 节律 → 映射 → 安全 → 状态机 → 母线 → 舵机下发 → 组一帧日志
 *   log  任务（优先级 4）：从队列取消息 → 格式化成一行 → 串口 DMA 发出去 → 等发完通知
 *   comm 任务（优先级 3）：收串口命令、改运行期参数
 * 和裸机版的分工差别：TIM2 中断里只剩「量间隔 + 发通知」；原来主循环里的 printf 全部改成投递队列，
 * 因为 printf 是逐字节阻塞发送（110 字节约 4.8 ms），在任务里打会把 5 ms 控制节拍拖出超拍。
 */
#include "app.h"
#include "board.h"
#include "cmd.h"
#include "log.h"
#include "cpgnet.h"
#include "gait.h"
#include "safety.h"
#include "statem.h"
#include "servo.h"
#include "sense.h"

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#define F_CTRL        200.0f            /* F_CTRL（控制频率）单位 Hz */
#define DT_CTRL       (1.0f / F_CTRL)   /* DT_CTRL（控制周期）= 5 ms */
#define T_RUN         10.0f             /* T_RUN（一轮记录窗口）单位 s，跑满只重开窗口不动机构 */
#define PRINT_DIV_DEF 4u                /* PRINT_DIV_DEF（默认打印降频）每 4 拍一行 = 50 Hz */
#define RAD2DEG       57.29577951f      /* RAD2DEG（弧度转角度）= 180/pi */
#define SERVO_STAGGER 50u               /* SERVO_STAGGER（上电回中位时逐通道间隔）单位 ms */
#define OVR_US        7500u             /* OVR_US（overrun microseconds，超拍判据）单位 us，标称 5000 us 的 1.5 倍 */

/* 优先级：ctrl 最高（5 ms 节拍不能误），log 次之（队列不积压），comm 最低（命令不着急） */
#define CTRL_TASK_PRIO   5u
#define LOG_TASK_PRIO    4u
#define COMM_TASK_PRIO   3u
#define CTRL_TASK_STACK  384u           /* 栈深单位 word（4 B）：384 = 1536 B，混了 sinf/asinf 的库调用 */
#define LOG_TASK_STACK   256u
#define COMM_TASK_STACK  384u
#define HB_TASK_PRIO     1u             /* 心跳任务优先级：比 comm 还低，日志/命令再忙也不该饿到它 */
#define HB_TASK_STACK    128u           /* 心跳任务栈：只用 vTaskDelay/翻转 IO */
#define HB_PERIOD_MS     500u           /* 心跳翻转间隔 ms → LED 1 Hz 慢闪 */
#define LOG_QUEUE_LEN    8u
#define LOG_LINE_MAX     (LOG_TEXT_MAX + 64u)   /* 一行 CSV 最长约 120 字节；STAT+MEM 两条合计约 155 字节，都要放得下 */

static cpgnet_t g_net;                  /* g_net（节律网络）只由 ctrl 任务推进 */
static gait_t g_gait;                   /* g_gait（映射层状态）只由 ctrl 任务推进 */
static safety_t g_safety;               /* g_safety（安全层状态）ctrl 任务逐拍写 th_out */
static statem_t g_statem;               /* g_statem（状态机状态）ctrl 任务推进，comm 任务可切状态 */
static servo_t  g_servo;                /* g_servo（执行层状态）ctrl 任务下发，comm 任务手动点动也碰它 */

static TaskHandle_t  g_ctrl_h;          /* g_ctrl_h（ctrl 任务句柄）TIM2 中断拿它发通知 */
static TaskHandle_t  g_log_h;           /* g_log_h（log 任务句柄）串口发完的回调拿它发通知 */
static TaskHandle_t  g_comm_h;          /* g_comm_h（comm 任务句柄）只给 STAT 的栈水位查询用 */
static TaskHandle_t  g_hb_h;            /* g_hb_h（心跳任务句柄）*/
static QueueHandle_t g_log_q;           /* g_log_q（日志队列）ctrl / comm 投，log 任务取 */
static char          g_log_line[LOG_LINE_MAX];   /* g_log_line（发送行缓冲）静态：DMA 发的过程中必须一直有效 */
static volatile uint32_t g_hb_gap_max;   /* g_hb_gap_max（本窗口心跳相邻两次唤醒的最大间隔）单位 ms，STAT 时清零 */

static volatile uint32_t g_n;           /* g_n（节拍计数）ctrl 任务自增 */
static uint32_t g_n_end;                /* g_n_end（一轮总拍数）= T_RUN*F_CTRL = 2000 */
static uint32_t g_cyc_base;             /* g_cyc_base（本轮窗口起点的 DWT 计数）换窗不清 CYCCNT，用它算 t_us */

static volatile uint32_t g_w_min, g_w_max, g_w_sum, g_w_cnt;   /* 本窗口：最小/最大/累计和/样本数（中断里更新） */
static volatile uint32_t g_r_min, g_r_max, g_r_mean;           /* 上一窗口结算值：最小/最大/平均 */
static volatile uint8_t  g_stat_ready;                         /* g_stat_ready（结算完成标志）1 = ctrl 任务可发 STAT */
static volatile uint32_t g_last_cyc;                           /* g_last_cyc（上一拍 DWT 计数）0 = 还没打过点 */
static volatile uint32_t g_w_isr_max, g_w_ovr;                 /* 本窗口：ctrl 任务最大耗时 us、超拍次数 */
static volatile uint32_t g_r_isr_max, g_r_ovr;                 /* 上一窗口结算值：ctrl 任务最大耗时 us、超拍次数 */

static volatile uint32_t g_print_every = PRINT_DIV_DEF;   /* g_print_every（打印降频系数）运行期可改 */
static volatile uint8_t  g_req_restart;                   /* g_req_restart（重开一轮请求）1 = ctrl 任务下一拍复位相位与展开量 */

static int8_t   g_force_support = -1;   /* g_force_support（支撑位图强制值）-1 自动、0 全失去、1 全有 */
static float    g_omega = 3.14159265f;  /* g_omega（节律角频率）单位 rad/s = π 即 T=2 s（行走设计 T），串口可改 */
static float    g_aatt  = 20.0f;        /* g_aatt（扇面俯仰幅值）单位度，串口可改 */
static float    g_beta  = 0.0f;         /* g_beta（切片样机偏航偏置）单位度，串口可改，叠加在状态机 beta 上 */
static float    g_ayaw  = 20.0f;        /* g_ayaw（行走髋 yaw 摆幅 A_yaw）单位度，串口可改 */
static float    g_hlift = 40.0f;        /* g_hlift（行走抬腿高度 H）单位 mm，串口可改 */
static float    g_knee  = 8.0f;         /* g_knee（行走摆动相膝多收角 K_knee）单位度，串口可改 */
static uint16_t g_vb_mv;                /* g_vb_mv（最近一次母线电压）单位 mV，只给日志用 */

/* app_out —— 格式化一条文本投给 log 任务（替代裸机版在 app_poll 里直接 printf）
 * 输入：fmt（格式串，同 printf），...（变参）
 * 输出：一条 LOG_KIND_TEXT 消息进 g_log_q；队列满时最多等 20 ms，仍满就丢弃（不回滚任何状态）
 */
static void app_out(const char *fmt, ...)
{
    log_msg_t m;        /* m（消息）*/
    va_list   ap;       /* ap（变参游标）*/

    m.kind = LOG_KIND_TEXT;
    va_start(ap, fmt);
    (void)vsnprintf(m.u.text, sizeof(m.u.text), fmt, ap);
    va_end(ap);
    m.u.text[sizeof(m.u.text) - 1u] = '\0';
    if (g_log_q != NULL) (void)xQueueSend(g_log_q, &m, pdMS_TO_TICKS(20));
}

/* app_help —— 把命令表交给 log 任务
 * 输入：无
 * 输出：6 条文本消息进队列
 */
static void app_help(void)
{
    app_out("\r\nCMD: x/n/t=200/50/10Hz  1..5=LAND/SHALLOW/HALF/SWIM/GRASP\r\n");
    app_out("CMD: A=auto support  F=all lost  G=all support  o=servo off  O=servo on  ?=help\r\n");
    app_out("CMD: p<omega> and a<A_att> set rhythm, end with Enter, e.g. p4.5\r\n");
    app_out("CMD: b<beta_deg>=yaw offset -45..45 (CH0 moves)  R=restart run from phase 0\r\n");
    app_out("CMD: w<A_yaw_deg>=walk yaw swing 0..45   h<H_mm>=walk lift 0..60   k<K_deg>=walk knee 0..20\r\n");
    app_out("CMD: 1=LAND walk mapping  4=SWIM swim mapping (blend 0.4 s)\r\n");
    app_out("CMD: u<ch>,<us>=pin one channel, e.g. u1,1833   U=release all\r\n");
}

/* app_support_mask —— 取本拍用于状态机的支撑位图
 * 输入：无
 * 输出：返回支撑位图；g_force_support 为 -1 时用感知层采样，否则按强制值给全 0 或全 1
 */
static uint32_t app_support_mask(void)
{
    if (g_force_support < 0) return sense_support_mask();
    if (g_force_support == 0) return 0u;
    return (1u << ROBOT_N_LEGS) - 1u;
}

void app_init(void)
{
    uint8_t i;   /* i（打印次数）0..4 */

    cpgnet_init(&g_net, g_omega, DT_CTRL);
    gait_init(&g_gait, DT_CTRL);
    gait_set_spread(&g_gait, 1.0f);
    statem_init(&g_statem, (statem_id_t)ROBOT_BOOT_STATE);
    gait_set_walk(&g_gait, (float)g_statem.walk);   /* 陆地起机就拉行走映射，切片从 SWIM 起则不动 */
    safety_init(&g_safety, DT_CTRL);
    sense_init();
    cmd_init();

    /* 横幅连打 5 遍，前几个字节丢了也看得见（调度器还没起，这里仍是阻塞 printf，无害） */
    for (i = 0u; i < 5u; ++i) {
        printf("\r\nBOOT clk=%s\r\n", board_clock_tag());
        HAL_Delay(100u);
    }

    /* 执行层放最后：没有 PCA9685 时这里按超时走完，不会卡死 */
    servo_init(&g_servo, SERVO_STAGGER);
    if (!g_servo.ready) printf("ERR servo_init: PCA9685 no ACK\r\n");

    g_w_min = 0xFFFFFFFFu;                      /* 先给最大值，第一拍才能被更新 */
    g_n_end = (uint32_t)(T_RUN * F_CTRL);       /* 2000 拍 */
}

/* app_dispatch —— 一条串口命令的处理（原 app_poll 的 switch 整段搬来，printf 换成 app_out）
 * 输入：msg（cmd_poll 解析出来的命令事件与数值）
 * 输出：改各运行期参数 / 切状态机状态 / 舵机开关或手动点动 / 回复文本进日志队列
 */
static void app_dispatch(cmd_msg_t msg)
{
    switch (msg.ev) {
    case CMD_DIV_1:       g_print_every = 1u;  break;
    case CMD_DIV_4:       g_print_every = 4u;  break;
    case CMD_DIV_20:      g_print_every = 20u; break;
    case CMD_ST_LAND:     statem_goto(&g_statem, ST_LAND);    break;
    case CMD_ST_SHALLOW:  statem_goto(&g_statem, ST_SHALLOW); break;
    case CMD_ST_HALF:     statem_goto(&g_statem, ST_HALF);    break;
    case CMD_ST_SWIM:     statem_goto(&g_statem, ST_SWIM);    break;
    case CMD_ST_GRASP:    statem_goto(&g_statem, ST_GRASP);   break;
    case CMD_SUP_AUTO:    g_force_support = -1; break;
    case CMD_SUP_LOST:    g_force_support = 0;  break;
    case CMD_SUP_ALL:     g_force_support = 1;  break;
    case CMD_SERVO_OFF:   servo_off(&g_servo); g_servo.ready = 0u; break;
    case CMD_SERVO_ON:
        /* servo_init 先清 ready=0：它里面有 HAL_Delay(50 ms) 逐通道回中，期间 ctrl 任务的 servo_write 会自己让路 */
        servo_init(&g_servo, SERVO_STAGGER);
        if (!g_servo.ready) app_out("ERR servo_init: PCA9685 no ACK\r\n");
        break;
    /* 角频率限在 0.5..15 rad/s，越界不生效 */
    case CMD_SET_OMEGA:
        if (msg.value >= 0.5f && msg.value <= 15.0f) {
            g_omega = msg.value;
            cpgnet_set_omega(&g_net, g_omega);
        }
        break;
    case CMD_SET_AATT:
        if (msg.value >= 0.0f && msg.value <= 40.0f) g_aatt = msg.value;
        break;
    /* 偏航偏置限在 -45..45 度，和状态机自己的 beta 叠加 */
    case CMD_SET_BETA:
        if (msg.value >= -45.0f && msg.value <= 45.0f) {
            g_beta = msg.value;
            app_out("BETA %.1f deg\r\n", (double)g_beta);
        }
        break;
    /* 行走摆幅限 0..45 度，越界不生效 */
    case CMD_SET_AYAW:
        if (msg.value >= 0.0f && msg.value <= 45.0f) {
            g_ayaw = msg.value;
            app_out("AYAW %.1f deg\r\n", (double)g_ayaw);
        }
        break;
    case CMD_SET_HLIFT:
        if (msg.value >= 0.0f && msg.value <= 60.0f) {
            g_hlift = msg.value;
            app_out("HLIFT %.1f mm\r\n", (double)g_hlift);
        }
        break;
    /* 膝多收角限 0..20 度（摆动相 th3 从站姿往上收），越界不生效 */
    case CMD_SET_KNEE:
        if (msg.value >= 0.0f && msg.value <= 20.0f) {
            g_knee = msg.value;
            app_out("KNEE %.1f deg\r\n", (double)g_knee);
        }
        break;
    case CMD_RESTART:
        g_req_restart = 1u;
        app_out("RUN restart\r\n");
        break;
    /* 手动点动：只写这一路，用来认 CHx 对应哪只舵机、找机械中位 */
    case CMD_SET_US:
        if (msg.ch < ROBOT_N_SERVOS && msg.value >= 500.0f && msg.value <= 2500.0f) {   /* 手动 u 取舵机规格 500..2500（2026-12-18 实测安全） */
            servo_manual(&g_servo, msg.ch, (uint16_t)msg.value);
            app_out("CH%u=%u us\r\n", (unsigned)msg.ch, (unsigned)msg.value);
        }
        break;
    case CMD_MAN_OFF:
        servo_manual_off(&g_servo);
        app_out("MAN off\r\n");
        break;
    case CMD_HELP:        app_help(); break;
    default: break;
    }
}

/* app_ctrl_step —— 一拍 200 Hz 控制：原 TIM2 中断里的算法 + 原 app_poll 里的感知/状态机/下发，全在这一个任务里
 * 输入：无（读 g_net / g_gait / g_statem / g_* 参数）
 * 输出：推进 g_net、g_gait、g_safety、g_statem；写 g_servo（I2C）；往 g_log_q 投 STAT 消息与数据行消息
 */
static void app_ctrl_step(void)
{
    const uint32_t cyc0 = DWT->CYCCNT;   /* cyc0（本拍开始时刻的 DWT 计数），也当 t_us 的时间基准 */
    float          th_deg[ROBOT_N_JOINTS];   /* th_deg（本拍映射层输出，度）*/
    uint16_t       i;                    /* i（关节下标）*/
    float          vbus;                 /* vbus（母线电压）单位 V */

    cpgnet_step(&g_net);
    gait_update(&g_gait, &g_net);

    /* 把映射层的弧度结果换成角度，交给安全层逐关节夹紧 */
    for (i = 0u; i < ROBOT_N_JOINTS; ++i) {
        uint8_t leg = (uint8_t)(i / ROBOT_JOINTS_PER_LEG);   /* leg（腿号）*/
        uint8_t j   = (uint8_t)(i % ROBOT_JOINTS_PER_LEG);   /* j（关节号 0=th1 1=th2 2=th3）*/
        th_deg[i] = (j == 0u) ? g_gait.th1[leg] * RAD2DEG
                  : (j == 1u) ? g_gait.th2[leg] * RAD2DEG
                              : g_gait.th3[leg] * RAD2DEG;
    }
    safety_apply(&g_safety, th_deg);

    ++g_n;
    /* 记录窗口跑满只重开窗口（节拍号归零），不动相位与展开量，机构连续不被拽回原位 */
    if (g_n >= g_n_end) {
        g_n = 0u;
        g_cyc_base = cyc0;
    }
    /* 只有 comm 任务发 R 才真正重开一轮：相位归零、展开量回到 0 再爬满，便于逐值复现 */
    if (g_req_restart) {
        g_req_restart = 0u;
        cpgnet_reset(&g_net, 0.0f);
        gait_init(&g_gait, DT_CTRL);
        gait_set_spread(&g_gait, 1.0f);
        g_n = 0u;
        g_cyc_base = cyc0;
    }

    /* 母线采样：一阶低通与欠压/过压判定都在安全层里 */
    vbus = sense_vbus();
    safety_vbus(&g_safety, vbus);
    g_vb_mv = (uint16_t)(vbus * 1000.0f);

    /* 状态机固定按标称周期推进：这一拍就是 5 ms，不用再读 HAL_GetTick 算经过时间 */
    statem_update(&g_statem, DT_CTRL, app_support_mask(), 1u);

    /* 状态机的两个输出接回映射层：展开量与行走量 */
    gait_set_spread(&g_gait, g_statem.spread);
    gait_set_walk(&g_gait, (float)g_statem.walk);
    g_gait.cfg.beta   = g_statem.beta_deg + g_beta;
    g_gait.cfg.A_att  = g_aatt;
    g_gait.cfg.A_yaw  = g_ayaw;
    g_gait.cfg.H_lift = g_hlift;
    g_gait.cfg.K_knee = g_knee;

    /* 安全层夹紧后的角度下发舵机 */
    servo_write(&g_servo, (const float *)g_safety.th_out);

    /* 中断结算好一个 1 s 窗口就投一条 STAT 消息 */
    if (g_stat_ready) {
        log_msg_t m;        /* m（消息）*/
        uint32_t mn, mx, mean, imax, ovr;

        taskENTER_CRITICAL();
        mn = g_r_min; mx = g_r_max; mean = g_r_mean;
        imax = g_r_isr_max; ovr = g_r_ovr;
        g_stat_ready = 0u;
        taskEXIT_CRITICAL();

        m.kind = LOG_KIND_STAT;
        m.u.stat.n    = g_n;
        m.u.stat.min  = mn;
        m.u.stat.max  = mx;
        m.u.stat.mean = mean;
        m.u.stat.isr  = imax;
        m.u.stat.ovr  = ovr;
        m.u.stat.div  = g_print_every;
        m.u.stat.rx   = cmd_rx_total();
        m.u.stat.sr   = (uint32_t)cmd_rx_sr();
        /* 栈高水位：自任务启动以来剩余栈的最小值，单位 word（4 B），0 就是溢出了 */
        m.u.stat.stk_ctrl  = (uint16_t)uxTaskGetStackHighWaterMark(g_ctrl_h);
        m.u.stat.stk_log   = (uint16_t)uxTaskGetStackHighWaterMark(g_log_h);
        m.u.stat.stk_comm  = (uint16_t)uxTaskGetStackHighWaterMark(g_comm_h);
        m.u.stat.stk_idle  = (uint16_t)uxTaskGetStackHighWaterMark(xTaskGetIdleTaskHandle());
        m.u.stat.heap_free = (uint16_t)xPortGetFreeHeapSize();
        m.u.stat.heap_min  = (uint16_t)xPortGetMinimumEverFreeHeapSize();
        m.u.stat.hb_gap    = g_hb_gap_max;   /* 心跳任务与本任务同为低/高优先级，读清零不会被抢占 */
        g_hb_gap_max = 0u;
        (void)xQueueSend(g_log_q, &m, 0);
    }

    /* 节拍序号能被降频系数整除才投一行数据 */
    if ((g_n % g_print_every) == 0u) {
        log_msg_t    m;
        log_status_t st;
        float        s, cc;        /* s（sin(phi)）, cc（cos(phi)）*/

        cpgnet_leg_sc(&g_net, 0u, &s, &cc);

        m.kind = LOG_KIND_DATA;
        m.u.data.f.n    = g_n;
        m.u.data.f.t_us = (cyc0 - g_cyc_base) / g_cyc_per_us;
        m.u.data.f.t    = (float)g_n * DT_CTRL;
        m.u.data.f.x    = g_net.x;
        m.u.data.f.y    = g_net.y;
        m.u.data.f.s    = s;
        m.u.data.f.c    = cc;
        m.u.data.f.r    = cpgnet_r(&g_net);
        m.u.data.f.d    = g_gait.d;
        m.u.data.f.th1  = g_gait.th1[0] * RAD2DEG;
        m.u.data.f.th2  = g_gait.th2[0] * RAD2DEG;
        m.u.data.f.th3  = g_gait.th3[0] * RAD2DEG;
        m.u.data.f.psi  = g_gait.psi[0] * RAD2DEG;
        for (i = 0u; i < ROBOT_N_JOINTS; ++i) m.u.data.f.th_out[i] = g_safety.th_out[i];

        st.st    = (uint8_t)g_statem.state;
        st.sf    = ((uint32_t)safety_flags_vb(&g_safety) << 16) | safety_flags_j(&g_safety);
        st.vb    = g_vb_mv;
        st.us[0] = servo_last_us(&g_servo, 0u);
        st.us[1] = servo_last_us(&g_servo, 1u);
        st.us[2] = servo_last_us(&g_servo, 2u);
        m.u.data.st = st;

        (void)xQueueSend(g_log_q, &m, 0);
    }

    /* 本拍控制耗时（进来到现在）记窗口最大值，STAT 的 isr 列就是它 */
    {
        uint32_t dur = (DWT->CYCCNT - cyc0) / g_cyc_per_us;
        if (dur > g_w_isr_max) g_w_isr_max = dur;
    }
}

/* TIM2_IRQHandler —— 5 ms 定时中断（RTOS 版）：只量间隔 + 通知 ctrl 任务，不做算法
 * 输入：无
 * 输出：本窗口的间隔统计（最小/最大/累计和/样本数，满 200 拍结算进 g_r_* 并置 g_stat_ready）；
 *       给 g_ctrl_h 发一次任务通知（ctrl 任务醒来跑 app_ctrl_step）
 */
void TIM2_IRQHandler(void)
{
    BaseType_t woken = pdFALSE;   /* woken（唤醒后要不要切任务）*/

    if ((TIM2->SR & TIM_SR_UIF) == 0u) return;
    TIM2->SR = (uint16_t)~TIM_SR_UIF;   /* 先清标志，忘了清会立刻再进一次 */

    {
        const uint32_t cyc = DWT->CYCCNT;   /* cyc（cycle，时钟周期计数）分辨率 13.9 ns */

        if (g_last_cyc != 0u) {             /* 第一拍没有上一拍可比，跳过间隔统计 */
            uint32_t d = (cyc - g_last_cyc) / g_cyc_per_us;   /* d（本拍间隔）单位 us */
            if (d < g_w_min) g_w_min = d;
            if (d > g_w_max) g_w_max = d;
            g_w_sum += d;
            if (d > OVR_US) ++g_w_ovr;
            if (++g_w_cnt >= 200u) {        /* 满 200 拍（1 s）结算一次窗口 */
                g_r_min  = g_w_min;
                g_r_max  = g_w_max;
                g_r_mean = g_w_sum / 200u;
                g_r_isr_max = g_w_isr_max;
                g_r_ovr     = g_w_ovr;
                g_stat_ready = 1u;
                g_w_min = 0xFFFFFFFFu;
                g_w_max = 0u;
                g_w_sum = 0u;
                g_w_isr_max = 0u;
                g_w_ovr = 0u;
                g_w_cnt = 0u;
            }
        }
        g_last_cyc = cyc;
    }

    vTaskNotifyGiveFromISR(g_ctrl_h, &woken);
    portYIELD_FROM_ISR(woken);
}

/* HAL_UART_TxCpltCallback —— 串口 DMA 一行发完（TC）时由 USART1 中断调用，唤醒 log 任务发下一行
 * 输入：huart（触发回调的串口句柄）
 * 输出：给 g_log_h 发一次任务通知
 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    BaseType_t woken = pdFALSE;

    if (huart == &g_huart1 && g_log_h != NULL) {
        vTaskNotifyGiveFromISR(g_log_h, &woken);
        portYIELD_FROM_ISR(woken);
    }
}

/* app_hb_task —— 1 Hz 心跳：每 500 ms 翻转一次板载 LED（PC13）
 * 优先级 1（最低的任务）：ctrl/log/comm 再忙它也该准点醒；相邻两次唤醒的最大间隔记进 g_hb_gap_max，
 * 由 STAT 的 MEM 行 hb= 报出来（正常 500~501 ms）。LED 快闪（board_error_loop，8 Hz）只在栈溢出/堆不够时出现。
 */
static void app_hb_task(void *arg)
{
    TickType_t last = xTaskGetTickCount();
    (void)arg;
    for (;;) {
        TickType_t now;
        uint32_t gap;
        vTaskDelay(pdMS_TO_TICKS(HB_PERIOD_MS));
        now = xTaskGetTickCount();
        gap = (uint32_t)(now - last);
        if (gap > g_hb_gap_max) g_hb_gap_max = gap;
        last = now;
        HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
    }
}

/* app_ctrl_task —— 等 TIM2 通知，一次通知跑一拍；连着来几次就补几拍，不丢拍
 * 输入：arg（未用）
 * 输出：不返回
 */
static void app_ctrl_task(void *arg)
{
    (void)arg;
    board_tim2_init();   /* 调度器起来之后再开 5 ms 节拍：ISR 的通知才有人接 */
    for (;;) {
        uint32_t pending = ulTaskNotifyTake(pdTRUE, portMAX_DELAY);   /* pending（积压的通知数）*/
        while (pending > 0u) {
            app_ctrl_step();
            --pending;
        }
    }
}

/* app_comm_task —— 每次让出前把环形缓冲里能拼出的命令都解析掉，没命令就等下一 tick
 * 输入：arg（未用）
 * 输出：不返回
 */
static void app_comm_task(void *arg)
{
    (void)arg;
    for (;;) {
        uint8_t idle = 0u;   /* idle（连续多少次 poll 没凑出一条命令）*/
        for (;;) {
            cmd_msg_t msg = cmd_poll();
            if (msg.ev != CMD_NONE) {
                app_dispatch(msg);
                idle = 0u;
            } else if (++idle >= 8u) {
                break;
            }
        }
        vTaskDelay(1);
    }
}

/* app_log_task —— 队列里来一条消息就格式化一行，串口 DMA 发出去，等发完通知再取下一条
 * 输入：arg（未用）
 * 输出：不返回
 */
static void app_log_task(void *arg)
{
    (void)arg;
    for (;;) {
        log_msg_t m;        /* m（本条消息）*/
        uint16_t  len = 0u; /* len（要发的字节数）*/

        if (xQueueReceive(g_log_q, &m, portMAX_DELAY) != pdTRUE) continue;

        switch (m.kind) {
        case LOG_KIND_DATA:
            len = log_format_data(g_log_line, (uint16_t)sizeof(g_log_line), &m.u.data.f, &m.u.data.st);
            break;
        case LOG_KIND_STAT: {
            uint16_t n2;
            len = log_format_stat(g_log_line, (uint16_t)sizeof(g_log_line), &m.u.stat);
            if (len != 0u) {
                n2  = log_format_mem(g_log_line + len, (uint16_t)(sizeof(g_log_line) - len), &m.u.stat);
                len = (uint16_t)(len + n2);   /* STAT 与 MEM 两条拼在一次 DMA 里发；MEM 放不下就只发 STAT */
            }
            break;
        }
        default: {
            size_t n = strlen(m.u.text);
            if (n > (sizeof(g_log_line) - 1u)) n = sizeof(g_log_line) - 1u;
            memcpy(g_log_line, m.u.text, n);
            g_log_line[n] = '\0';
            len = (uint16_t)n;
            break;
        }
        }
        if (len == 0u) continue;

        if (HAL_UART_Transmit_DMA(&g_huart1, (const uint8_t *)g_log_line, len) == HAL_OK) {
            /* 等 TC 中断里发来的完成通知；200 ms 没来就先放弃等（下一轮重来），不至于永远卡住 */
            (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(200));
        } else {
            vTaskDelay(1);   /* 上一块还没发完（HAL_BUSY）：让一拍，本行丢弃 */
        }
    }
}

/* 栈溢出 / 堆不够：FreeRTOS 的钩子，直接进板载 LED 快闪的死循环，别在坏状态里继续跑 */
void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    (void)xTask;
    (void)pcTaskName;
    board_error_loop();
}

void vApplicationMallocFailedHook(void)
{
    board_error_loop();
}

void app_start(void)
{
    g_log_q = xQueueCreate(LOG_QUEUE_LEN, sizeof(log_msg_t));
    if (g_log_q == NULL) board_error_loop();

    if (xTaskCreate(app_ctrl_task, "ctrl", CTRL_TASK_STACK, NULL, CTRL_TASK_PRIO, &g_ctrl_h) != pdPASS) board_error_loop();
    if (xTaskCreate(app_hb_task,   "hb",   HB_TASK_STACK,   NULL, HB_TASK_PRIO,   &g_hb_h)   != pdPASS) board_error_loop();
    if (xTaskCreate(app_comm_task, "comm", COMM_TASK_STACK, NULL, COMM_TASK_PRIO, &g_comm_h) != pdPASS) board_error_loop();
    if (xTaskCreate(app_log_task,  "log",  LOG_TASK_STACK,  NULL, LOG_TASK_PRIO,  &g_log_h)  != pdPASS) board_error_loop();

    vTaskStartScheduler();
    /* 只有堆不够（空闲任务或定时器任务建不出来）才会走到这里 */
    board_error_loop();
}
