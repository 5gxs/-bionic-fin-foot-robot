/* app.h - 应用层（FreeRTOS 版）：ctrl / comm / log 三个任务，控制链 200 Hz 由 TIM2 通知驱动 */
#ifndef APP_H
#define APP_H

#include <stdint.h>

#include "robot_cfg.h"

/* app_frame_t —— 一拍的数据快照：中断写、主循环读，前 13 个字段与串口 13 列一一对应 */
typedef struct {
    uint32_t n;                          /* n（节拍序号） */
    uint32_t t_us;                       /* t_us（本拍时刻），单位 us */
    float t;                             /* t（名义时间），单位 s */
    float x;                             /* x（状态分量一） */
    float y;                             /* y（状态分量二） */
    float s;                             /* s（sin(phi)） */
    float c;                             /* c（cos(phi)） */
    float r;                             /* r（当前幅值） */
    float d;                             /* d（扇面展开量），0..1 */
    float th1;                           /* th1（髋 yaw），单位度 */
    float th2;                           /* th2（膝），单位度 */
    float th3;                           /* th3（踝），单位度 */
    float psi;                           /* psi（扇面俯仰角），单位度 */
    float th_out[ROBOT_N_JOINTS];        /* th_out（安全层夹紧后的关节角），单位度，下标 = 腿号*3 + 关节号 */
} app_frame_t;

/* app_init —— 初始化振荡器、映射层、安全层、状态机与执行层，并把时钟横幅连打 5 遍
 * 输入：无
 * 输出：写进 g_net（节律网络）与 g_gait（映射层状态）的初值、g_safety（安全层状态）的阈值、
 *       g_statem（状态机状态）进入 ST_SWIM（全鳍游动）、g_servo（执行层状态）的器件与标定表，
 *       并经串口打印横幅
 */
void app_init(void);

/* app_start —— 建日志队列与三个任务并启动调度器（不返回）
 * 输入：无
 * 输出：创建 ctrl（优先级 5，TIM2 通知驱动控制链）、comm（3，收串口命令）、log（1，串口 DMA 发一行）
 *       三个任务；vTaskStartScheduler() 之后由调度器接管。堆不够起不来时才会返回。
 */
void app_start(void);

#endif
