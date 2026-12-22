/* cmd.h - 串口命令层：主循环里非阻塞收字符，单字符命令立即返回，带参命令按行解析 */
#ifndef CMD_H
#define CMD_H

#include <stdint.h>

/* cmd_event_t —— 命令事件 */
typedef enum {
    CMD_NONE = 0,      /* CMD_NONE（没有命令） */
    CMD_DIV_1,         /* CMD_DIV_1（每 1 拍打一行，即 200 Hz） */
    CMD_DIV_4,         /* CMD_DIV_4（每 4 拍打一行，即 50 Hz） */
    CMD_DIV_20,        /* CMD_DIV_20（每 20 拍打一行，即 10 Hz） */
    CMD_ST_LAND,       /* CMD_ST_LAND（切到状态机 ST_LAND） */
    CMD_ST_SHALLOW,    /* CMD_ST_SHALLOW（切到 ST_SHALLOW） */
    CMD_ST_HALF,       /* CMD_ST_HALF（切到 ST_HALF） */
    CMD_ST_SWIM,       /* CMD_ST_SWIM（切到 ST_SWIM） */
    CMD_ST_GRASP,      /* CMD_ST_GRASP（切到 ST_GRASP） */
    CMD_SUP_AUTO,      /* CMD_SUP_AUTO（支撑位图恢复自动采样） */
    CMD_SUP_LOST,      /* CMD_SUP_LOST（强制全部失去支撑，模拟浮起） */
    CMD_SUP_ALL,       /* CMD_SUP_ALL（强制全部有支撑） */
    CMD_SERVO_OFF,     /* CMD_SERVO_OFF（关断全部舵机输出） */
    CMD_SERVO_ON,      /* CMD_SERVO_ON（重新初始化并回中位） */
    CMD_SET_OMEGA,     /* CMD_SET_OMEGA（改节律角频率） */
    CMD_SET_AATT,      /* CMD_SET_AATT（改扇面俯仰幅值） */
    CMD_SET_BETA,      /* CMD_SET_BETA（改切片样机共模偏航偏置，让 CH0 也动） */
    CMD_SET_AYAW,      /* CMD_SET_AYAW（改行走髋 yaw 摆幅 A_yaw），单位度 */
    CMD_SET_HLIFT,     /* CMD_SET_HLIFT（改行走抬腿高度 H），单位 mm */
    CMD_SET_KNEE,      /* CMD_SET_KNEE（改行走摆动相膝多收角 K_knee），单位度 */
    CMD_SET_US,        /* CMD_SET_US（手动点动：把某个通道写死成指定脉宽） */
    CMD_MAN_OFF,       /* CMD_MAN_OFF（取消手动点动，通道交回控制链） */
    CMD_RESTART,       /* CMD_RESTART（重开一轮：相位归零、展开量归零重爬） */
    CMD_HELP           /* CMD_HELP（打印命令表） */
} cmd_event_t;

/* cmd_msg_t —— 一次命令解析的结果 */
typedef struct {
    cmd_event_t ev;      /* ev（命令事件） */
    float       value;   /* value（带参命令的数值），单位随事件而定；单字符命令为 0 */
    uint8_t     ch;      /* ch（通道号），只给 CMD_SET_US 用；其余事件为 0 */
} cmd_msg_t;

/* cmd_init —— 打开 USART1 接收中断，字节先进环形缓冲，主循环再取来解析
 * 输入：无
 * 输出：写进 s_rx_head（写入下标）与 s_rx_tail（读出下标）置 0；使能 RXNE 中断与 NVIC（Nested Vectored Interrupt Controller，嵌套向量中断控制器）通道
 */
void cmd_init(void);

/* cmd_poll —— 从环形缓冲取一个字符并解析
 * 输入：无
 * 输出：返回 cmd_msg_t（命令事件与数值）；缓冲空或命令未结束时时 ev = CMD_NONE
 */
cmd_msg_t cmd_poll(void);

/* cmd_rx_total —— 累计收到的字节数，用来区分"线上没信号"和"解析没生效"
 * 输入：无
 * 输出：返回 s_rx_total（收到的字节数）
 */
uint32_t cmd_rx_total(void);

/* cmd_rx_sr —— 最近一次收字节后的 USART1 状态寄存器
 * 输入：无
 * 输出：返回 s_rx_sr（状态寄存器值）；bit1 FE、bit2 NE、bit3 ORE、bit5 RXNE 可判帧错误与溢出
 */
uint16_t cmd_rx_sr(void);

#endif
