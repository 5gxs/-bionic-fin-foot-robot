/* servo.h - 执行层：关节角到舵机脉宽的标定与下发 */
#ifndef SERVO_H
#define SERVO_H

#include <stdint.h>
#include "robot_cfg.h"
#include "pca9685.h"

/* servo_cfg_t —— 单个关节的舵机标定 */
typedef struct {
    int8_t  dir;      /* dir（方向符号），+1 或 -1，装配方向反了就在这里改 */
    float   offset;   /* offset（机械中位偏差），单位度 */
    uint8_t chip;     /* chip（该关节挂在第几片 PCA9685），从 0 起 */
    uint8_t ch;       /* ch（该片上的通道号），0..15 */
} servo_cfg_t;

/* servo_t —— 执行层状态：器件句柄 + 每个关节的标定表 */
typedef struct {
    pca9685_t  pca[ROBOT_PCA9685_COUNT];   /* pca（各片 PCA9685 句柄） */
    servo_cfg_t cfg[ROBOT_N_JOINTS];       /* cfg（各关节标定） */
    uint16_t   us[ROBOT_N_JOINTS];         /* us（各关节最近一次下发的脉宽），单位 us */
    uint8_t    ready;                      /* ready（初始化成功标志），1 = 可以下发 */
    uint8_t    man_on;                      /* man_on（手动点动开关）1 = 指定通道改由 u 命令写脉宽 */
    uint8_t    man_ch;                      /* man_ch（手动点动的通道号），0..15 */
    uint16_t   man_us;                      /* man_us（手动点动的脉宽），单位 us */
} servo_t;

/* servo_init —— 初始化各片 PCA9685 并先全部关断，再逐通道回中位（每通道间隔 50 ms）
 * 输入：s（执行层状态），dt_ms（回中位时每通道之间的间隔，单位 ms，建议 50）
 * 输出：写进 s->pca（各片句柄）、s->cfg（标定表，全部 dir=+1、offset=0、按 16 通道分片）、
 *       s->ready（初始化成功标志）= 1；器件写失败时为 0
 */
void servo_init(servo_t *s, uint16_t dt_ms);

/* servo_write —— 把全部关节角换成脉宽下发
 * 输入：s（执行层状态），th_deg（全部关节角，单位度，下标 = 腿号*3 + 关节号）
 * 输出：写进各片 PCA9685 的通道寄存器，脉宽 = 1500 + dir*(th_deg + offset)*2000/180，夹到 500..2500 us；
 *       未初始化成功时什么都不写
 */
void servo_write(servo_t *s, const float th_deg[ROBOT_N_JOINTS]);

/* servo_last_us —— 取某关节最近一次下发的脉宽，供日志使用
 * 输入：s（执行层状态），joint（关节下标，越界返回 0）
 * 输出：返回上次下发的脉宽，单位 us；未下发过返回 0
 */
uint16_t servo_last_us(const servo_t *s, uint16_t joint);

/* servo_manual —— 让一个通道脱离控制链、直接写死脉宽，用来认通道号与找机械中位
 * 输入：s（执行层状态），ch（通道号 0..15），us（脉宽，夹到 500..2500）
 * 输出：写进 s->man_on/man_ch/man_us，并立即写一次该通道寄存器
 */
void servo_manual(servo_t *s, uint8_t ch, uint16_t us);

/* servo_manual_off —— 取消手动点动，该通道交回控制链
 * 输入：s（执行层状态）
 * 输出：s->man_on 清 0
 */
void servo_manual_off(servo_t *s);

/* servo_off —— 全部通道关断
 * 输入：s（执行层状态）
 * 输出：写进各片 PCA9685 的关断位
 */
void servo_off(servo_t *s);

#endif
