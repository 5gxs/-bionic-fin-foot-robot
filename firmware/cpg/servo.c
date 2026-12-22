/* servo.c - 舵机标定与下发：角度 -> 1500±脉宽，180 度舵机 2000 us（microsecond，微秒）对应 180 度 */
#include "servo.h"
#include "board.h"

#define SERVO_MID_US   1500   /* SERVO_MID_US（microseconds，中位脉宽）单位 us */
#define SERVO_SPAN_US  2000   /* SERVO_SPAN_US（microseconds，满行程脉宽）单位 us，对应 180 度 */
#define SERVO_DEG_FULL 180.0f /* SERVO_DEG_FULL（满行程角度）单位度 */
#define SERVO_MIN_US   500    /* SERVO_MIN_US（microseconds，允许的最小脉宽）单位 us，取舵机规格 500-2500 */
#define SERVO_MAX_US   2500   /* SERVO_MAX_US（microseconds，允许的最大脉宽）单位 us，取舵机规格 500-2500 */
#define SERVO_MANUAL_MIN_US 500   /* 手动点动 u 的允许下限，取舵机规格 500-2500（2026-12-18 实测 3 只跑满无干涉；低于 500 会失锁漂移） */
#define SERVO_MANUAL_MAX_US 2500  /* 手动点动 u 的允许上限，取舵机规格 500-2500 */

void servo_init(servo_t *s, uint16_t dt_ms)
{
    uint8_t  chip;   /* chip（片号）0..ROBOT_PCA9685_COUNT-1 */
    uint16_t i;      /* i（关节下标）*/

    s->ready = 0u;
    s->man_on = 0u;
    s->man_ch = 0u;
    s->man_us = (uint16_t)SERVO_MID_US;
    /* 逐片初始化：地址 0x40 起 */
    for (chip = 0u; chip < ROBOT_PCA9685_COUNT; ++chip) {
        if (pca9685_init(&s->pca[chip], (uint8_t)(0x40u + chip)) != 0) return;
    }
    /* 标定表默认值：方向全 +1、中位偏差 0、前 16 关节在第一片 */
    for (i = 0u; i < ROBOT_N_JOINTS; ++i) {
        s->cfg[i].dir    = 1;
        s->cfg[i].offset = 0.0f;
        s->cfg[i].chip   = (uint8_t)(i / 16u);
        s->cfg[i].ch     = (uint8_t)(i % 16u);
    }

#if ROBOT_PROFILE == ROBOT_PROFILE_SLICE
    /* 机械中位实测（2026-12-20 装配调整后，u 手动定中）：CH0=1488、CH1=1588、CH2=1833 us
     * offset(度) = (实测脉宽 - 1500) * 180 / 2000 */
    s->cfg[0].offset = -1.08f;
    s->cfg[1].offset =  7.92f;
    s->cfg[2].offset = 29.97f;
#endif

    servo_off(s);
    /* 逐通道错峰回中位（用 offset 后的中位），避免 24 只同时启动拉塌母线 */
    for (i = 0u; i < ROBOT_N_JOINTS; ++i) {
        float deg = (float)s->cfg[i].dir * s->cfg[i].offset;
        uint16_t mid = (uint16_t)((float)SERVO_MID_US + deg * (float)SERVO_SPAN_US / SERVO_DEG_FULL);
        pca9685_set_us(&s->pca[s->cfg[i].chip], s->cfg[i].ch, mid);
        HAL_Delay(dt_ms);
    }
    s->ready = 1u;
}

void servo_write(servo_t *s, const float th_deg[ROBOT_N_JOINTS])
{
    uint16_t i;   /* i（关节下标）*/

    /* 没初始化成功就不下发，避免写到未知器件；us 记 0 让日志显示"没在输出"，不留旧脉宽骗人 */
    if (!s->ready) {
        for (i = 0u; i < ROBOT_N_JOINTS; ++i) s->us[i] = 0u;
        return;
    }

    for (i = 0u; i < ROBOT_N_JOINTS; ++i) {
        float deg = (float)s->cfg[i].dir * (th_deg[i] + s->cfg[i].offset);   /* deg（该关节的标定后角度，度）*/
        /* pulse = 1500 + deg*2000/180 */
        float pulse = (float)SERVO_MID_US + deg * (float)SERVO_SPAN_US / SERVO_DEG_FULL;
        uint16_t us;   /* us（microsecond，夹紧后的脉宽）单位 us */

        /* 夹到 500..2500 us（舵机规格），防止越界把舵机顶到机械限位 */
        if (pulse < (float)SERVO_MIN_US) pulse = (float)SERVO_MIN_US;
        if (pulse > (float)SERVO_MAX_US) pulse = (float)SERVO_MAX_US;
        us = (uint16_t)pulse;
        /* 手动点动期间，被点的那一路不受控制链摆布 */
        if (s->man_on && s->cfg[i].chip == 0u && s->cfg[i].ch == s->man_ch) us = s->man_us;
        s->us[i] = us;

        pca9685_set_us(&s->pca[s->cfg[i].chip], s->cfg[i].ch, us);
    }
}

uint16_t servo_last_us(const servo_t *s, uint16_t joint)
{
    /* 越界按 0 处理 */
    if (joint >= ROBOT_N_JOINTS) return 0u;
    return s->us[joint];
}

void servo_manual(servo_t *s, uint8_t ch, uint16_t us)
{
    /* 越界通道号直接忽略，避免写到别的片上 */
    if (ch >= 16u) return;
    if (us < (uint16_t)SERVO_MANUAL_MIN_US) us = (uint16_t)SERVO_MANUAL_MIN_US;
    if (us > (uint16_t)SERVO_MANUAL_MAX_US) us = (uint16_t)SERVO_MANUAL_MAX_US;

    s->man_on = 1u;
    s->man_ch = ch;
    s->man_us = us;
    pca9685_set_us(&s->pca[0], ch, us);
}

void servo_manual_off(servo_t *s)
{
    s->man_on = 0u;
}

void servo_off(servo_t *s)
{
    uint8_t chip;   /* chip（片号）*/

    for (chip = 0u; chip < ROBOT_PCA9685_COUNT; ++chip) {
        pca9685_all_off(&s->pca[chip]);
    }
}
