/* cpgnet.c - 节律网络实现：纯相位累加 → 每腿相位偏置 → 输出相位整形（占空比 β） */
#include <math.h>
#include "cpgnet.h"

#define PI_F   3.14159265f   /* PI_F（圆周率 π） */
#define TWO_PI 6.28318531f   /* TWO_PI（2π） */

void cpgnet_init(cpgnet_t *n, float omega_rad_s, float dt)
{
    /* 相位表编译期就定：切片 {0}，整机三角 {0, π, 0, π, 0, π} */
    static const float ph_tab[ROBOT_N_LEGS] = ROBOT_LEG_PHASE;
    uint8_t leg;   /* leg（腿号）0..ROBOT_N_LEGS-1 */

    n->theta = 0.0f;
    n->omega = omega_rad_s;
    n->dt    = dt;
    n->step  = omega_rad_s * dt;
    n->beta  = ROBOT_GAIT_BETA;
    n->x     = 1.0f;
    n->y     = 0.0f;
    for (leg = 0u; leg < ROBOT_N_LEGS; ++leg) n->phase[leg] = ph_tab[leg];
}

void cpgnet_step(cpgnet_t *n)
{
    /* θ += ω·dt，溢出 2π 减一圈；float32 下要回绕，否则 θ 涨大后 ulp 大到吞掉每拍增量 */
    n->theta += n->step;
    if (n->theta >= TWO_PI) n->theta -= TWO_PI;
    /* x,y 只是日志两列（主相位的 cos/sin），算法本身只用 theta */
    n->x = cosf(n->theta);
    n->y = sinf(n->theta);
}

void cpgnet_reset(cpgnet_t *n, float theta0_rad)
{
    float t = theta0_rad;   /* t（折回 0..2π 后的主相位）*/

    /* 折回 0..2π；调用方一般给 0 */
    while (t >= TWO_PI) t -= TWO_PI;
    while (t < 0.0f)    t += TWO_PI;
    n->theta = t;
    n->x = cosf(t);
    n->y = sinf(t);
}

void cpgnet_leg_sc(const cpgnet_t *n, uint8_t leg, float *s, float *c)
{
    float th, u, tp;   /* th（该腿相位 θ_i）、u（归一化相位 0..1）、tp（整形后的相位 θ'）*/

    /* 腿号越界时退回 0 号腿，避免读越界 */
    if (leg >= ROBOT_N_LEGS) leg = 0u;
    th = n->theta + n->phase[leg];
    if (th >= TWO_PI) th -= TWO_PI;
    u = th / TWO_PI;

    /* 输出相位整形：u<β 支撑相（慢，θ' 走 0..π，cos 从 +1 到 -1），u≥β 摆动相（快，θ' 走 π..2π）
     * β=0.5 时两段都退化成 θ' = θ（即不整形） */
    if (u < n->beta) tp = PI_F * u / n->beta;
    else             tp = PI_F + PI_F * (u - n->beta) / (1.0f - n->beta);

    *s = sinf(tp);
    *c = cosf(tp);
}

float cpgnet_r(const cpgnet_t *n)
{
    return sqrtf(n->x * n->x + n->y * n->y);   /* 纯相位方案恒为 1 */
}

void cpgnet_set_omega(cpgnet_t *n, float omega_rad_s)
{
    n->omega = omega_rad_s;
    n->step  = omega_rad_s * n->dt;   /* theta 不动，改的是每拍增量 → 相位连续 */
}

void cpgnet_set_phase(cpgnet_t *n, uint8_t leg, float phase_rad)
{
    if (leg >= ROBOT_N_LEGS) return;   /* 越界直接忽略 */
    n->phase[leg] = phase_rad;
}

void cpgnet_set_beta(cpgnet_t *n, float beta)
{
    if (beta < 0.1f) beta = 0.1f;   /* 夹到 0.1..0.9，β 不能是 0 或 1（会除零） */
    if (beta > 0.9f) beta = 0.9f;
    n->beta = beta;
}
