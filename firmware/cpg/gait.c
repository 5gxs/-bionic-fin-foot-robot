/* gait.c - 映射层实现：游动 / 行走两套单腿映射，展开量与行走权重各走 0.4 s 平滑斜坡 */
#include <math.h>
#include "gait.h"

#define DEG2RAD 0.017453293f   /* DEG2RAD（角度转弧度的比例因子）= pi/180 */

/* clampf —— 把值夹到 [lo, hi] 区间
 * 输入：v（待夹紧的值），lo（下限），hi（上限）
 * 输出：夹紧后的值
 */
static float clampf(float v, float lo, float hi)
{
    /* 低于下限取 lo，高于上限取 hi，否则原样返回 */
    return v < lo ? lo : (v > hi ? hi : v);
}

/* smootherstep —— 5 次平滑阶跃：e(0)=0、e(1)=1、两端导数为 0（起步收尾不顿）
 * 输入：u（进度 0..1）
 * 输出：e = 6u^5 - 15u^4 + 10u^3 = u^3*(u*(6u-15)+10)
 */
static float smootherstep(float u)
{
    return u * u * u * (u * (6.0f * u - 15.0f) + 10.0f);
}

void gait_init(gait_t *g, float dt_ctrl)
{
    uint8_t leg;   /* leg（腿号）0..GAIT_N_LEGS-1 */

    g->cfg.l2     = 90.0f;    /* 髋→膝 大腿 */
    g->cfg.l3     = 163.0f;   /* 膝→足底 小腿 */
    g->cfg.rc     = 79.0f;
    g->cfg.h0     = 50.0f;
    g->cfg.A_att  = 20.0f;
    g->cfg.th1_0  = 0.0f;
    g->cfg.beta   = 0.0f;
    g->cfg.A_yaw  = 20.0f;    /* 行走髋 yaw 摆幅，度 */
    g->cfg.H_lift = 40.0f;    /* 行走抬腿高度，mm（相对站姿） */
    g->cfg.K_knee = 8.0f;     /* 行走摆动相膝多收角，度（θ3=θ3s+K*lift，正值=小腿向上收） */
    g->cfg.th2_s  = -14.94f;  /* 行走站姿髋俯仰角 θ2s，度（CH1 1400µs，2026-12-20 用户定） */
    g->cfg.psi0   = 68.04f;   /* 行走站姿小腿绝对角 ψ0 = θ2s−θ3s（th3=−82.98＝CH2 600µs），度 */

    /* 站姿几何：足端 (x0 前伸, z0 在下)，leff 髋轴到足端，alpha0 方向角 */
    {
        const float th2s = g->cfg.th2_s * DEG2RAD;   /* θ2s，rad */
        const float ps0  = g->cfg.psi0 * DEG2RAD;    /* ψ0，rad */
        g->x0     = g->cfg.l2 * cosf(th2s) + g->cfg.l3 * cosf(ps0);
        g->z0     = g->cfg.l2 * sinf(th2s) + g->cfg.l3 * sinf(ps0);
        g->leff   = sqrtf(g->x0 * g->x0 + g->z0 * g->z0);
        g->alpha0 = atan2f(g->z0, g->x0);
    }

    g->d       = 0.0f;
    g->d_cmd   = 0.0f;
    g->d_start = 0.0f;
    g->u       = 1.0f;
    g->du_rate = dt_ctrl / 0.4f;   /* 0.4 s 走完斜坡 */

    g->walk       = 0.0f;          /* 默认全游动，陆地状态由 gait_set_walk(1) 拉过来 */
    g->walk_cmd   = 0.0f;
    g->walk_start = 0.0f;
    g->walk_u     = 1.0f;
    g->walk_rate  = dt_ctrl / 0.4f;

    /* 逐腿清角并定左右符号：偶数腿在左侧，奇数腿在右侧 */
    for (leg = 0u; leg < GAIT_N_LEGS; ++leg) {
        g->dir[leg] = ((leg & 1u) == 0u) ? 1 : -1;
        g->th1[leg] = 0.0f;
        g->th2[leg] = 0.0f;
        g->th3[leg] = 0.0f;
        g->psi[leg] = 0.0f;
    }
}

void gait_set_spread(gait_t *g, float d_cmd)
{
    const float t = clampf(d_cmd, 0.0f, 1.0f);   /* t（夹紧后的目标值）*/
    /* 目标与登记值不同才重新起坡；同一目标重复调用等于无操作 */
    if (t != g->d_cmd) {
        g->d_start = g->d;
        g->d_cmd   = t;
        g->u       = 0.0f;
    }
}

void gait_set_walk(gait_t *g, float walk_cmd)
{
    const float t = clampf(walk_cmd, 0.0f, 1.0f);   /* t（夹紧后的目标值）*/
    /* 目标与登记值不同才重新起坡；同一目标重复调用等于无操作 */
    if (t != g->walk_cmd) {
        g->walk_start = g->walk;
        g->walk_cmd   = t;
        g->walk_u     = 0.0f;
    }
}

void gait_update(gait_t *g, const cpgnet_t *net)
{
    uint8_t leg;   /* leg（腿号）0..GAIT_N_LEGS-1 */

    /* 扇面展开量斜坡：斜坡未走完才推进 */
    if (g->u < 1.0f) {
        g->u += g->du_rate;
        /* 到 1 就停住，不越界 */
        if (g->u > 1.0f) g->u = 1.0f;
        const float e = smootherstep(g->u);   /* e（进度曲线值）*/
        /* d = d_start + (d_cmd - d_start)*e */
        g->d = g->d_start + (g->d_cmd - g->d_start) * e;
    }
    /* 行走权重斜坡：同样是 0.4 s 的 smootherstep */
    if (g->walk_u < 1.0f) {
        g->walk_u += g->walk_rate;
        if (g->walk_u > 1.0f) g->walk_u = 1.0f;
        const float ew = smootherstep(g->walk_u);   /* ew（行走进度曲线值）*/
        g->walk = g->walk_start + (g->walk_cmd - g->walk_start) * ew;
    }

    /* 常数先搬到寄存器：俯仰幅值与行走摆幅换成弧度；sin(th2_s)、H/l2 预乘 */
    const float Aa       = g->cfg.A_att * DEG2RAD;   /* Aa（俯仰幅值，rad）*/
    const float th2s     = g->cfg.th2_s * DEG2RAD;   /* 站姿髋俯仰角 θ2s，rad */
    const float psi0     = g->cfg.psi0 * DEG2RAD;    /* 站姿小腿绝对角 ψ0，rad */
    const float th3s     = th2s - psi0;              /* 站姿踝角 θ3s（与髋反号），rad */
    const float ww       = g->walk;                        /* ww（行走权重 0..1）*/
    const float ws       = 1.0f - ww;                      /* ws（游动权重）*/

    /* 逐腿算：游动映射 → 行走映射 → 按 walk 权重混合 */
    for (leg = 0u; leg < GAIT_N_LEGS; ++leg) {
        float s, cc;   /* s（该腿整形后相位的 sin）、cc（cos）*/

        cpgnet_leg_sc(net, leg, &s, &cc);

        /* ---- 游动映射（原式，gait.c:81-92）：扇面以形心为单位上下摆、整体俯仰 psi ---- */
        const float psi_swim = -Aa * g->d * cc;
        const float z_swim   = g->cfg.h0 * g->d * s;
        const float th2_swim = asinf(clampf((z_swim - g->cfg.rc * sinf(psi_swim)) / g->cfg.l2, -1.0f, 1.0f));
        const float th3_swim = psi_swim - th2_swim;
        const float th1_swim = (float)g->dir[leg] * (g->cfg.th1_0 + g->cfg.beta);   /* 度 */

        /* ---- 行走映射：lift = max(0,-s)，支撑相 s≥0 → lift=0 落地；摆动相 s<0 → 0→1→0 抬腿 ---- */
        const float lift     = (s < 0.0f) ? -s : 0.0f;
        const float zt       = g->z0 - g->cfg.H_lift * lift;                        /* 目标足端高度 z，mm */
        const float th3_walk = th3s + g->cfg.K_knee * lift * DEG2RAD;               /* 摆动相膝多收：θ3 变大=小腿向上、腿收短 */
        const float Pk       = g->cfg.l2 + g->cfg.l3 * cosf(th3_walk);              /* P = l2 + l3 cosθ3 */
        const float Qk       = g->cfg.l3 * sinf(th3_walk);                          /* Q = l3 sinθ3 */
        const float Rk       = sqrtf(Pk * Pk + Qk * Qk);                            /* R（髋轴到足端距离）*/
        const float phik     = atan2f(Qk, Pk);                                      /* φ = atan2(Q, P) */
        const float th2_walk = asinf(clampf(zt / Rk, -1.0f, 1.0f)) + phik;          /* 两连杆逆解：θ3 定后解 θ2 */
        const float psi_walk = th2_walk - th3_walk;                                 /* 小腿绝对角 θ2−θ3 */
        const float th1_walk = (float)g->dir[leg] * (g->cfg.th1_0 + g->cfg.beta + g->cfg.A_yaw * cc);   /* 度 */

        /* ---- 混合：walk=0 全游动、walk=1 全行走；th1 两项都是度，混完再换 rad ---- */
        g->th1[leg] = (ws * th1_swim + ww * th1_walk) * DEG2RAD;
        g->th2[leg] = ws * th2_swim + ww * th2_walk;
        g->th3[leg] = ws * th3_swim + ww * th3_walk;
        g->psi[leg] = ws * psi_swim + ww * psi_walk;   /* 行走段几何角 ψ = th2 − th3 */
    }
}
