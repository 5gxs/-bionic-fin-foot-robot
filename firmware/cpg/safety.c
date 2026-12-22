/* safety.c - 安全层实现：逐关节限位与限速、母线监测 */
#include "safety.h"

/* clampf —— 把值夹到 [lo, hi] 区间
 * 输入：v（待夹紧的值），lo（下限），hi（上限）
 * 输出：夹紧后的值
 */
static float clampf(float v, float lo, float hi)
{
    /* 低于下限取 lo，高于上限取 hi，否则原样返回 */
    return v < lo ? lo : (v > hi ? hi : v);
}

void safety_init(safety_t *s, float dt_ctrl)
{
    uint16_t i;   /* i（关节下标）0..ROBOT_N_JOINTS-1 */

    s->cfg.lim_th1  = 85.0f;
    s->cfg.lim_th2  = 60.0f;
    s->cfg.lim_th3  = 90.0f;   /* 2026-12-20 行走站姿 th3=−82.98°（CH2 600µs）→ 80→90；物理行程 −91.98°(500µs) */
    s->cfg.slew_dps = 600.0f;
    s->cfg.vb_uv    = 6.40f;
    s->cfg.vb_ov    = 8.60f;

    s->dt        = dt_ctrl;
    s->slew_step = s->cfg.slew_dps * dt_ctrl;   /* slew_step（每拍允许变化量）= slew_dps（degrees per second，度每秒）* dt（delta time，时间步长）= 3 度/拍 */

    for (i = 0u; i < ROBOT_N_JOINTS; ++i) {
        s->th_prev[i] = 0.0f;
        s->th_out[i]  = 0.0f;
    }
    s->vb_filt     = 0.0f;
    s->flags_clamp = 0u;
    s->flags_slew  = 0u;
    s->flags_vb    = 0u;
}

void safety_apply(safety_t *s, const float th_deg[ROBOT_N_JOINTS])
{
    uint16_t i;   /* i（关节下标）*/

    s->flags_clamp = 0u;
    s->flags_slew  = 0u;

    /* 逐关节处理，互不影响；限位按关节号 0/1/2 取 th1/th2/th3 的阈值 */
    for (i = 0u; i < ROBOT_N_JOINTS; ++i) {
        const float lim = (i % ROBOT_JOINTS_PER_LEG == 0u) ? s->cfg.lim_th1
                        : (i % ROBOT_JOINTS_PER_LEG == 1u) ? s->cfg.lim_th2
                                                           : s->cfg.lim_th3;   /* lim（该关节限位，度）*/
        /* v = clamp(th, -lim, lim) */
        float v = clampf(th_deg[i], -lim, lim);
        /* 夹紧后与原值不同，说明该关节被限位了 */
        if (v != th_deg[i]) s->flags_clamp |= (uint32_t)1u << i;

        /* d = v - th_prev；|d| > slew_step 时 v = th_prev ± slew_step */
        const float d = v - s->th_prev[i];   /* d（本拍想要的变化量）单位度 */
        /* 上涨过快，只允许走 slew_step */
        if (d > s->slew_step) {
            v = s->th_prev[i] + s->slew_step;
            s->flags_slew |= (uint32_t)1u << i;
        /* 下降过快，只允许退 slew_step */
        } else if (d < -s->slew_step) {
            v = s->th_prev[i] - s->slew_step;
            s->flags_slew |= (uint32_t)1u << i;
        }

        s->th_out[i]  = v;
        s->th_prev[i] = v;
    }
}

void safety_vbus(safety_t *s, float v)
{
    /* 分压未接或未采到，清空母线标志并直接返回 */
    if (v <= 0.0f) {
        s->flags_vb = 0u;
        return;
    }
    /* 首拍直接取采样值，避免从 0 慢慢爬上来 */
    if (s->vb_filt <= 0.0f) {
        s->vb_filt = v;
    /* 之后做一阶低通：vb_filt += 0.02*(v - vb_filt)，200 Hz 下时间常数约 0.25 s */
    } else {
        s->vb_filt += 0.02f * (v - s->vb_filt);
    }

    s->flags_vb = 0u;
    /* 低通值低于欠压阈值 */
    if (s->vb_filt < s->cfg.vb_uv) s->flags_vb |= SF_VB_UV;
    /* 低通值高于过压阈值 */
    if (s->vb_filt > s->cfg.vb_ov) s->flags_vb |= SF_VB_OV;
}

uint32_t safety_flags_j(const safety_t *s)
{
    return (uint32_t)(s->flags_clamp | s->flags_slew);   /* flags = flags_clamp | flags_slew */
}

uint16_t safety_flags_vb(const safety_t *s)
{
    return s->flags_vb;
}
