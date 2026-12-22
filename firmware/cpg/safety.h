/* safety.h - 安全层：逐关节软件限位、变化率限制、母线电压监测 */
#ifndef SAFETY_H
#define SAFETY_H

#include <stdint.h>
#include "robot_cfg.h"

#define SF_VB_UV 0x0001u   /* SF_VB_UV（母线欠压）*/
#define SF_VB_OV 0x0002u   /* SF_VB_OV（母线过压）*/

/* safety_cfg_t —— 阈值参数，初始化时写一次，运行期不改 */
typedef struct {
    float lim_th1;    /* lim_th1（th1 限位），单位度，±85 */
    float lim_th2;    /* lim_th2（th2 限位），单位度，±60，实测行程 ±39.3 */
    float lim_th3;    /* lim_th3（th3 限位），单位度，±90（12-20 由 80 改，站姿要用到 −83） */
    float slew_dps;   /* slew_dps（每拍允许的最大角速度），单位度/秒，600 */
    float vb_uv;      /* vb_uv（欠压阈值），单位 V，6.40 */
    float vb_ov;      /* vb_ov（过压阈值），单位 V，8.60 */
} safety_cfg_t;

/* safety_t —— 安全层状态：每个关节的上一拍下发值 + 母线滤波值 + 异常标志 */
typedef struct {
    safety_cfg_t cfg;                    /* cfg（阈值参数） */
    float dt;                            /* dt（控制周期），单位 s */
    float slew_step;                     /* slew_step（每拍允许变化量），单位度 */
    float th_prev[ROBOT_N_JOINTS];       /* th_prev（各关节上一拍已限幅角度），单位度 */
    float th_out[ROBOT_N_JOINTS];        /* th_out（各关节本拍下发角度），单位度 */
    float vb_filt;                       /* vb_filt（母线电压一阶低通值），单位 V */
    uint32_t flags_clamp;                /* flags_clamp（限位标志），bit i = 关节 i 被限位 */
    uint32_t flags_slew;                 /* flags_slew（限速标志），bit i = 关节 i 被变化率限制 */
    uint16_t flags_vb;                   /* flags_vb（母线异常标志） */
} safety_t;

/* safety_init —— 载入默认阈值，并算出每拍允许的变化量
 * 输入：s（安全层状态），dt_ctrl（控制周期 s，必须与 safety_apply 的调用周期一致）
 * 输出：写进 lim_th1 = 85（th1 限位）、lim_th2 = 60（th2 限位）、lim_th3 = 90（th3 限位），单位度；
 *       slew_dps = 600（每拍允许的最大角速度，度/秒）、vb_uv = 6.40（欠压阈值）、vb_ov = 8.60（过压阈值），单位 V；
 *       dt = dt_ctrl（控制周期）、slew_step = slew_dps*dt（每拍允许变化量）；
 *       th_prev（各关节上一拍角度）/th_out（各关节本拍下发角度）全 0、vb_filt = 0（母线低通值）、
 *       flags_clamp（限位标志）= 0、flags_slew（限速标志）= 0、flags_vb（母线标志）= 0
 */
void safety_init(safety_t *s, float dt_ctrl);

/* safety_apply —— 先把每个关节角夹进限位，再限制每拍变化量（先限位再限速，顺序不能反）
 * 输入：s（安全层状态），th_deg（gait 算出的全部关节角，度，下标 = 腿号*3 + 关节号）
 * 输出：逐关节写进 s->th_out[i]（本拍下发角度）与 s->th_prev[i]（上一拍角度）= clamp(th, -lim, lim)，
 *       再按 slew_step（每拍允许变化量）截断；被夹紧的关节位写进 s->flags_clamp（限位标志），
 *       被限速的关节位写进 s->flags_slew（限速标志）；输入数组不改，也不回写 gait（映射层状态）
 */
void safety_apply(safety_t *s, const float th_deg[ROBOT_N_JOINTS]);

/* safety_vbus —— 记录一次母线电压采样，内部做一阶低通后判欠压/过压
 * 输入：s（安全层状态），v（母线电压，单位 V，已按分压比还原；0 或负数表示分压未接）
 * 输出：v <= 0（分压未接）时只把 s->flags_vb（母线标志）清零；否则写进 s->vb_filt（母线低通值），
 *       首拍直接 = v，之后 += 0.02*(v - vb_filt)；再按 vb_filt 与 vb_uv（欠压阈值）/vb_ov（过压阈值）
 *       的比较结果写进 s->flags_vb
 */
void safety_vbus(safety_t *s, float v);

/* safety_flags_j —— 取关节异常标志
 * 输入：s（安全层状态）
 * 输出：返回 flags（uint32_t）= flags_clamp（限位标志）| flags_slew（限速标志）
 */
uint32_t safety_flags_j(const safety_t *s);

/* safety_flags_vb —— 取母线异常标志
 * 输入：s（安全层状态）
 * 输出：返回 flags_vb（uint16_t，含 SF_VB_UV 与 SF_VB_OV）
 */
uint16_t safety_flags_vb(const safety_t *s);

#endif
