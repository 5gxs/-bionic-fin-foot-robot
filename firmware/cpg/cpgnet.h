/* cpgnet.h - 节律网络：纯相位累加 θ += ω·dt，每腿加相位偏置，输出端做占空比整形出 s,c */
#ifndef CPGNET_H
#define CPGNET_H

#include <stdint.h>

#include "robot_cfg.h"

/* cpgnet_t —— 节律网络状态：一个主相位累加器 + 每条腿的相位偏置 + 占空比 β
 * 2026-12-19 起不再用 Hopf 的幅值状态（cpg_t 的 x,y,α,μ），振荡就是 θ 累加再取 sin/cos */
typedef struct {
    float theta;                  /* theta（主相位 θ），单位 rad，0..2π，每拍加 omega*dt */
    float omega;                  /* omega（角频率），单位 rad/s，ω = 2π/T */
    float dt;                     /* dt（控制周期），单位 s */
    float step;                   /* step（每拍相位增量）= omega*dt，单位 rad */
    float beta;                   /* beta（支撑相占空比 β），0..1；0.5 = 支撑:摆动 1:1（β=0.5 时整形前后相同） */
    float phase[ROBOT_N_LEGS];    /* phase（各腿相位偏置 φ_i），单位 rad，初值取 ROBOT_LEG_PHASE 表 */
    float x;                      /* x（主相位余弦 cos θ），只给日志的 x 列用 */
    float y;                      /* y（主相位正弦 sin θ），只给日志的 y 列用 */
} cpgnet_t;

/* cpgnet_init —— 复位主相位到 0，载入角频率与相位表（robot_cfg.h 的 ROBOT_LEG_PHASE）
 * 输入：n（节律网络状态），omega_rad_s（角频率 rad/s），dt（控制周期 s）
 * 输出：写进 n->theta（主相位）= 0、n->omega（角频率）、n->dt（控制周期）、n->step（每拍相位增量）= omega*dt、
 *       n->beta（占空比）= ROBOT_GAIT_BETA、n->phase（各腿相位偏置）逐腿取相位表、
 *       n->x = 1（cos 0）、n->y = 0（sin 0）
 */
void cpgnet_init(cpgnet_t *n, float omega_rad_s, float dt);

/* cpgnet_step —— 推进一个控制周期：θ += ω·dt，溢出 2π 就减一圈（不取模，一次减法就够）
 * 输入：n（节律网络状态）
 * 输出：写进 n->theta（主相位回绕到 0..2π）、n->x = cos(θ)（日志用）、n->y = sin(θ)（日志用）
 */
void cpgnet_step(cpgnet_t *n);

/* cpgnet_reset —— 把主相位直接置到指定值（R 重开一轮时用）
 * 输入：n（节律网络状态），theta0_rad（新的主相位 rad，内部折回 0..2π）
 * 输出：写进 n->theta（主相位）= theta0 折回后的值、n->x/n->y（cos/sin）
 */
void cpgnet_reset(cpgnet_t *n, float theta0_rad);

/* cpgnet_leg_sc —— 取某条腿的 sin 与 cos：θ_i = θ + φ_i，再按 β 做输出相位整形
 * 输入：n（节律网络状态），leg（腿号，>= ROBOT_N_LEGS 时按 0 处理），s（输出 sin 的指针），c（输出 cos 的指针）
 * 输出：写进 *s = sin θ_i'（该腿整形后相位的正弦）、*c = cos θ_i'（余弦），两者满足 s^2 + c^2 = 1；n 只读。
 *       整形：u = θ_i/2π；u<β → θ' = π*u/β（支撑相，慢）；u≥β → θ' = π + π*(u-β)/(1-β)（摆动相，快）
 */
void cpgnet_leg_sc(const cpgnet_t *n, uint8_t leg, float *s, float *c);

/* cpgnet_r —— 取主相位向量 (x,y) 的模（纯相位方案里恒为 1，只给日志 r 列用）
 * 输入：n（节律网络状态）
 * 输出：返回 r = sqrt(x^2+y^2)
 */
float cpgnet_r(const cpgnet_t *n);

/* cpgnet_set_phase —— 改某条腿的相位偏置（步态切换就是换这张表：三角 0/π、四足 0/2π/3/4π/3）
 * 输入：n（节律网络状态），leg（腿号，越界直接忽略），phase_rad（相位偏置 rad）
 * 输出：写进 n->phase[leg]（该腿相位偏置）
 */
void cpgnet_set_phase(cpgnet_t *n, uint8_t leg, float phase_rad);

/* cpgnet_set_omega —— 运行期改角频率，重算每拍相位增量，相位不跳变
 * 输入：n（节律网络状态），omega_rad_s（角频率 rad/s）
 * 输出：写进 n->omega（角频率）与 n->step（每拍相位增量）= omega*dt；theta 不动，所以相位连续
 */
void cpgnet_set_omega(cpgnet_t *n, float omega_rad_s);

/* cpgnet_set_beta —— 运行期改支撑相占空比 β（夹到 0.1..0.9，防除零）
 * 输入：n（节律网络状态），beta（支撑相占空比 β）
 * 输出：写进 n->beta（夹紧后的占空比）
 */
void cpgnet_set_beta(cpgnet_t *n, float beta);

#endif
