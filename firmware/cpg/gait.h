/* gait.h - 映射层：把各腿的振荡相位换成三个关节角（游动 / 行走两套单腿映射，0.4 s 平滑混合） */
#ifndef GAIT_H
#define GAIT_H

#include <stdint.h>

#include "cpgnet.h"
#include "robot_cfg.h"

#define GAIT_N_LEGS ROBOT_N_LEGS   /* GAIT_N_LEGS（映射层的腿数）直接取整机/切片配置 */

/* gait_cfg_t —— 机构的几何与幅值参数，初始化时写一次 */
typedef struct {
    float l2;       /* l2（髋→膝的大腿长），单位 mm，游动与行走共用，90 */
    float l3;       /* l3（膝→足底的小腿长），单位 mm，行走抬腿用，163 */
    float rc;       /* rc（扇面形心到关节 3 轴的距离），单位 mm */
    float h0;       /* h0（扇面形心的垂向幅值），单位 mm */
    float A_att;    /* A_att（扇面俯仰幅值），单位度 */
    float th1_0;    /* th1_0（髋 yaw 中位角），单位度 */
    float beta;     /* beta（共模偏航偏置），单位度 */
    float A_yaw;    /* A_yaw（行走髋 yaw 摆幅），单位度，默认 20 */
    float H_lift;   /* H_lift（行走抬腿高度，相对站姿），单位 mm，默认 40 */
    float K_knee;   /* K_knee（行走摆动相膝多收角，th3 = θ3s + K_knee*lift），单位度，默认 8 */
    float th2_s;    /* th2_s（行走站姿髋俯仰角 θ2s），单位度，默认 −14.94（CH1=1400µs） */
    float psi0;     /* psi0（行走站姿小腿绝对角 ψ0 = θ2s−θ3s，踝与髋反号），单位度，默认 68.04（th3=−82.98＝CH2 600µs） */
} gait_cfg_t;

/* gait_t —— 映射层状态：两路斜坡（扇面展开量 d、行走权重 walk）+ 每条腿的三个关节角 */
typedef struct {
    gait_cfg_t cfg;                     /* cfg（几何与幅值参数） */
    float d;                            /* d（实际展开量），0..1，1 = 全鳍游动 */
    float d_cmd;                        /* d_cmd（目标展开量），0..1 */
    float d_start;                      /* d_start（本次斜坡起点） */
    float u;                            /* u（斜坡进度），0..1 */
    float du_rate;                      /* du_rate（每拍进度增量）= dt/0.4 */
    float walk;                         /* walk（实际行走权重），0 = 全游动、1 = 全行走 */
    float walk_cmd;                     /* walk_cmd（目标行走权重），0..1 */
    float walk_start;                   /* walk_start（本次行走斜坡起点） */
    float walk_u;                       /* walk_u（行走斜坡进度），0..1 */
    float walk_rate;                    /* walk_rate（每拍进度增量）= dt/0.4 */
    int8_t dir[GAIT_N_LEGS];            /* dir（各腿左右符号），+1 左、-1 右，镜像用 */
    float th1[GAIT_N_LEGS];             /* th1（各腿髋 yaw），单位 rad */
    float th2[GAIT_N_LEGS];             /* th2（各腿髋俯仰，CH1），单位 rad */
    float th3[GAIT_N_LEGS];             /* th3（各腿膝，CH2），单位 rad */
    float psi[GAIT_N_LEGS];             /* psi（游动映射变量，th3=psi−th2；行走=ψ0−δ=θ2−θ3），单位 rad */
    float x0;                           /* x0（站姿足端前伸），单位 mm，gait_init 算 */
    float z0;                           /* z0（站姿足端在髋轴下方距离），单位 mm */
    float leff;                         /* leff（髋轴到足端距离），单位 mm */
    float alpha0;                       /* alpha0（站姿足端方向角 atan2(z0,x0)），rad */
} gait_t;

/* gait_init —— 写入几何参数与行走初值，初始化各腿左右符号，并整表复位到零位
 * 输入：g（映射层状态），dt_ctrl（控制周期 s）
 * 输出：写进 l2 = 90、l3 = 163、rc = 79、h0 = 50（单位 mm）；A_att = 20、th1_0 = 0、beta = 0、
 *       A_yaw = 20（度）、H_lift = 40（mm）、K_knee = 8（度）、th2_s = −14.94、psi0 = 68.04（度）；
 *       x0/z0/leff/alpha0 = 由 th2_s、psi0、l2、l3 算出的站姿几何；
 *       d = 0、d_cmd = 0、d_start = 0、u = 1、du_rate = dt/0.4；
 *       walk = 0、walk_cmd = 0、walk_start = 0、walk_u = 1、walk_rate = dt/0.4；
 *       dir（左右符号）偶数腿 +1、奇数腿 -1；th1/th2/th3/psi（各腿关节角与绝对角）全为 0
 */
void gait_init(gait_t *g, float dt_ctrl);

/* gait_set_spread —— 下达展开指令：只登记目标并启动斜坡，d（实际展开量）不立刻跳变
 * 输入：g（映射层状态），d_cmd（目标展开量，内部夹到 0..1）
 * 输出：写进 g->d_cmd（目标展开量）= 夹到 0..1 的目标、g->d_start（本次斜坡起点）= 当前 d（实际展开量）、
 *       g->u（斜坡进度）= 0；目标相同时三个字段都不写
 */
void gait_set_spread(gait_t *g, float d_cmd);

/* gait_set_walk —— 下达行走/游动切换：只登记目标并启动 0.4 s 斜坡，walk（行走权重）不立刻跳变
 * 输入：g（映射层状态），walk_cmd（目标行走权重，内部夹到 0..1；1 = 行走、0 = 游动）
 * 输出：写进 g->walk_cmd（目标行走权重）、g->walk_start（本次斜坡起点）= 当前 walk、g->walk_u（斜坡进度）= 0；
 *       目标相同时三个字段都不写
 */
void gait_set_walk(gait_t *g, float walk_cmd);

/* gait_update —— 每控制周期调用一次：先推进两路斜坡，再逐腿算两套映射并按 walk 权重混合
 * 输入：g（映射层状态），net（节律网络，提供各腿整形后的 s、c）
 * 输出：斜坡未完成时写进 g->u（展开进度）、g->d（实际展开量）、g->walk_u（行走进度）、g->walk（实际行走权重）；
 *       逐腿写进：
 *       游动映射 psi_swim = -A_att*d*c、z_swim = h0*d*s、th2_swim = asin((z_swim - rc*sin(psi_swim))/l2)、
 *               th3_swim = psi_swim - th2_swim、th1_swim = dir*(th1_0 + beta)；
 *       行走映射 lift = max(0, -s)、目标 z = z0 - H_lift*lift、th3_walk = θ3s + K_knee*lift（摆动相膝多收，θ3 变大=小腿向上）
 *               R = sqrt(P²+Q²)、φ = atan2(Q, P)、P = l2 + l3 cosθ3、Q = l3 sinθ3、th2_walk = asin(z/R) + φ、
 *               psi_walk = th2_walk - th3_walk、th1_walk = dir*(th1_0 + beta + A_yaw*c)
 *       最后 th = (1-walk)*th_游动 + walk*th_行走（th1 两项都是度，先混合再乘 DEG2RAD；th2/th3 是 rad），
 *       psi = (1-walk)*psi_swim + walk*psi_walk（行走段几何角 ψ = th2 − th3）
 */
void gait_update(gait_t *g, const cpgnet_t *net);

#endif
