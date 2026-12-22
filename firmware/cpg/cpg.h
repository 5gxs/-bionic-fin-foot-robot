/* cpg.h - Hopf 振荡器：只产生节律相位，不产生关节角 */
#ifndef CPG_H
#define CPG_H

/* cpg_t —— 振荡器状态 */
typedef struct {
    float x;        /* x（状态分量一），相位 phi = atan2(y,x) */
    float y;        /* y（状态分量二），幅值 r = sqrt(x^2+y^2) */
    float cw;       /* cw（cos(w*dt) 旋转系数），初始化算一次，控制周期内只读 */
    float sw;       /* sw（sin(w*dt) 旋转系数），初始化算一次，控制周期内只读 */
    float mu;       /* mu（目标幅值平方）= 1.0，即目标幅值 r = 1 */
    float kr;       /* kr（每拍径向修正增益）= alpha*dt（delta time，时间步长），须小于 2 否则发散 */
} cpg_t;

/* cpg_init —— 算好旋转系数，并复位到极限环上的 (1,0)。
 * 输入：c（振荡器状态），omega_rad_s（角频率 rad/s），alpha（幅值收敛增益），dt（控制周期 s）
 * 输出：写进 c->cw = cos(w*dt)（旋转系数）、c->sw = sin(w*dt)（旋转系数），c->mu = 1.0（目标幅值平方），
 *       c->kr = alpha*dt（每拍径向修正增益），c->x = 1（状态分量一）、c->y = 0（状态分量二），相位为 0
 */
void cpg_init(cpg_t *c, float omega_rad_s, float alpha, float dt);

/* cpg_reset —— 直接指定状态初值。
 * 输入：c（振荡器状态），x0,y0（新的 x,y 分量；取 (1,0) 则相位为 0）
 * 输出：写进 c->x = x0（状态分量一）、c->y = y0（状态分量二）；写 (1,0) 则相位为 0
 */
void cpg_reset(cpg_t *c, float x0, float y0);

/* cpg_step —— 推进一个控制周期：先精确旋转，再径向向 mu（目标幅值平方）收敛。
 * 输入：c（振荡器状态）
 * 输出：先写进旋转后的 c->x = cw*x - sw*y（状态分量一）、c->y = sw*x + cw*y（状态分量二），
 *       再各乘 k = 1 + kr*(mu - (x^2+y^2))（径向修正增益）写回 c->x、c->y
 */
void cpg_step(cpg_t *c);

/* cpg_sc —— 取当前相位的 sin 与 cos，已归一化到单位圆。
 * 输入：c（振荡器状态），s（输出 sin(phi) 的指针），cc（输出 cos(phi) 的指针）
 * 输出：写进 *s = y/r（sin(phi) 的指针）、*cc = x/r（cos(phi) 的指针），r 为当前幅值，使 s^2 + cc^2 = 1；c 只读不改
 */
void cpg_sc(const cpg_t *c, float *s, float *cc);

/* cpg_r —— 返回当前幅值。
 * 输入：c（振荡器状态）
 * 输出：r（幅值）= sqrt(x^2+y^2)，正常恒为 1
 */
float cpg_r(const cpg_t *c);

#endif
