/* cpg.c - Hopf 振荡器实现 */
#include <math.h>
#include "cpg.h"

void cpg_init(cpg_t *c, float omega_rad_s, float alpha, float dt)
{
    /* cw（cosine，余弦）= cos(w*dt)，sw（sine，正弦）= sin(w*dt) */
    c->cw = cosf(omega_rad_s * dt);
    c->sw = sinf(omega_rad_s * dt);
    c->mu = 1.0f;
    c->kr = alpha * dt;

    cpg_reset(c, 1.0f, 0.0f);
}

void cpg_reset(cpg_t *c, float x0, float y0)
{
    c->x = x0;
    c->y = y0;
}

void cpg_step(cpg_t *c)
{
    /* x' = cw*x - sw*y，y' = sw*x + cw*y（旋转，幅值不变） */
    const float x = c->cw * c->x - c->sw * c->y;
    const float y = c->sw * c->x + c->cw * c->y;

    /* k = 1 + kr*(mu - (x'^2+y'^2))，x = x'*k，y = y'*k */
    const float k = 1.0f + c->kr * (c->mu - (x * x + y * y));

    c->x = x * k;
    c->y = y * k;
}

void cpg_sc(const cpg_t *c, float *s, float *cc)
{
    const float r = sqrtf(c->x * c->x + c->y * c->y);   /* r（当前幅值）*/

    /* s = y/r，cc = x/r，使 s^2 + cc^2 = 1 */
    *s  = c->y / r;
    *cc = c->x / r;
}

float cpg_r(const cpg_t *c)
{
    return sqrtf(c->x * c->x + c->y * c->y);   /* r = sqrt(x^2+y^2) */
}
