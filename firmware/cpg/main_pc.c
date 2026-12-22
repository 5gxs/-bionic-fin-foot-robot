/* main_pc.c - 桌面端跑完整链条（相位累加节律网络 + 映射层），每拍写成 CSV（Comma-Separated Values，逗号分隔值），
 * 供 Python 画图、与真机串口数据逐值比对。不含 HAL（Hardware Abstraction Layer，硬件抽象层）、不含舵机输出 */
#include <stdio.h>
#include "cpgnet.h"
#include "gait.h"

#define F_CTRL  200.0f            /* F_CTRL（控制频率）Hz，与真机 TIM2 的 5 ms 一致 */
#define DT      (1.0f / F_CTRL)   /* DT（控制周期）5 ms */
#define T_END   10.0f             /* T_END（仿真时长）s，共 2000 拍 */
#define RAD2DEG 57.29577951f      /* RAD2DEG（弧度转角度）= 180/pi */

/* run —— 跑一整段并把第 0 号腿的每拍结果写成 CSV，列序 n,t,x,y,s,c,r,d,th1,th2,th3,psi
 * 输入：path（输出文件名），walk_cmd（1 = 行走映射、0 = 游动映射）
 * 输出：写进 path（输出文件名）指向的文件；并在终端打印末拍的 r（恒 1）、d（扇面展开量）、walk（行走权重）与三个关节角
 */
static void run(const char *path, float walk_cmd)
{
    FILE *fp = fopen(path, "w");   /* fp（输出文件句柄）*/
    /* 打不开文件就报错返回 */
    if (!fp) { perror(path); return; }

    cpgnet_t net;   /* net（节律网络）*/
    gait_t   m;     /* m（映射层状态）*/
    cpgnet_init(&net, 3.14159265f, DT);   /* ω = π → T = 2 s */
    gait_init(&m, DT);
    gait_set_spread(&m, 1.0f);
    gait_set_walk(&m, walk_cmd);

    fprintf(fp, "n,t,x,y,s,c,r,d,th1,th2,th3,psi\n");
    const unsigned n = (unsigned)(T_END * F_CTRL);   /* n（总拍数）= 2000 */
    /* 逐拍推进，写进 CSV 时 n 列用 i+1 */
    for (unsigned i = 0; i < n; ++i) {
        cpgnet_step(&net);
        gait_update(&m, &net);
        float s, cc;
        cpgnet_leg_sc(&net, 0u, &s, &cc);
        fprintf(fp, "%u,%.4f,%.6f,%.6f,%.6f,%.6f,%.6f,%.3f,%.4f,%.4f,%.4f,%.4f\n",
                i + 1, (i + 1) * DT, net.x, net.y, s, cc, cpgnet_r(&net), m.d,
                m.th1[0] * RAD2DEG, m.th2[0] * RAD2DEG, m.th3[0] * RAD2DEG, m.psi[0] * RAD2DEG);
    }
    fclose(fp);

    /* 末拍摘要，用来一眼确认输出 */
    printf("%s: walk=%.0f  r_end=%.9f  d_end=%.3f  walk_end=%.3f\n", path, (double)walk_cmd, cpgnet_r(&net), m.d, m.walk);
    printf("   last: th1=%+.2f th2=%+.2f th3=%+.2f psi=%+.2f (deg)\n",
           m.th1[0]*RAD2DEG, m.th2[0]*RAD2DEG, m.th3[0]*RAD2DEG, m.psi[0]*RAD2DEG);
}

/* main —— 跑两段：游动映射与行走映射各一段（各 10 s = 5 个周期）
 * 输入：无
 * 输出：进程返回值，0 表示正常
 */
int main(void)
{
    run("cpg_a.csv", 0.0f);
    run("cpg_walk.csv", 1.0f);
    return 0;
}
