# cpg_twin.py —— 与固件完全同一套离散递推的 PC 孪生（2026-12-19 行走采用版）
# 用 numpy.float32 逐位模拟 C 的 float，才能和 MCU 的 CSV 做有意义的比对。
import numpy as np

f = np.float32

OMEGA = f(3.14159265)          # ω = π → T = 2 s（行走设计周期）
F_CTRL = f(200.0); T_END = f(10.0)
DT = f(1.0) / F_CTRL
PI_F = f(3.14159265); TWO_PI = f(6.28318531)
DEG2RAD = f(0.017453293); RAD2DEG = f(57.29577951)

BETA_SHAPE = f(0.5)            # ROBOT_GAIT_BETA（支撑相占空比，0.5 = 不整形）
LEG_PHASE = [f(0.0)]           # ROBOT_LEG_PHASE（切片 1 腿：{0}；整机三角：{0, π, 0, π, 0, π}）

# ---- gait 参数，与 gait.c 的 gait_init 一一对应 ----
L2 = f(90.0); L3 = f(163.0); RC = f(79.0); H0 = f(50.0)
A_ATT = f(20.0) * DEG2RAD
TH1_0 = f(0.0); BETA = f(0.0)
A_YAW = f(20.0)                # 行走髋 yaw 摆幅，度
H_LIFT = f(40.0)               # 行走抬腿高度，mm
K_KNEE = f(8.0)                # 行走摆动相膝多收角，度（θ3=θ3s+K*lift）
TH2_S = f(-14.94) * DEG2RAD    # 行走站姿髋俯仰角（CH1 1400µs）
PSI0 = f(68.04) * DEG2RAD      # 行走站姿小腿绝对角（th3=TH2_S−PSI0=−82.98=CH2 600µs）

X0 = f(f(L2 * f(np.cos(TH2_S))) + f(L3 * f(np.cos(PSI0))))
Z0 = f(f(L2 * f(np.sin(TH2_S))) + f(L3 * f(np.sin(PSI0))))
LEFF = f(np.sqrt(f(f(X0 * X0) + f(Z0 * Z0))))
ALPHA0 = f(np.arctan2(Z0, X0))
DU_RATE = DT / f(0.4)          # 展开量 0.4 s 斜坡
WALK_RATE = DT / f(0.4)        # 行走权重 0.4 s 斜坡

HDR = "n,t,x,y,s,c,r,d,th1,th2,th3,psi"


def smootherstep(u):
    return f(f(u * u * u) * f(f(u * f(f(6.0) * u - f(15.0))) + f(10.0)))


def clampf(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


def run(walk_cmd, path):
    theta = f(0.0)
    step = f(OMEGA * DT)

    d, d_cmd, d_start, u_ramp = f(0.0), f(1.0), f(0.0), f(0.0)
    walk, walk_cmd_reg, walk_start, walk_u = f(0.0), f(walk_cmd), f(0.0), f(0.0)

    n_end = int(T_END * F_CTRL)
    rows = []
    th2_last = th3_last = s_last = cc_last = f(0.0)
    for i in range(1, n_end + 1):
        # --- cpgnet_step：纯相位累加 ---
        theta = f(theta + step)
        if theta >= TWO_PI:
            theta = f(theta - TWO_PI)
        x = f(np.cos(theta)); y = f(np.sin(theta))

        # --- 两路斜坡（展开量 / 行走权重）---
        if u_ramp < f(1.0):
            u_ramp = f(u_ramp + DU_RATE)
            if u_ramp > f(1.0):
                u_ramp = f(1.0)
            d = f(d_start + f(f(d_cmd - d_start) * smootherstep(u_ramp)))
        if walk_u < f(1.0):
            walk_u = f(walk_u + WALK_RATE)
            if walk_u > f(1.0):
                walk_u = f(1.0)
            walk = f(walk_start + f(f(walk_cmd_reg - walk_start) * smootherstep(walk_u)))

        # --- 第 0 号腿：相位偏置 → 输出相位整形 → s, c ---
        th = f(theta + LEG_PHASE[0])
        if th >= TWO_PI:
            th = f(th - TWO_PI)
        u = f(th / TWO_PI)
        if u < BETA_SHAPE:
            tp = f(PI_F * u / BETA_SHAPE)
        else:
            tp = f(PI_F + f(PI_F * f(u - BETA_SHAPE)) / f(f(1.0) - BETA_SHAPE))
        s = f(np.sin(tp)); cc = f(np.cos(tp))

        # --- 游动映射 ---
        psi_swim = f(f(-A_ATT) * f(d * cc))
        z = f(f(H0 * d) * s)
        th2_swim = f(np.arcsin(clampf(f(f(z - f(RC * f(np.sin(psi_swim)))) / L2), f(-1.0), f(1.0))))
        th3_swim = f(psi_swim - th2_swim)
        th1_swim = f(TH1_0 + BETA)

        # --- 行走映射 ---
        lift = f(-s) if s < f(0.0) else f(0.0)
        zt = f(Z0 - f(H_LIFT * lift))                             # 目标足端高度 z, mm
        th3_walk = f(f(TH2_S - PSI0) + f(f(K_KNEE * DEG2RAD) * lift))   # 摆动相膝多收：θ3 变大=小腿向上
        Pk = f(L2 + f(L3 * f(np.cos(th3_walk))))
        Qk = f(L3 * f(np.sin(th3_walk)))
        Rk = f(np.sqrt(f(f(Pk * Pk) + f(Qk * Qk))))
        phik = f(np.arctan2(Qk, Pk))
        th2_walk = f(np.arcsin(clampf(f(zt / Rk), f(-1.0), f(1.0))) + phik)
        psi_walk = f(th2_walk - th3_walk)
        th1_walk = f(f(TH1_0 + BETA) + f(A_YAW * cc))

        # --- 按 walk 权重混合 ---
        ws = f(f(1.0) - walk); ww = walk
        th1 = f(f(f(ws * th1_swim) + f(ww * th1_walk)) * DEG2RAD)
        th2 = f(f(ws * th2_swim) + f(ww * th2_walk))
        th3 = f(f(ws * th3_swim) + f(ww * th3_walk))
        psi = f(f(ws * psi_swim) + f(ww * psi_walk))

        th2_last, th3_last, s_last, cc_last = th2, th3, s, cc
        rows.append(
            f"{i},{(i * DT):.4f},{x:.6f},{y:.6f},{s:.6f},{cc:.6f},"
            f"{f(np.sqrt(f(f(x*x)+f(y*y)))):.6f},{d:.3f},"
            f"{f(th1*RAD2DEG):.4f},{f(th2*RAD2DEG):.4f},"
            f"{f(th3*RAD2DEG):.4f},{f(psi*RAD2DEG):.4f}"
        )

    with open(path, "w", newline="\n") as fh:
        fh.write(HDR + "\n")
        fh.write("\n".join(rows) + "\n")

    return float(th2_last * RAD2DEG), float(th3_last * RAD2DEG), float(walk)


if __name__ == "__main__":
    t2a, t3a, wa = run(0.0, "cpg_a.csv")
    t2b, t3b, wb = run(1.0, "cpg_walk.csv")
    print(f"cpg_a.csv     swim  th2={t2a:+.4f} th3={t3a:+.4f} deg  walk={wa:.3f}")
    print(f"cpg_walk.csv  walk  th2={t2b:+.4f} th3={t3b:+.4f} deg  walk={wb:.3f}")
