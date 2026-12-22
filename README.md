# 仿生足鳍式机器人 · 切片样机固件

> 毕业设计《仿生足鳍式机器人设计与运动模式切换》—— 六足两栖机器人的控制固件（切片样机：1 条腿 / 3 关节）
> STM32F103C8T6 · FreeRTOS 10.3.1 · 200 Hz 控制环 · CPG 步态 + 两连杆逆解 · 19 列串口日志

本仓库是**切片样机**的完整固件：从 CPG 节律生成、步态映射、安全限位，到 PCA9685 舵机驱动、串口命令与日志，已在实物上板验证。整机档（6 腿 18 关节）的配置也在同一套代码里（`robot_cfg.h` 的 `ROBOT_PROFILE` 切 SLICE / FULL）。

## 功能概览

- **CPG 节律**：纯相位累加 `θ += ω·dt`（默认 ω = π rad/s，周期 2 s），无幅值状态；按占空比 β 做输出相位整形，分出支撑相 / 摆动相；每腿相位偏置 `ROBOT_LEG_PHASE`（三角 / 四足 / 波动相位可切）
- **行走映射**：髋偏航 ±A_yaw 全波摆动；抬腿用两连杆逆解求髋俯仰 / 膝角（抬腿高度 H_lift，摆动相膝多收 K_knee）；支撑相 w = 0 回到站姿
- **游动映射**：扇面摆角 `psi = −A_att·d·cosθ`，`th2 = asin((h0·d·sinθ − rc·sin psi) / l2)`，`th3 = psi − th2`
- **模式切换**：状态机 LAND / SHALLOW / HALF / SWIM / GRASP；游动 ↔ 行走 0.4 s smootherstep 平滑过渡
- **安全层**：关节限位（th1 ±85° / th2 ±60° / th3 ±90°）、变化率限制 600 °/s（3°/拍）、母线电压监测（6.4 V 欠压 / 8.6 V 过压，只记日志）
- **驱动层**：PCA9685 16 路 PWM（500–2500 µs，180° 舵机），逐通道错峰上电；I2C 总线卡死自动恢复（9 个 SCL + STOP 后重初始化）
- **FreeRTOS 四任务**：ctrl(5) / log(4) / comm(3) / hb(1) + 消息队列 + 任务通知 + UART DMA；带栈高水位、剩余堆、心跳间隔监控（`MEM` 行）
- **串口协议**：230400 8N1，19 列 CSV 日志（默认 50 Hz）+ `STAT` / `MEM` 周期行；命令可调 ω、幅值、行走参数，支持手动点动

## 目录结构

| 路径 | 内容 |
|---|---|
| `firmware/cpg/` | 全部应用代码（七层）+ `FreeRTOSConfig.h` + PC 端算法孪生 `cpg_twin.py` |
| `firmware/f103_slice/` | Keil MDK 工程（`MDK-ARM/slice.uvprojx`）、Core、STM32F1 HAL 驱动、FreeRTOS 10.3.1 |
| `docs/命令手册.md` | 命令总表、日志列判读、排障 |
| `docs/行走CPG设计/` | 行走 CPG 振荡 / 映射设计文档 + SVG 原理图 |
| `tools/verify_cols.py` | 日志列校验脚本 |

## 控制链路

```
TIM2 (5 ms) ──任务通知──▶ ctrl 任务: cpgnet_step → gait_update → safety_apply → statem_update → servo_write
                                                                                    │
串口命令 ──▶ comm 任务: cmd_poll → app_dispatch ────────────────────────────────────┤
                                                                                    ├─▶ g_log_q ─▶ log 任务 ─▶ USART1 DMA 日志
hb 任务: 500 ms 心跳 LED + 心跳间隔                                                  └─▶ PCA9685 ─▶ 舵机
```

七层（`firmware/cpg/`）：

| 层 | 文件 | 职责 |
|---|---|---|
| 感知 | `sense.c` | 母线电压 ADC（8 次平均）、支撑位图 |
| 状态机 | `statem.c` | LAND / SHALLOW / HALF / SWIM / GRASP 与过渡计时 |
| 节律 | `cpgnet.c` | 相位累加 → 相位表 → 输出相位整形 → s, c, w |
| 映射 | `gait.c` | 游动映射 + 行走两连杆逆解，权重混合 |
| 安全 | `safety.c` | 限位 / 限速 / 母线电压标志 |
| 执行 | `servo.c` · `pca9685.c` | 角度 → 脉宽（500–2500 µs）→ I2C 写 PCA9685 |
| 外设与系统 | `board.c` · `app.c` · `cmd.c` · `log.c` | 时钟 / GPIO / TIM / UART / DMA / I2C，任务与命令，19 列日志 |

### FreeRTOS 任务

| 任务 | 优先级 | 唤醒 | 工作 |
|---|---|---|---|
| ctrl | 5 | TIM2 每 5 ms 任务通知 | 节律 → 映射 → 安全 → 状态机 → 母线 → 舵机 → 日志入队；耗时记入 `STAT isr` |
| log | 4 | 日志队列 / DMA 完成通知 | 组装一行 → `HAL_UART_Transmit_DMA` |
| comm | 3 | `vTaskDelay(1)` | `cmd_poll` → 执行命令 / 回显 |
| hb | 1 | `vTaskDelay(500)` | 翻 PC13（1 Hz 慢闪）+ 记心跳最大间隔 |

- TIM2 中断只做两件事：DWT 量节拍间隔 + `vTaskNotifyGiveFromISR(g_ctrl_h)`
- 中断优先级：TIM2 = 6、USART1 = 6、DMA1_Channel4 = 6、SysTick / PendSV = 15（`configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY` = 5）
- 栈（word）：ctrl 384、log 256、comm 384、hb 128；`heap_4` 10 KB；日志队列 8 条

## 关键参数（默认）

| 参数 | 值 | 位置 |
|---|---|---|
| 控制频率 | 200 Hz（dt = 5 ms） | `app.c` |
| 节律 ω / T | π rad/s / 2 s | `app.c` `g_omega` |
| 占空比 β | 0.5（支撑 : 摆动 = 1 : 1） | `robot_cfg.h` `ROBOT_GAIT_BETA` |
| 相位表 | 切片 {0}；整机 {0, π, 0, π, 0, π} | `robot_cfg.h` `ROBOT_LEG_PHASE` |
| 髋偏航幅值 A_yaw | 20°（0..45） | `gait.c` / 命令 `w` |
| 抬腿高度 H_lift | 40 mm（0..60） | 命令 `h` |
| 摆动相膝多收 K_knee | 8°（0..20） | 命令 `k` |
| 站姿角 | 髋俯仰 −14.94°、膝 −82.98°（CH1 1422 µs / CH2 911 µs） | `gait.c` `gait_init` |
| 腿长 l2 / l3 | 90 mm / 163 mm | `gait.c` |
| 舵机中位 offset | CH0 −1.08° / CH1 +7.92° / CH2 +29.97° | `servo.c` |
| 关节限位 | th1 ±85°、th2 ±60°、th3 ±90° | `safety.c` |
| 母线电压监测 | 欠压 6.40 V / 过压 8.60 V | `safety.c` |

## 硬件引脚（切片样机）

| 功能 | 引脚 / 参数 |
|---|---|
| MCU | STM32F103C8T6，72 MHz，64 KB Flash / 20 KB RAM |
| PCA9685 | I2C1：PB6 = SCL、PB7 = SDA，地址 0x40；PWM 500–2500 µs |
| 串口 | USART1：PA9 = TX、PA10 = RX，230400 8N1；TX 走 DMA1 Channel4 |
| 母线采样 | PA0（ADC1_IN0），10 k / 3.3 k 分压（×4.03），8.4 V → 约 2.08 V |
| 状态 LED | PC13（1 Hz 慢闪 = 心跳任务正常；8 Hz 快闪 = 启动/运行错误） |
| 节拍定时器 | TIM2，5 ms 周期中断 |

## 构建

- 环境：Keil MDK 5.37（ARMCC V5.06，C99）、MicroLIB；STM32CubeF1 HAL 1.8.7（在 `Drivers/`）；FreeRTOS V10.3.1（在 `Middlewares/FreeRTOS/`）
- 打开 `firmware/f103_slice/MDK-ARM/slice.uvprojx` → Rebuild
- 配置点：`firmware/cpg/robot_cfg.h` 的 `ROBOT_PROFILE`（SLICE = 1 腿 3 关节，FULL = 6 腿 18 关节 + 4 鳍 + 2 抓手）
- 资源占用（SLICE 档，2026-12-20）：Code 32560 B / RO 936 B / RW 268 B / ZI 12300 B，0 Error 0 Warning
- 烧写后芯片停在调试态，需按板上 RESET 启动

## 上板实测（2026-12-20，切片样机，w20 h40 k8）

- BOOT 后 30 s 抓取 1467 行日志，无 `ERR` 行；`STAT` 29 条，周期 min 4997 / max 5002 / mean 4999 µs，`ovr=0`（无丢拍）
- 游动段（`st=2`）：`us1` 1488（静止），`us2` 1151..2024，`us3` 1260..2405
- 行走段（`st=0`）：`us1` 1265..1710（th1 ±20.0°），`us2` 1314..1422（th2 −24.64..−14.94°），`us3` 910..999（th3 −82.98..−74.98°）
- `MEM` 行：`stk_c=264 stk_l=70 stk_m=354 stk_i=118`（word，剩余栈最小值），`heap=3536 hmin=3536`（字节），`hb=500` ms
- `STAT isr`（控制步耗时）= 1333..1408 µs（含 MEM 采样 4 次栈水位扫描）
- 关节角与 PC 端孪生 `cpg_twin.py` 逐拍一致

## 串口命令（摘要，完整见 `docs/命令手册.md`）

| 命令 | 含义 |
|---|---|
| `1` `2` `3` `4` `5` | 切换状态 LAND / SHALLOW / HALF / SWIM / GRASP |
| `F` / `G` / `A` | 支撑位图：强制无支撑（切片游动用）/ 强制有支撑 / 自动 |
| `p<ω>` `a<A_att>` `b<β>` | 节律角频率（0.5..15）/ 扇面俯仰幅值（0..40）/ 偏航偏置（−45..45） |
| `w<A_yaw>` `h<H>` `k<K>` | 行走髋摆幅（0..45°）/ 抬腿高度（0..60 mm）/ 膝多收（0..20°） |
| `u<ch>,<us>` / `U` | 手动把某路钉在指定脉宽（500..2500 µs）/ 解除 |
| `o` / `O` | 关舵机输出 / 重新初始化 PCA9685 |
| `x` `n` `t` | 日志频率 200 / 50 / 10 Hz |
| `R` | 重开一轮（相位归零） |
| `?` | 打印命令表 |

日志 19 列：`n,t,x,y,s,c,r,d,th1,th2,th3,psi,t_us,st,sf,vb,us1,us2,us3`（表头由固件上电打印）。

## 文档

- [docs/命令手册.md](docs/命令手册.md) —— 命令与日志判读
- [docs/行走CPG设计/行走CPG-设计.md](docs/行走CPG设计/行走CPG-设计.md) —— 行走 CPG 设计（振荡 / 整形 / 映射 / 推导）

## 状态

毕业设计进行中（2027 届）。仓库内容：切片样机固件、设计文档与工具脚本；论文正文、机械 CAD 与测试原始数据不在本仓库。
