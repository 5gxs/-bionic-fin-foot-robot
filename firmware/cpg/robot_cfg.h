/* robot_cfg.h - 整机/切片配置：档位只在这里选，层代码按宏取腿数与关节数 */
#ifndef ROBOT_CFG_H
#define ROBOT_CFG_H

#define ROBOT_PROFILE_SLICE 1                    /* ROBOT_PROFILE_SLICE（切片档）1 条腿 3 关节，只做切片样机 */
#define ROBOT_PROFILE_FULL  2                    /* ROBOT_PROFILE_FULL（整机档）6 条腿 18 关节 + 4 鳍 + 2 抓手 */

#ifndef ROBOT_PROFILE
#define ROBOT_PROFILE ROBOT_PROFILE_SLICE        /* ROBOT_PROFILE（当前档位）默认切片 */
#endif

#define ROBOT_JOINTS_PER_LEG 3                   /* ROBOT_JOINTS_PER_LEG（每腿关节数）髋 yaw、膝、踝 */

#if ROBOT_PROFILE == ROBOT_PROFILE_SLICE
#define ROBOT_N_LEGS        1                    /* ROBOT_N_LEGS（腿数）*/
#define ROBOT_N_SERVOS      3                    /* ROBOT_N_SERVOS（舵机通道数）*/
#define ROBOT_N_FSR         0                    /* ROBOT_N_FSR（足底压力点数）切片没有 */
#define ROBOT_HAS_IMU       0                    /* ROBOT_HAS_IMU（是否有姿态传感器）*/
#define ROBOT_PCA9685_COUNT 1                    /* ROBOT_PCA9685_COUNT（PCA9685 片数）*/
#define ROBOT_BOOT_STATE    3                    /* ROBOT_BOOT_STATE（上电状态）= 3 即 ST_SWIM，与切片样机逐值基准对齐 */
#elif ROBOT_PROFILE == ROBOT_PROFILE_FULL
#define ROBOT_N_LEGS        6
#define ROBOT_N_SERVOS      24
#define ROBOT_N_FSR         24
#define ROBOT_HAS_IMU       1
#define ROBOT_PCA9685_COUNT 2
#define ROBOT_BOOT_STATE    0                    /* ROBOT_BOOT_STATE（上电状态）= 0 即 ST_LAND，整机从陆地起 */
#else
#error "未知的 ROBOT_PROFILE"
#endif

#define ROBOT_N_JOINTS (ROBOT_N_LEGS * ROBOT_JOINTS_PER_LEG)   /* ROBOT_N_JOINTS（总关节数）切片 3、整机 18 */
/* 注：ROBOT_N_SERVOS 整机为 24（18 关节 + 4 鳍 + 2 抓手），当前 servo.c 只映射前 18 个关节通道，
 * 鳍与抓手留到整机阶段再接 */

/* 行走相位表 φ_i（rad）：腿序 1..6 绕身体一圈，三角步态偶数腿 0、奇数腿 π；切片只有 1 条腿，φ = 0 */
#if ROBOT_PROFILE == ROBOT_PROFILE_SLICE
#define ROBOT_LEG_PHASE { 0.0f }
#else
#define ROBOT_LEG_PHASE { 0.0f, 3.14159265f, 0.0f, 3.14159265f, 0.0f, 3.14159265f }
#endif

#define ROBOT_GAIT_BETA 0.5f   /* ROBOT_GAIT_BETA（支撑相占空比 β）0.5 = 三角步态，支撑:摆动 1:1 */

#endif
