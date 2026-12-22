/* statem.h - 五状态机：陆行 / 浅水 / 半过渡 / 全鳍 / 抓取 */
#ifndef STATEM_H
#define STATEM_H

#include <stdint.h>

/* statem_id_t —— 状态编号，同时表示"当前形态"；只决定扇面展开量与偏航偏置，不产生关节角 */
typedef enum {
    ST_LAND    = 0,   /* ST_LAND（陆地六足行走，扇面收拢）*/
    ST_SHALLOW = 1,   /* ST_SHALLOW（已入水但脚仍踩底：继续六足走，扇面不展开）*/
    ST_HALF    = 2,   /* ST_HALF（后两腿尾鳍展开摆动，前 4 足仍支撑）*/
    ST_SWIM    = 3,   /* ST_SWIM（前 4 足收拢，胸鳍展开，全鳍游动）*/
    ST_GRASP   = 4,   /* ST_GRASP（前 2 足抓取）*/
    ST_COUNT          /* ST_COUNT（状态个数，同时是"非法编号"的边界）*/
} statem_id_t;

/* statem_cfg_t —— 判定用的时长与阈值，初始化时写一次，运行期不改 */
typedef struct {
    float t_settle_s;    /* t_settle_s（浮起确认时长）= 1.0 s，六腿全部失去支撑需持续这么久才认"浮起" */
    float t_swimtry_s;   /* t_swimtry_s（半过渡最长时长）= 8.0 s，尾鳍摆这么久还没浮就回退 */
    float fsr_on;        /* fsr_on（支撑判定阈值）= 0.05，FSR 即 Force Sensing Resistor 力敏电阻，归一化后高于此值算"有支撑"；本文件暂未用到 */
} statem_cfg_t;

/* statem_t —— 状态机状态：当前状态、两个计时器、两个输出量 */
typedef struct {
    statem_cfg_t cfg;      /* cfg（判定阈值） */
    statem_id_t  state;    /* state（当前状态），取 statem_id_t 的某个值 */
    float t_state;         /* t_state（在本状态已停留时间），单位 s */
    float t_float;         /* t_float（连续"全腿失去支撑"累计时间），单位 s，达 t_settle_s（浮起确认时长）判浮起 */
    float spread;          /* spread（扇面展开量），0..1，交给 gait_set_spread */
    float beta_deg;        /* beta_deg（共模偏航偏置），单位度，交给 gait 的 beta */
    uint8_t walk;          /* walk（行走标志），1 = 走行走映射（ST_LAND / ST_SHALLOW），0 = 游动映射，交给 gait_set_walk */
    uint8_t abort;         /* abort（一次性事件标志），1 = 半过渡中止回退发生过，由调用方清零 */
} statem_t;

/* statem_init —— 载入默认时长阈值，进入 boot 状态，计时器清零
 * 输入：s（状态机状态），boot（上电进入的状态）
 * 输出：写进 t_settle_s = 1.0（浮起确认时长）、t_swimtry_s = 8.0（半过渡最长时间），单位 s；
 *       fsr_on = 0.05（判有支撑的 FSR 阈值）；state（当前状态）= boot，t_state（本状态停留时间）= 0、
 *       t_float（连续全腿失去支撑时间）= 0、abort（一次性事件标志）= 0；
 *       spread（扇面展开量）按 boot 给（ST_SWIM 或 ST_HALF 为 1，其余为 0），beta_deg（共模偏航偏置）= 0，
 *       walk（行走标志）按 boot 给（ST_LAND 或 ST_SHALLOW 为 1，其余为 0）
 */
void statem_init (statem_t *s, statem_id_t boot);

/* statem_update —— 每控制周期调用一次，推进状态机并刷新 spread 与 beta_deg
 * 输入：s（状态机状态），dt（距上次调用的时间 s），
 *       support_mask（bit i 对应第 i 条腿，1 = 该腿仍有支撑力，切片只有 bit0），
 *       attitude_ok（IMU 即 Inertial Measurement Unit 惯性测量单元，姿态在安全范围内时传 1；切片无 IMU 时传 1）
 * 输出：写进 s->t_state（本状态停留时间）+= dt；全腿失去支撑且姿态正常时 s->t_float（连续全腿失去支撑时间）
 *       += dt（封顶 t_settle_s），否则清零；按状态写进 s->spread（扇面展开量）0 或 1 与
 *       s->beta_deg（共模偏航偏置，度）；发生迁移时改 s->state（当前状态）并把计时器清零，
 *       s->walk（行走标志，ST_LAND / ST_SHALLOW 为 1，ST_HALF / ST_SWIM / ST_GRASP 为 0），
 *       半过渡超时中止时置 s->abort（一次性事件标志）= 1
 */
void statem_update(statem_t *s, float dt, uint32_t support_mask, uint8_t attitude_ok);

/* statem_goto —— 无条件切到指定状态，并把两个计时器清零
 * 输入：s（状态机状态），id（目标状态，>= ST_COUNT 时直接忽略）
 * 输出：id < ST_COUNT 时写进 s->state（当前状态）= id、s->t_state（本状态停留时间）= 0、
 *       s->t_float（连续全腿失去支撑时间）= 0；越界时一个字段都不写
 */
void statem_goto (statem_t *s, statem_id_t id);

/* statem_name —— 取状态的可打印名字
 * 输入：id（状态编号）
 * 输出：状态名（如 "SWIM"），越界返回 "?"
 */
const char *statem_name(statem_id_t id);

#endif
