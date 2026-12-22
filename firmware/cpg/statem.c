/* statem.c - 五状态机实现 */
#include "statem.h"

void statem_init(statem_t *s, statem_id_t boot)
{
    s->cfg.t_settle_s  = 1.0f;
    s->cfg.t_swimtry_s = 8.0f;
    s->cfg.fsr_on      = 0.05f;

    s->state   = boot;
    s->t_state = 0.0f;
    s->t_float = 0.0f;
    s->abort   = 0u;
    /* 上电状态本身就要求展开时，输出直接给 1，免得开机再走一遍 0.4 s 斜坡 */
    s->spread   = (boot == ST_SWIM || boot == ST_HALF) ? 1.0f : 0.0f;
    s->beta_deg = 0.0f;
    /* 陆地状态（LAND / SHALLOW）上电就要走陆行映射，其余走游动映射 */
    s->walk     = (boot == ST_LAND || boot == ST_SHALLOW) ? 1u : 0u;
}

void statem_goto(statem_t *s, statem_id_t id)
{
    /* 编号越界（含 ST_COUNT）直接忽略，不改变任何状态 */
    if (id >= ST_COUNT) return;
    s->state   = id;
    s->t_state = 0.0f;
    s->t_float = 0.0f;
}

void statem_update(statem_t *s, float dt, uint32_t support_mask, uint8_t attitude_ok)
{
    const uint8_t all_lost = (support_mask == 0u) ? 1u : 0u;   /* all_lost（六腿全部失去支撑）1 = 全丢 */

    s->t_state += dt;

    /* 浮起判据用 FSR（Force Sensing Resistor，力敏电阻）全零而不是水深：水深是代理量，换电池或加负载就失准；
       三角步态任何时刻至少 3 条腿撑着，全零在陆上不可能出现 */
    /* 六腿全丢且姿态正常，才累计浮起时间 */
    if (all_lost && attitude_ok) {
        s->t_float += dt;
        /* 累计到阈值就封顶，不再增长 */
        if (s->t_float > s->cfg.t_settle_s) s->t_float = s->cfg.t_settle_s;
    /* 只要有一条腿重新承重或姿态异常，累计清零重来 */
    } else {
        s->t_float = 0.0f;
    }

    /* 按当前状态决定输出，每个分支只写 spread（扇面展开量）与 beta_deg（共模偏航偏置），不碰关节角 */
    switch (s->state) {
    case ST_LAND:
        s->spread   = 0.0f;
        s->beta_deg = 0.0f;
        s->walk     = 1u;
        break;

    /* 水还没过机身：继续六足走，扇面收着，展开会刮底也没用 */
    case ST_SHALLOW:
        s->spread   = 0.0f;
        s->beta_deg = 0.0f;
        s->walk     = 1u;
        break;

    /* 尾鳍展开摆动、前 4 足仍支撑：先验证有推力再撒手 */
    case ST_HALF:
        s->spread = 1.0f;
        s->walk   = 0u;
        /* 已确认浮起，进入全鳍游动 */
        if (s->t_float >= s->cfg.t_settle_s) {
            statem_goto(s, ST_SWIM);
            s->spread = 1.0f;
        /* 试探超时，中止并退回陆行 */
        } else if (s->t_state > s->cfg.t_swimtry_s) {
            s->abort = 1u;
            statem_goto(s, ST_LAND);
            s->spread = 0.0f;
        }
        break;

    case ST_SWIM:
        s->spread = 1.0f;
        s->walk   = 0u;
        /* 上岸反序：任一腿重新测到支撑力就回半过渡 */
        if (support_mask != 0u && s->t_float == 0.0f) {
            statem_goto(s, ST_HALF);
            s->spread = 1.0f;
        }
        break;

    /* 抓取：扇面收拢，腾出前足 */
    case ST_GRASP:
        s->spread   = 0.0f;
        s->beta_deg = 0.0f;
        s->walk     = 0u;
        break;

    /* 状态值异常（串口写错或内存出错）时回到最安全的陆行 */
    default:
        statem_goto(s, ST_LAND);
        s->spread = 0.0f;
        s->walk   = 1u;
        break;
    }
}

const char *statem_name(statem_id_t id)
{
    /* 逐个比对，命中即返回 */
    switch (id) {
    case ST_LAND:    return "LAND";
    case ST_SHALLOW: return "SHALLOW";
    case ST_HALF:    return "HALF";
    case ST_SWIM:    return "SWIM";
    case ST_GRASP:   return "GRASP";
    default:         return "?";
    }
}
