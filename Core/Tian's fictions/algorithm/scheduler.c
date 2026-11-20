#include "scheduler.h"
#include "loop_registry.h"
#include "mixer.h"
#include "wheel_dist.h"

/*
 * 统一调度器实现。
 *
 * 用一个基时 tick，按"分频 + 优先级"触发各环，最后统一输出。
 * divider=0 视为永远不执行(防御)；divider=1 表示每拍都执行。
 */

static uint32_t g_tick = 0;

void Scheduler_Init(void)
{
    g_tick = 0;
}

uint32_t Scheduler_GetTick(void)
{
    return g_tick;
}

/*
 * 在该拍判断某个环是否被调度执行：
 *   先看环路分频计算，再用优先级近似近似表达执行次序。
 * 说明：为使环形排列稳定且可控，这里先按 divisor 触发，
 *       具体 priority 的编排后续可再细化。
 */
static int loop_is_scheduled(const control_loop_t *lp)
{
    if (!lp->enabled)
        return 0;                /* 未使能不调度 */
    if (lp->divider == 0)
        return 0;                /* 防御：divider=0 视为不执行 */
    return (g_tick % lp->divider) == 0;
}

void Scheduler_Tick(void)
{
    int i;
    g_tick++;

    /* 1. 遍历注册表，对"本轮到达分频节拍"的环执行计算(把 diff 算出来) */
    for (i = 0; i < LOOP_TABLE_SIZE; i++)
    {
        control_loop_t *lp = g_loop_table[i];
        if (lp == 0)
            continue;
        if (loop_is_scheduled(lp))
            loop_exec(lp);
    }

    /* 2. 本拍所有该算的环都算完后，统一做混控并输出到轮分布 */
    Mixer_Apply();
    wheel_dist_run();
}