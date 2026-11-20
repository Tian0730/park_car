#ifndef SCHEDULER_H
#define SCHEDULER_H

#include <stdint.h>

/*
 * 统一调度器 Scheduler。
 *
 * 方案：一个"统一基时"拍驱动，各环按其 divider 分频执行。
 *   - 外部定时器/中断每过一个基时拍调用一次 Scheduler_Tick()。
 *   - 每个环在本拍是否执行 = (本拍计数 % 环.divider) == 0 且环已使能。
 *   - 先按优先级把该拍的环算完(exec)，再统一做 Mixer_Apply + wheel_dist_run 输出。
 *
 * 这样不管你频率具体定多少，只需：
 *   - 把"基时"交给驱动层(芯片相关)，调度器本身芯片无关；
 *   - 各环的执行频率用 divider 表达，改配置即可，无需改代码。
 */

/* 初始化调度器(清基时计数) */
void Scheduler_Init(void);

/* 基时拍的次数计数(只读，调试用) */
uint32_t Scheduler_GetTick(void);

/*
 * 每个基时拍调用一次。
 * 内部流程：
 *   1. tick++
 *   2. 遍历注册表，对"到达分频节拍"的环调 exec()
 *   3. 全部算完后 Mixer_Apply() + wheel_dist_run()
 * (优先级目前以注册表顺序近似表达，后续可按 priority 排序优化)
 */
void Scheduler_Tick(void);

#endif /* SCHEDULER_H */