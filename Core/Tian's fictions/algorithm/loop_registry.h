#ifndef LOOP_REGISTRY_H
#define LOOP_REGISTRY_H

#include "control_loop.h"

/*
 * 环注册表：把多个控制环声明成一张可遍历的表。
 *
 * 作用：
 *   - 集中列出"小车本次用哪些环、每个环配谁"。
 *   - Mixer 和调度器只需遍历这张表，无需感知具体有哪些环。
 *   - 新增环 = 在表里加一行；启停 = 改使能位；换搭配 = 改这个文件。
 *
 * 这也是"每次只用一部分、可任意组合"落地的位置：
 *   不在主程序写死环节，而在注册表里声明连接关系。
 */

/* 具体环实例会在此头文件中以 extern 声明，方便各模块引用 */
extern control_loop_t g_loop_speed;       /* 速度环（速度类） */
extern control_loop_t g_loop_angle;       /* 角度环（转向类） */
extern control_loop_t g_loop_gyro_rate;   /* 角速度环（转向类） */
extern control_loop_t g_loop_track;       /* 循迹位置环（转向类） */

/* 注册表数组：注册表内所有环的指针列表，供统一遍历 */
extern control_loop_t *g_loop_table[];

/* 注册表长度：可用本头文件中的总环数常量 */
#define LOOP_TABLE_SIZE 4

/* 使用默认参数装配整个注册表(初始化各环字段+PID)，启动时调用一次 */
void loop_reg_build_default(void);

/* 使能控制：便捷接口，按名字启停某一个环 */
void loop_reg_enable(control_loop_t *lp, int enable);

/* 复位注册表内全部环的内部状态 */
void loop_reg_reset_all(void);

#endif /* LOOP_REGISTRY_H */