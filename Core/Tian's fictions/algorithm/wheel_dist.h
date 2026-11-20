#ifndef WHEEL_DIST_H
#define WHEEL_DIST_H

#include <stdint.h>

/*
 * 轮分布层 WheelDist。
 *
 * 位置：Mixer(算左右两条指令) 与 电机驱动 之间的一道薄映射。
 *   Mixer 只产出"左指令 / 右指令"两条；本层决定它们发给几个电机。
 *
 * 支持两种形态：
 *   - 2 轮：左指令 -> 电机L，右指令 -> 电机R
 *   - 4 轮差速(形态A)：左指令 -> 左前+左后；右指令 -> 右前+右后
 *
 * 本层不直接写寄存器，而是把每条指令"累加写入"一个统一的电机幅值数组，
 * 由最底层的电机驱动读取后统一刷新 PWM。这样换芯片只改驱动。

 * 驱动层需要提供给本层唯一的原语：写某个电机通道的目标幅值。
 * 用注册机制绑定，避免本层依赖具体芯片。
 */

/* 电机通道编号：按 0 起始递增 */
typedef enum
{
    WHEEL_MOTOR_LEFT  = 0,   /* 左侧电机(2轮) / 左侧前(4轮) */
    WHEEL_MOTOR_RIGHT = 1,   /* 右侧电机(2轮) / 右侧前(4轮) */
    WHEEL_MOTOR_LEFT_REAR  = 2,  /* 左后(仅4轮) */
    WHEEL_MOTOR_RIGHT_REAR = 3,  /* 右后(仅4轮) */
    WHEEL_MOTOR_COUNT = 4
} wheel_motor_t;

/* 小车形态：2轮 或 4轮差速 */
typedef enum
{
    WHEEL_FORM_2WHEEL = 0,
    WHEEL_FORM_4WHEEL_DIFF
} wheel_form_t;

/* 底层驱动原语：写入某通道电机的目标幅值(0~999)。由驱动层注册实现。 */
typedef void (*wheel_drive_fn)(wheel_motor_t ch, uint32_t value);

/* 设定小车形态(2轮/4轮) */
void wheel_dist_set_form(wheel_form_t form);

/* 注册底层驱动原语(换 STM32 时换驱动调用此处绑定) */
void wheel_dist_bind_drive(wheel_drive_fn fn);

/* 本次执行：读 Mixer 左右指令 -> 按形态分发到各电机通道 -> 调用驱动原语 */
void wheel_dist_run(void);

#endif /* WHEEL_DIST_H */