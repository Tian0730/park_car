#ifndef PARKING_H
#define PARKING_H

#include <stdint.h>
#include "wheel_dist.h"

/*
 * 组合式停车动作 API (User/parking.c)。
 *
 * 全部为"阻塞式"原语：调用后按顺序执行，期间自行刷新 IMU 姿态，
 * 通过驱动层回调独占 PWM/方向引脚(控制调度会被暂停)，动作完成才返回。
 * 组合动作由原语直接"拼装"实现，见 parking_reverse_enter 等。
 *
 * 注意：
 *  - 执行期间请确保电机总闸(mode 模块)已打开；
 *  - 原地旋转的转动方向若与实际相反，把 parking.c 中 PARK_TURN_SIGN_CW 取负。
 */

/* 驱动层回调：清空写某通道电机幅值 0~999（受电机总闸门控） */
typedef void (*parking_motor_fn)(wheel_motor_t ch, uint32_t value);
/* 驱动层回调：暂停/恢复 20ms 控制调度(引用计数，嵌套安全) */
typedef void (*parking_pause_fn)(uint8_t on);

void parking_init(parking_pause_fn pause, parking_motor_fn motor);

/* 设置直行方向引脚(1=前进 0=后退)，不阻塞、不暂停调度，供飞行状态机使用 */
void parking_set_drive_dir(uint8_t fwd);

/* ---- 基本动作(阻塞) ---- */
void parking_spin_ccw(float deg);     /* 原地逆时针旋转 deg 度 */
void parking_spin_cw(float deg);      /* 原地顺时针旋转 deg 度 */
void parking_drive_fwd(uint32_t ms);  /* 前进 ms 毫秒 */
void parking_drive_back(uint32_t ms);  /* 后退 ms 毫秒 */

/* ---- 组合动作(依次调用上面原语) ---- */
void parking_reverse_enter(void);     /* 倒车入库: 转30°→倒0.65s→转60°→倒0.8s */
void parking_reverse_exit(void);      /* 倒车区出库: 入库镜像, 进0.8s→转60°→进0.65s→转30° */
void parking_mode4_exit(void);        /* 模式4出库: 倒2s→逆时针转60°→进0.6s→逆时针再转30° */
void parking_side_enter(void);        /* 侧方停车: 逆时针37°, 后退1.8s, 顺时针37° */
void parking_side_exit(void);         /* 侧方区出库: 逆时针37°, 前进1.8s, 顺时针37° */
void parking_mode3_side_enter(void);  /* 模式3专属侧方停车: 倒车时间加长 */
void parking_mode3_side_exit(void);   /* 模式3专属侧方出库: 前进时间与入库镜像配套 */

#endif /* PARKING_H */