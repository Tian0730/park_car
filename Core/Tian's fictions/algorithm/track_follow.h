#ifndef TRACK_FOLLOW_H
#define TRACK_FOLLOW_H

#include <stdint.h>

/*
 * 循迹(灰度位置环)算法层 —— 芯片无关版
 * ------------------------------------------------------------
 * 从原 TI follow.c 移植。原实现仅有一处硬件依赖：
 *    读某路循迹传感器原始状态 -> 抽象为回调 trk_read_sensor
 * 其余逻辑（状态滤波、偏差计算、位置环PID、限幅/斜率限制、状态查询）
 * 一字未改，与原算法保持一致。
 *
 * 使用方式：
 *   trk_follow_init(&cfg);
 *   trk_follow_bind_sensor(read_sensor);     // 驱动层提供
 *   trk_update_sensors();                    // 周期读取并滤波
 *   trk_update_position_pid(dt);             // 主循环低频节拍
 *   int16_t c = trk_get_correction();        // 喂给循迹位置环/混控
 * ------------------------------------------------------------
 */

/* 传感器路数（原 8 路灰度） */
#define TRK_NUM_SENSORS  8

/* 循迹位置环配置（替代原 car_config.h 的 CAR_FOLLOW_* 宏） */
typedef struct
{
    /* 位置环 PID 系数 */
    float kp;
    float ki;
    float kd;

    /* 修正量输出限幅 */
    int32_t max_correction;

    /* 积分累积限幅 */
    float max_integral;

    /* 偏差一阶低通系数 (0~1) */
    float bias_lpf_alpha;

    /* 微分项低通系数 (0~1) */
    float dterm_lpf_alpha;

    /* 修正量斜率限制 (每单位时间允许的最大变化量) */
    float corr_slew_per_sec;
} trk_follow_config_t;

/* 硬件绑定回调：读第 index 路循迹传感器原始状态，返回 0(白)/1(黑)。
 * index 范围 0~7（对应 f1~f8，f1=最右，f8=最左） */
typedef uint8_t (*trk_read_sensor_fn)(uint8_t index);

/* 初始化并应用配置 */
void trk_follow_init(const trk_follow_config_t *cfg);

/* 绑定传感器读取回调（必绑） */
void trk_follow_bind_sensor(trk_read_sensor_fn fn);

/* 周期读取所有传感器并做状态滤波（应放在采样节拍中调用） */
void trk_update_sensors(void);

/* 计算并更新位置环 PID 修正量（dt：两次调用间隔秒，须>0） */
void trk_update_position_pid(float dt);

/* 获取位置环修正量（正值=左转，负值=右转） */
int16_t trk_get_correction(void);

/* 状态查询 */
uint8_t trk_is_black_line(void);       /* 任意传感器见黑线 */
uint8_t trk_is_all_black(void);        /* 全部见黑线（启停线） */
uint8_t trk_count_black(void);         /* 见黑的传感器数 */
uint8_t trk_need_turn_left(void);      /* f8(最左触发)->左转 */
uint8_t trk_need_turn_right(void);     /* f1(最右触发)->右转 */
uint8_t trk_get_sensor_state(uint8_t i); /* 第i路滤波后状态(0/1) */

/* 波形/调参可视化字段 */
float trk_get_bias(void);
float trk_get_bias_deriv(void);
float trk_get_p_term(void);
float trk_get_i_term(void);
float trk_get_d_term(void);
void  trk_set_pid(float kp, float ki, float kd);

/* 复位积分与中间量 */
void trk_reset_integral(void);
/* 积分衰减（退出饱和用） */
void trk_decay_integral(float decay);

/* 直道/弯道双 PID 切换 */
void trk_switch_to_straight(void);
void trk_switch_to_curve(void);
void trk_set_straight_pid(float kp, float ki, float kd);
void trk_set_curve_pid(float kp, float ki, float kd);

#endif /* TRACK_FOLLOW_H */