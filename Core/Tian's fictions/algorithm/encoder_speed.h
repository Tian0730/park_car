#ifndef ENCODER_SPEED_H
#define ENCODER_SPEED_H

#include <stdint.h>

/*
 * 编码器测速算法层（芯片无关版）—— 4 通道/2 轮 4 轮自适应
 * ------------------------------------------------------------
 * 从原 TI encoder.c 移植而来，仅替换硬件依赖为回调：
 *   1.  "是否有新的编码器采样数据"   -> 绑定的 enc_new_data_fn
 *   2.  "读某通道的脉冲计数"        -> 绑定的 enc_read_pulse_fn
 *
 * 通道数固定为 4（左前/右前/左后/右后，与 wheel_dist 的电机通道对齐）：
 *   - 2 轮形态：只用 左前/右前 (ENC_CH_LEFT / ENC_CH_RIGHT) 两路
 *   - 4 轮差速形态：四路全用，同侧取平均作为该侧速度
 *
 * 其余算法（降采样累加、RPM/mm/s 换算、低通滤波、路程累积）与原逻辑一致。
 *
 * 使用方式（由上层/驱动在启动时绑定）：
 *   enc_speed_init(&cfg);
 *   enc_set_form(ENC_FORM_4WHEEL_DIFF);        // 或 2WHEEL
 *   enc_bind_source(new_data, read_pulse);     // 驱动层提供
 *   // ... 主循环调用 enc_update()：
 *   if (enc_update()) {  // 有更新的速度
 *       float v = enc_get_left_mmps();         // 左侧平均(4轮=前+后/2)
 *   }
 * ------------------------------------------------------------
 */

/* 编码器通道索引：与 wheel_dist.h 的电机通道一一对应。 */
typedef enum
{
    ENC_CH_LEFT        = 0,   /* 左前(2轮/4轮都启用) */
    ENC_CH_RIGHT       = 1,   /* 右前(2轮/4轮都启用) */
    ENC_CH_LEFT_REAR   = 2,   /* 左后(仅4轮启用) */
    ENC_CH_RIGHT_REAR  = 3,   /* 右后(仅4轮启用) */
    ENC_CH_COUNT       = 4
} enc_channel_t;

/* 测速形态：2 轮或 4 轮差速 */
typedef enum
{
    ENC_FORM_2WHEEL = 0,      /* 只统计左前/右前两路 */
    ENC_FORM_4WHEEL_DIFF      /* 四路全统计，同侧取平均 */
} enc_form_t;

/* 硬件/机械参数（由上层按实车配置，替代原 car_config.h 宏） */
typedef struct
{
    /* 定时器采样周期 (ms)，即每次读到新脉冲数据的间隔 */
    uint16_t sample_period_ms;

    /* 降采样系数：累加 N 次采样后再计算速度。
     * 4次=20ms有效周期，约6~8脉冲/次，量化噪声降至~15% */
    uint16_t decimation;

    /* 编码器分辨率（线数） */
    uint16_t resolution;

    /* 电机减速比 */
    float    gear_ratio;

    /* 车轮直径 (mm) */
    float    wheel_diameter_mm;

    /* 速度低通滤波系数 (0~1)。越小越平滑，越大越灵敏。
     * alpha=0.15 表示约 33ms 响应 63% 阶跃变化 */
    float    filter_alpha;
} enc_config_t;

/* 输出结果结构：一次新数据对应的各通道测速值（按通道数组存放） */
typedef struct
{
    int32_t pulses[ENC_CH_COUNT];  /* 各通道脉冲计数 */
    float   rpm[ENC_CH_COUNT];     /* 各通道转速 (rpm) */
    float   mmps[ENC_CH_COUNT];    /* 各通道线速度 (mm/s) */
} enc_sample_t;

/* ------------------------------------------------------------------
 * 硬件绑定回调（必绑，否则无法工作）
 *----------------------------------------------------------------- */

/* 返回 1 = 最近一段时间内存在能被读取的新编码器脉冲数据（采样 ISR 已置位） */
typedef int  (*enc_new_data_fn)(void);
/* 读取指定通道自上次读取起累积的脉冲增量（ch: enc_channel_t） */
typedef int32_t (*enc_read_pulse_fn)(enc_channel_t ch);

/* 暴露给驱动/ISR 用的"有新采样"标记置位，便于 poll 模式绑定到回调 */
void enc_signal_new_data(void);

/* ------------------------------------------------------------------
 * 配置与初始化
 *----------------------------------------------------------------- */
void enc_speed_init(const enc_config_t *cfg);

/* 设置测速形态：2轮 / 4轮差速（默认为 2 轮） */
void enc_set_form(enc_form_t form);
enc_form_t enc_get_form(void);

/* 供中断/回调绑定的数据源切换：可在运行期更换底层数据来源 */
void enc_bind_source(enc_new_data_fn new_data, enc_read_pulse_fn read_pulse);

/* 更新车轮速度（累积式降采样）。调用方应把它放在主循环（或低频节拍）中。
 * 返回 1 = 本次算出了新速度，0 = 采样未到或未更新。
 * 内部通过 enc_new_data_fn 判断是否有新数据。 */
uint8_t enc_update(void);

/* ------------------------------------------------------------------
 * 查询接口
 *----------------------------------------------------------------- */
/* 原始采样结构体（按通道数组） */
const enc_sample_t *enc_get_sample(void);

/* 按通道查询（任意时刻可用） */
int32_t enc_get_channel_pulses(enc_channel_t ch); /* 最近一次累积脉冲 */
float   enc_get_channel_rpm(enc_channel_t ch);    /* 最近一次转速 */
float   enc_get_channel_mmps(enc_channel_t ch);   /* 滤波后线速度 */
float   enc_get_channel_distance(enc_channel_t ch); /* 单通道路程 mm */

/* 便捷查询：左右侧（4轮形态返回同侧平均，2轮形态=单前轮） */
float enc_get_left_rpm(void);
float enc_get_right_rpm(void);
float enc_get_left_mmps(void);    /* 滤波后左侧平均线速度，用于速度环反馈 */
float enc_get_right_mmps(void);   /* 滤波后右侧平均线速度 */
float enc_get_speed_diff(void);   /* 左-右 速度差 (mm/s) */
float enc_get_average_mmps(void); /* 左右平均线速度 (mm/s) */
float enc_get_mm_per_pulse(void); /* 每脉冲距离 (mm/脉冲) */

/* 路程查询 */
void  enc_get_distance(float *left_mm, float *right_mm); /* 左右侧累计路程 */
float enc_get_left_distance(void);
float enc_get_right_distance(void);
float enc_get_average_distance(void);
void  enc_reset_distance(void);

#endif /* ENCODER_SPEED_H */