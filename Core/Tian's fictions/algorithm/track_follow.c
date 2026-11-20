#include "track_follow.h"

/*
 * 循迹(灰度位置环)算法实现 —— 芯片无关版
 * 逻辑与原 TI follow.c 一致，仅将硬件读取抽象为回调。
 * 注：原代码里的 lc_printf（VOFA 打印）属于上层演示，此处不移植。
 */

/* 传感器读取回调（默认为空，须经 trk_follow_bind_sensor 绑定） */
static trk_read_sensor_fn g_read_sensor = 0;

/* 位置环 PID 系数 */
static float g_kp = 1.0f;
static float g_ki = 0.0f;
static float g_kd = 0.0f;
static int32_t g_max_corr  = 400;
static float   g_max_int   = 1000.0f;
static float   g_bias_lpf  = 0.2f;
static float   g_dterm_lpf = 0.2f;
static float   g_slew      = 100.0f;

/* 直道/弯道双 PID 备份 */
static float g_kp_straight = 1.0f;
static float g_ki_straight = 0.0f;
static float g_kd_straight = 0.0f;
static float g_kp_curve    = 1.0f;
static float g_ki_curve    = 0.0f;
static float g_kd_curve    = 0.0f;

/* 传感器状态 */
static uint8_t sensor_states[TRK_NUM_SENSORS] = {0};     /* 黑:1 白:0 */
static uint8_t sensor_filtered[TRK_NUM_SENSORS] = {0};   /* 滤波后状态 */
static int32_t sensor_history[TRK_NUM_SENSORS] = {0};    /* 历史计数 */
#define SENSOR_FILTER_COUNT 3  /* 连续3次相同状态才确认 */

static int16_t last_correction = 0;

/* PID 控制变量 */
static float last_bias   = 0.0f;
static float integral    = 0.0f;

static float follow_p_term    = 0.0f;
static float follow_i_term    = 0.0f;
static float follow_d_term    = 0.0f;
static float follow_bias      = 0.0f;
static float follow_bias_filt = 0.0f;
static float follow_d_filt    = 0.0f;
static float follow_bias_deriv = 0.0f;

void trk_follow_bind_sensor(trk_read_sensor_fn fn)
{
    g_read_sensor = fn;
}

void trk_follow_init(const trk_follow_config_t *cfg)
{
    if (cfg == 0)
        return;

    g_kp          = cfg->kp;
    g_ki          = cfg->ki;
    g_kd          = cfg->kd;
    g_max_corr    = cfg->max_correction;
    g_max_int     = cfg->max_integral;
    g_bias_lpf    = cfg->bias_lpf_alpha;
    g_dterm_lpf   = cfg->dterm_lpf_alpha;
    g_slew        = cfg->corr_slew_per_sec;
    g_kp_straight = cfg->kp;
    g_ki_straight = cfg->ki;
    g_kd_straight = cfg->kd;
    g_kp_curve    = cfg->kp;
    g_ki_curve    = cfg->ki;
    g_kd_curve    = cfg->kd;

    trk_reset_integral();
}

/******************************************************************
 * 读取传感器状态（含连续多次确认滤波）
 ******************************************************************/
void trk_update_sensors(void)
{
    int i;
    uint8_t raw;

    if (g_read_sensor == 0)
        return;

    for (i = 0; i < TRK_NUM_SENSORS; i++)
    {
        raw = g_read_sensor((uint8_t)i) ? 1u : 0u;

        if (raw)
        {
            if (sensor_history[i] < SENSOR_FILTER_COUNT)
                sensor_history[i]++;
            if (sensor_history[i] >= SENSOR_FILTER_COUNT)
                sensor_filtered[i] = 1;
        }
        else
        {
            if (sensor_history[i] > -SENSOR_FILTER_COUNT)
                sensor_history[i]--;
            if (sensor_history[i] <= -SENSOR_FILTER_COUNT)
                sensor_filtered[i] = 0;
        }
        sensor_states[i] = sensor_filtered[i];
    }
}

/******************************************************************
 * 计算黑线偏差
 * 返回：-3.5 ~ +3.5（无传感器见线时返回 999.0f）
 * 负数=偏左->右转，正数=偏右->左转
 ******************************************************************/
static float trk_calc_bias(void)
{
    int sum_weight = 0, sum_active = 0;
    const int weights[TRK_NUM_SENSORS] = {-30, -25, -15, -5, 5, 15, 25, 30};

    for (int i = 0; i < TRK_NUM_SENSORS; i++)
    {
        if (sensor_states[i])
        {
            sum_weight += weights[i];
            sum_active++;
        }
    }

    if (sum_active == 0)
        return 999.0f;
    return (float)sum_weight / (sum_active * 10.0f);
}

/******************************************************************
 * 位置环 PID 更新（仅计算修正量，不驱动电机）
 ******************************************************************/
void trk_update_position_pid(float dt)
{
    float bias_raw = trk_calc_bias();
    float bias, bias_diff;
    int correction;

    if (bias_raw > 100.0f || bias_raw < -100.0f)
    {
        last_correction = 0;
        return;
    }

    /* 对离散灰度偏差做一阶低通，降低弯道边缘抖动 */
    follow_bias_filt += (bias_raw - follow_bias_filt) * g_bias_lpf;
    bias = follow_bias_filt;

    /* 积分项：累加偏差，配合 KI 调参（带限幅） */
    integral += bias;
    if (integral >  g_max_int) integral =  g_max_int;
    if (integral < -g_max_int) integral = -g_max_int;

    /* 微分项：除以 dt 得变化率 */
    bias_diff = 0.0f;
    if (dt > 0.0001f)
        bias_diff = (bias - last_bias) / dt;
    /* 微分项低通，避免传感器量化引起的 D 抖动 */
    follow_d_filt += (bias_diff - follow_d_filt) * g_dterm_lpf;
    follow_bias_deriv = follow_d_filt;
    last_bias = bias;

    follow_bias   = bias;
    follow_p_term = bias * g_kp;
    follow_i_term = integral * g_ki;
    follow_d_term = follow_d_filt * g_kd;
    correction = (int)(follow_p_term + follow_i_term + follow_d_term);

    if (correction >  g_max_corr) correction =  g_max_corr;
    if (correction < -g_max_corr) correction = -g_max_corr;

    /* 修正量斜率限制，避免进入/退出弯道时左右轮突变 */
    if (dt > 0.0001f)
    {
        float max_step_f = g_slew * dt;
        int16_t max_step = (int16_t)((max_step_f < 1.0f) ? 1.0f : max_step_f);
        int16_t prev = last_correction;
        int16_t delta = (int16_t)correction - prev;
        if (delta >  max_step) delta =  max_step;
        if (delta < -max_step) delta = -max_step;
        last_correction = (int16_t)(prev + delta);
    }
    else
    {
        last_correction = (int16_t)correction;
    }
}

int16_t trk_get_correction(void)
{
    return -last_correction;
}

uint8_t trk_is_black_line(void)
{
    int i;
    for (i = 0; i < TRK_NUM_SENSORS; i++)
        if (sensor_states[i]) return 1;
    return 0;
}

uint8_t trk_is_all_black(void)
{
    int i;
    for (i = 0; i < TRK_NUM_SENSORS; i++)
        if (!sensor_states[i]) return 0;
    return 1;
}

uint8_t trk_count_black(void)
{
    uint8_t cnt = 0;
    int i;
    for (i = 0; i < TRK_NUM_SENSORS; i++)
        if (sensor_states[i]) cnt++;
    return cnt;
}

uint8_t trk_need_turn_left(void)  { return sensor_states[TRK_NUM_SENSORS - 1]; }
uint8_t trk_need_turn_right(void) { return sensor_states[0]; }

uint8_t trk_get_sensor_state(uint8_t index)
{
    if (index >= TRK_NUM_SENSORS) return 0;
    return sensor_states[index];
}

float trk_get_bias(void)       { return follow_bias; }
float trk_get_bias_deriv(void) { return follow_bias_deriv; }
float trk_get_p_term(void)     { return follow_p_term; }
float trk_get_i_term(void)     { return follow_i_term; }
float trk_get_d_term(void)     { return follow_d_term; }

void trk_set_pid(float kp, float ki, float kd)
{
    g_kp = kp;
    g_ki = ki;
    g_kd = kd;
}

void trk_reset_integral(void)
{
    integral           = 0.0f;
    last_bias          = 0.0f;
    follow_bias_filt   = 0.0f;
    follow_d_filt      = 0.0f;
}

void trk_decay_integral(float decay)
{
    integral *= decay;
}

/******************************************************************
 * 直道/弯道双 PID 切换（兼容协议：先存当前，再载另一套）
 ******************************************************************/
void trk_switch_to_straight(void)
{
    g_kp_curve = g_kp;
    g_ki_curve = g_ki;
    g_kd_curve = g_kd;
    g_kp = g_kp_straight;
    g_ki = g_ki_straight;
    g_kd = g_kd_straight;
}

void trk_switch_to_curve(void)
{
    g_kp_straight = g_kp;
    g_ki_straight = g_ki;
    g_kd_straight = g_kd;
    g_kp = g_kp_curve;
    g_ki = g_ki_curve;
    g_kd = g_kd_curve;
}

void trk_set_straight_pid(float kp, float ki, float kd)
{
    g_kp_straight = kp;
    g_ki_straight = ki;
    g_kd_straight = kd;
}

void trk_set_curve_pid(float kp, float ki, float kd)
{
    g_kp_curve = kp;
    g_ki_curve = ki;
    g_kd_curve = kd;
}