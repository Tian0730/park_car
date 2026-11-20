#include "encoder_speed.h"

/*
 * 编码器测速算法实现（芯片无关版）—— 4 通道 / 2 轮 4 轮自适应
 * 逻辑与原 TI encoder.c 一致，仅将硬件读写抽象为回调。
 * 通道数组按 enc_channel_t 索引存放，2 轮形态只统计前两路。
 */

/* 数据源回调（默认为 NULL，须经 enc_bind_source 绑定） */
static enc_new_data_fn   g_new_data = 0;
static enc_read_pulse_fn g_read_pls = 0;

/* 运行期配置（从 cfg 复制，避免持有外部指针） */
static uint32_t  s_period_ms = 5;
static uint32_t  s_decim     = 4;
static uint32_t  s_resolution = 1;
static float     s_gear      = 1.0f;
static float     s_wheel_mm  = 65.0f;
static float     s_alpha     = 0.15f;

/* 测速形态：2轮 / 4轮差速（默认 2 轮） */
static enc_form_t s_form = ENC_FORM_2WHEEL;

/* 本轮实际参与的通道数（按形态决定） */
static uint32_t active_ch_count(void)
{
    return (s_form == ENC_FORM_4WHEEL_DIFF) ? (uint32_t)ENC_CH_COUNT
                                            : 2u;   /* 左前/右前 */
}

/* 速度数据（按通道数组） */
static enc_sample_t s_sample = {0};

/* 滤波后的速度（用于对外输出，按通道） */
static float s_mmps_filt[ENC_CH_COUNT] = {0};

/* 脉冲累积（降采样用，按通道） */
static int32_t s_acc[ENC_CH_COUNT] = {0};
static uint32_t s_decim_count = 0;

/* 路程累积 (mm)：前进为正，后退为负，按通道 */
static float s_dist[ENC_CH_COUNT] = {0};

/* "有新采样"标志：驱动 ISR 里可调用 enc_signal_new_data() 置位，
 * 供 poll 模式的 new_data 回调读取。 */
static int s_pending = 0;

/* 每脉冲对应距离（mm），由配置计算 */
static float s_mm_per_pulse = 0.0f;

void enc_signal_new_data(void)
{
    s_pending = 1;
}

/* “是否有新数据”的内置默认实现（使用 enc_signal_new_data 置的标志） */
static int enc_default_new_data(void)
{
    return s_pending != 0;
}

void enc_bind_source(enc_new_data_fn new_data, enc_read_pulse_fn read_pulse)
{
    g_new_data = new_data ? new_data : enc_default_new_data;
    g_read_pls = read_pulse;
}

void enc_speed_init(const enc_config_t *cfg)
{
    float pulses_per_rev;
    int i;

    if (cfg == 0)
        return;

    if (cfg->sample_period_ms)  s_period_ms = cfg->sample_period_ms;
    if (cfg->decimation)        s_decim     = cfg->decimation;
    if (cfg->resolution)        s_resolution= cfg->resolution;
    if (cfg->gear_ratio > 0.0f) s_gear      = cfg->gear_ratio;
    if (cfg->wheel_diameter_mm > 0.0f) s_wheel_mm = cfg->wheel_diameter_mm;
    if (cfg->filter_alpha > 0.0f) s_alpha  = cfg->filter_alpha;

    if (!g_new_data) g_new_data = enc_default_new_data;

    /* 每脉冲距离 = π·直径 / (分辨率 × 减速比) */
    pulses_per_rev = (float)s_resolution * s_gear;
    s_mm_per_pulse = (3.1415926f * s_wheel_mm) / pulses_per_rev;

    for (i = 0; i < ENC_CH_COUNT; i++)
    {
        s_sample.pulses[i] = 0;
        s_sample.rpm[i]    = 0.0f;
        s_sample.mmps[i]   = 0.0f;
        s_mmps_filt[i]     = 0.0f;
        s_acc[i]           = 0;
        s_dist[i]          = 0.0f;
    }
    s_decim_count = 0;
    s_pending     = 0;
}

void enc_set_form(enc_form_t form)
{
    s_form = form;
}

enc_form_t enc_get_form(void)
{
    return s_form;
}

/**
 * @brief 更新车轮速度数据（累积式降采样，按形态只统计活动通道）
 * @details 每次采样(period_ms)累积脉冲，每 decimation 次计算一次速度。
 *          2轮形态只读左前/右前；4轮差速形态读全部四路。
 * @return 1=有新速度数据, 0=数据未更新或未绑定读取回调
 */
uint8_t enc_update(void)
{
    int i;
    int32_t dp;
    uint32_t nch, ch;
    float sample_period_sec, pulses_per_rev, wheel_circumference, a;

    if (g_read_pls == 0 || g_new_data == 0)
        return 0;

    if (!g_new_data())
        return 0;
    s_pending = 0;   /* 消费掉新数据标志 */

    nch = active_ch_count();
    if (nch > (uint32_t)ENC_CH_COUNT)
        nch = (uint32_t)ENC_CH_COUNT;

    /* 累积本周期脉冲（只统计形态允许的通道） */
    for (ch = 0, i = 0; ch < nch; ch++, i++)
    {
        dp = g_read_pls((enc_channel_t)ch);
        s_acc[i] += dp;
    }
    s_decim_count++;

    if (s_decim_count < s_decim)
        return 0;

    /* 达到降采样次数，计算速度 */
    for (ch = 0, i = 0; ch < nch; ch++, i++)
    {
        s_sample.pulses[i] = s_acc[i];
    }

    sample_period_sec = ((float)s_period_ms * (float)s_decim) / 1000.0f;
    pulses_per_rev = (float)s_resolution * s_gear;

    for (ch = 0, i = 0; ch < nch; ch++, i++)
    {
        s_sample.rpm[i]  = ((float)s_acc[i] / pulses_per_rev) * (60.0f / sample_period_sec);
    }

    wheel_circumference = 3.1415926f * s_wheel_mm;
    for (ch = 0, i = 0; ch < nch; ch++, i++)
    {
        s_sample.mmps[i] = s_sample.rpm[i] * wheel_circumference / 60.0f;
    }

    /* 一阶低通滤波（只对活动通道） */
    a = s_alpha;
    for (ch = 0, i = 0; ch < nch; ch++, i++)
    {
        s_mmps_filt[i] = s_mmps_filt[i] * (1.0f - a) + s_sample.mmps[i] * a;
    }

    /* 路程累积：脉冲数 × 每脉冲距离 */
    for (ch = 0, i = 0; ch < nch; ch++, i++)
    {
        s_dist[i] += (float)s_acc[i] * s_mm_per_pulse;
    }

    /* 重置累积 */
    for (ch = 0, i = 0; ch < nch; ch++, i++)
    {
        s_acc[i] = 0;
    }
    s_decim_count = 0;

    return 1;
}

const enc_sample_t *enc_get_sample(void)
{
    return &s_sample;
}

int32_t enc_get_channel_pulses(enc_channel_t ch)
{
    if ((uint32_t)ch >= (uint32_t)ENC_CH_COUNT) return 0;
    return s_sample.pulses[ch];
}

float enc_get_channel_rpm(enc_channel_t ch)
{
    if ((uint32_t)ch >= (uint32_t)ENC_CH_COUNT) return 0.0f;
    return s_sample.rpm[ch];
}

float enc_get_channel_mmps(enc_channel_t ch)
{
    if ((uint32_t)ch >= (uint32_t)ENC_CH_COUNT) return 0.0f;
    return s_mmps_filt[ch];
}

float enc_get_channel_distance(enc_channel_t ch)
{
    if ((uint32_t)ch >= (uint32_t)ENC_CH_COUNT) return 0.0f;
    return s_dist[ch];
}

/* 侧平均 = 该侧活动通道之和 / 数量。
 * 2轮形态只用前轮，4轮差速形态用前+后求平均。 */
static float side_average_mmps(enc_channel_t front, enc_channel_t rear)
{
    float sum = s_mmps_filt[front];
    float n = 1.0f;
    if (s_form == ENC_FORM_4WHEEL_DIFF)
    {
        sum += s_mmps_filt[rear];
        n = 2.0f;
    }
    return sum / n;
}

static float side_average_rpm(enc_channel_t front, enc_channel_t rear)
{
    float sum = s_sample.rpm[front];
    float n = 1.0f;
    if (s_form == ENC_FORM_4WHEEL_DIFF)
    {
        sum += s_sample.rpm[rear];
        n = 2.0f;
    }
    return sum / n;
}

static float side_average_dist(enc_channel_t front, enc_channel_t rear)
{
    float sum = s_dist[front];
    if (s_form == ENC_FORM_4WHEEL_DIFF)
        sum += s_dist[rear];
    return sum;
}

float enc_get_left_rpm(void)  { return side_average_rpm(ENC_CH_LEFT,       ENC_CH_LEFT_REAR); }
float enc_get_right_rpm(void) { return side_average_rpm(ENC_CH_RIGHT,      ENC_CH_RIGHT_REAR); }
float enc_get_left_mmps(void) { return side_average_mmps(ENC_CH_LEFT,      ENC_CH_LEFT_REAR); }
float enc_get_right_mmps(void){ return side_average_mmps(ENC_CH_RIGHT,     ENC_CH_RIGHT_REAR); }

float enc_get_speed_diff(void)
{
    return enc_get_left_mmps() - enc_get_right_mmps();
}

float enc_get_average_mmps(void)
{
    return (enc_get_left_mmps() + enc_get_right_mmps()) / 2.0f;
}

float enc_get_mm_per_pulse(void)
{
    return s_mm_per_pulse;
}

void enc_get_distance(float *left_mm, float *right_mm)
{
    if (left_mm)  *left_mm  = side_average_dist(ENC_CH_LEFT,  ENC_CH_LEFT_REAR);
    if (right_mm) *right_mm = side_average_dist(ENC_CH_RIGHT, ENC_CH_RIGHT_REAR);
}

float enc_get_left_distance(void)
{
    return side_average_dist(ENC_CH_LEFT, ENC_CH_LEFT_REAR);
}

float enc_get_right_distance(void)
{
    return side_average_dist(ENC_CH_RIGHT, ENC_CH_RIGHT_REAR);
}

float enc_get_average_distance(void)
{
    return (enc_get_left_distance() + enc_get_right_distance()) / 2.0f;
}

void enc_reset_distance(void)
{
    int i;
    for (i = 0; i < ENC_CH_COUNT; i++)
        s_dist[i] = 0.0f;
}