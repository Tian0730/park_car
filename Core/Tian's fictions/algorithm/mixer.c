#include "mixer.h"
#include "loop_registry.h"

/*
 * 差分混控实现。
 *
 * 混控规则与原 TI 版 control_mixer.c 保持一致，仅将数据源从
 * "写死的全局变量" 改为 "遍历环注册表按分类累加"：
 *
 *   原版(固定三路)：total = angle + follow + gyro_rate
 *   本版(通用)    ：total = ∑ 所有已使能 [转向类] 环 的 diff
 *
 *   原版：base = mix_base + speed_diff
 *   本版：base = mix_base + ( ∑ 所有已使能 [速度类] 环 的 diff )
 *
 *   之后的 left=base+total / right=base-total、outer_boost、限幅 完全一致。
 */

static uint32_t  g_mix_base = MIXER_OUT_MIN;
static float     g_diff_scale  = 1.0f;
static float     g_outer_boost = 0.0f;
static uint8_t   g_reverse     = 0;   /* 1: 倒车(差速反号) */

static uint32_t  g_left_out  = 0;
static uint32_t  g_right_out = 0;

void Mixer_Init(uint32_t base_speed)
{
    g_mix_base     = base_speed;
    g_diff_scale   = 1.0f;
    g_outer_boost  = 0.0f;
    g_reverse      = 0;
    g_left_out     = 0;
    g_right_out    = 0;
}

void Mixer_SetBaseSpeed(uint32_t base_speed)
{
    g_mix_base = base_speed;
}

void Mixer_SetOuterBoost(float ratio)
{
    g_outer_boost = ratio;
}

void Mixer_SetDiffScale(float scale)
{
    g_diff_scale = scale;
}

void Mixer_SetReverse(uint8_t rev)
{
    g_reverse = (uint8_t)(rev ? 1U : 0U);
}

uint32_t Mixer_GetLeft(void)
{
    return g_left_out;
}

uint32_t Mixer_GetRight(void)
{
    return g_right_out;
}

/* 内部：按分类累加速度类 / 转向类的 diff */
static void mixer_sum_by_class(int32_t *p_total, int32_t *p_speed_off)
{
    int i;
    *p_total = 0;
    *p_speed_off = 0;

    for (i = 0; i < LOOP_TABLE_SIZE; i++)
    {
        control_loop_t *lp = g_loop_table[i];
        if (lp == 0 || !lp->enabled)
            continue;                 /* 未使能环不参与混控（旁路） */

        if (lp->cls == LOOP_CLASS_TURN)
            *p_total += lp->diff;
        else /* LOOP_CLASS_SPEED */
            *p_speed_off += lp->diff;
    }
}

void Mixer_Apply(void)
{
    int32_t total, speed_off;
    int32_t base, left, right;

    /* 1. 遍历注册表，分类累加得到总转向差 total 与速度偏移 speed_off */
    mixer_sum_by_class(&total, &speed_off);

    /* 2. 对总转向差应用总缩放系数（原版 diff_scale） */
    total = (int32_t)((float)total * g_diff_scale);

    /* 2.5 倒车差速反号：四轮反转倒车时, 同样的差速会产生方向相反的偏航,
     * 若直接输出将把角度环纠偏变成正反馈(打转/走不直)。
     * 对 total 取反后, left/right 的差速极性在后退运动下等效回前进时的
     * 纠偏方向, 倒车即可走直线。 */
    if (g_reverse)
        total = -total;

    /* 3. 基础油门 = 配置基速 + 速度类环的偏移 */
    base = (int32_t)g_mix_base + speed_off;

    /* 4. 差分：左 = base+total，右 = base-total */
    left  = base + total;
    right = base - total;

    /* 5. 弯内助推（原版 outer_boost）：转向时对减速侧再补一脚 */
    if (g_outer_boost > 0.001f)
    {
        int32_t abs_total = (total > 0) ? total : -total;
        int32_t boost = (int32_t)((float)abs_total * g_outer_boost);
        if (total > 0)
            left += boost;
        else
            right += boost;
    }

    /* 6. 限幅到 [0,999] */
    if (left  < MIXER_OUT_MIN) left  = MIXER_OUT_MIN;
    if (left  > MIXER_OUT_MAX) left  = MIXER_OUT_MAX;
    if (right < MIXER_OUT_MIN) right = MIXER_OUT_MIN;
    if (right > MIXER_OUT_MAX) right = MIXER_OUT_MAX;

    g_left_out  = (uint32_t)left;
    g_right_out = (uint32_t)right;
}