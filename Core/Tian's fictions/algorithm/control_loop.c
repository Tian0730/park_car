#include "control_loop.h"

/*
 * 控制环对象骨架实现。
 * 当前提供：初始化 / 复位 的完整实现，以及 exec 的控制流骨架。
 * PID 的具体计算细节后续填充，这里先用一个清晰的流程占位。
 */

/* 复位环内部状态（PID 积分、上一误差清零） */
void loop_reset(control_loop_t *lp)
{
    if (lp == 0)
        return;

    lp->pid.integral = 0;
    lp->pid.prev_error = 0;
    lp->diff = 0;
}

/* 初始化一个环 */
void loop_init(control_loop_t *lp)
{
    if (lp == 0)
        return;

    loop_reset(lp);
    /* setpoint / feedback 默认清零；回调与参数由外部注册表填充 */
    lp->setpoint = 0;
    lp->feedback = 0;

    /* 抗饱和参数默认值：全满量程、开启条件积分。
     * 若上层未显式配置限幅，则按 int32 全量程，不引入额外钳制。 */
    lp->pid.out_min     = INT32_MIN;
    lp->pid.out_max     = INT32_MAX;
    lp->pid.int_limit   = INT32_MAX;
    lp->pid.anti_windup = 1;
}

/* 工具：把 value 钳制到 [lo, hi] 内 */
static int32_t clamp_i32(int32_t v, int32_t lo, int32_t hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

/* 执行一次本环控制计算，结果写入 lp->diff */
void loop_exec(control_loop_t *lp)
{
    int32_t error;
    int32_t prev_err;              /* 上一拍的误差（微分用） */
    float p_term, i_term, d_term;
    int32_t out, clamped_out;

    if (lp == 0)
        return;

    /* 1. 未使能则旁路：diff 输出 0，不参与混控 */
    if (!lp->enabled)
    {
        lp->diff = 0;
        return;
    }

    /* 2. 取目标值与反馈值（来源由回调决定，未填回调则用字段值） */
    lp->setpoint = (lp->get_setpoint)  ? lp->get_setpoint(lp)  : lp->setpoint;
    lp->feedback = (lp->read_feedback) ? lp->read_feedback(lp) : lp->feedback;

    /* 2.5 [方案C/选择①] 外部专用控制器：若本环由专用模块(如 track_follow、
     *     imu_ahrs)提供 compute 回调，则直接交由其产出 diff，内置 PID 旁路。
     *      —— 仍受 enabled 控制；调度器/混控处理不变，可随时启停。 */
    if (lp->compute)
    {
        lp->compute(lp);
        return;
    }

    error = lp->setpoint - lp->feedback;
    prev_err = lp->pid.prev_error;

    /* 未配置限幅时（退化场景）按全量程处理 */
    if (lp->pid.out_min >= lp->pid.out_max)
    {
        lp->pid.out_min = INT32_MIN;
        lp->pid.out_max = INT32_MAX;
    }
    if (lp->pid.int_limit < 0)
    {
        lp->pid.int_limit = INT32_MAX;
    }

    /* 3. 抗饱和（条件积分）：输出已达限幅时，禁止积分朝"加深饱和"方向累加 */
    p_term = lp->pid.kp * (float)error;
    i_term = lp->pid.ki * (float)(lp->pid.integral);
    d_term = lp->pid.kd * (float)(error - prev_err);
    out = (int32_t)(p_term + i_term + d_term);
    clamped_out = clamp_i32(out, lp->pid.out_min, lp->pid.out_max);

    if (lp->pid.anti_windup)
    {
        const int32_t int_step = error;   /* 本次要累计的积分增量 */
        const int32_t integrate_in_saturation_pos =
            (clamped_out >= lp->pid.out_max) && (int_step > 0);
        const int32_t integrate_in_saturation_neg =
            (clamped_out <= lp->pid.out_min) && (int_step < 0);
        if (!integrate_in_saturation_pos && !integrate_in_saturation_neg)
        {
            lp->pid.integral += int_step;
        }
    }
    else
    {
        /* 非抗饱和模式：普通累加，但做积分限幅 */
        lp->pid.integral += error;
    }

    /* 4. 积分限幅：把积分钳制在 ±int_limit 内 */
    lp->pid.integral = clamp_i32(lp->pid.integral,
                                 -lp->pid.int_limit,
                                 lp->pid.int_limit);

    /* 5. 记录本拍误差，供下一拍微分用 */
    lp->pid.prev_error = error;

    /* 6. 汇总成 diff（带输出限幅） */
    p_term = lp->pid.kp * (float)error;
    i_term = lp->pid.ki * (float)(lp->pid.integral);
    d_term = lp->pid.kd * (float)(error - prev_err);
    out = (int32_t)(p_term + i_term + d_term);
    lp->diff = clamp_i32(out, lp->pid.out_min, lp->pid.out_max);
}