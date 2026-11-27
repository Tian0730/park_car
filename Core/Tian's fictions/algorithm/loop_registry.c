#include "loop_registry.h"

/*
 * 环注册表实现：声明环实例 + 一张统一的可遍历表。
 *
 * 这里的每个环被赋予：分类(速度/转向)、启用与否、分频数、优先级、PID 初始参数。
 * 反馈回调(read_feedback) 与目标回调(get_setpoint) 由传感器驱动/上层填写，
 * 这里暂留空（由外部在某处统一指派），或用默认字段值。
 */

/* 声明环实例：名称建议能对应到其物理语义 */
control_loop_t g_loop_speed = {0};        /* 速度环 */
control_loop_t g_loop_angle = {0};        /* 角度环 */
control_loop_t g_loop_gyro_rate = {0};    /* 角速度环 */
control_loop_t g_loop_track = {0};        /* 循迹位置环 */

/* 统一的可遍历表：顺序即调度遍历顺序 */
control_loop_t *g_loop_table[LOOP_TABLE_SIZE] = {
    &g_loop_speed,
    &g_loop_angle,
    &g_loop_gyro_rate,
    &g_loop_track
};

/* 供内部使用的小工具：按指针从表里找下标 */
static int loop_index_of(control_loop_t *lp)
{
    int i;
    for (i = 0; i < LOOP_TABLE_SIZE; i++)
    {
        if (g_loop_table[i] == lp)
            return i;
    }
    return -1;
}

/* 启用 / 停用某一个环（按指针定位到表里的条目） */
void loop_reg_enable(control_loop_t *lp, int enable)
{
    if (loop_index_of(lp) < 0)
        return;
    lp->enabled = enable ? 1 : 0;
}

/* 复位注册表内所有环 */
void loop_reg_reset_all(void)
{
    int i;
    for (i = 0; i < LOOP_TABLE_SIZE; i++)
    {
        loop_reset(g_loop_table[i]);
    }
}

/* 一次性装配整个注册表的默认配置：
 * 一般由 main 在启动时调用，也可再由上位机覆盖 PID 参数。 */
void loop_reg_build_default(void)
{
    int i;

    /* 速度环：速度类，默认开，按较高频次调度 */
    g_loop_speed.name        = "speed";
    g_loop_speed.cls         = LOOP_CLASS_SPEED;
    g_loop_speed.ctrl_type   = LOOP_CTRL_PID;
    g_loop_speed.enabled     = 1;
    g_loop_speed.divider     = 1;
    g_loop_speed.priority    = 3;
    g_loop_speed.pid.kp      = 1.00f;
    g_loop_speed.pid.ki      = 0.00f;
    g_loop_speed.pid.kd      = 0.00f;

    /* 角度环：转向类，默认开
     * 反馈/目标单位 = 0.1°，偏航 1° 误差 = 10。
     * 实车整定(2025-11): kd=0 无阻尼 => 大误差来回摆尾; ki=0 无积分 =>
     * 小误差残差永远消不掉(回正无力)。对策: 保持 kp=4, 补 kd=2.5 压摆尾,
     * ki=0.1 消小误差残差。
     * 调参指引: 仍摆动=> kp↓ 或降基速; 回正太糯=> kp↑/ki↑; 高频抖=> kd↓; */
    g_loop_angle.name        = "angle";
    g_loop_angle.cls         = LOOP_CLASS_TURN;
    g_loop_angle.ctrl_type   = LOOP_CTRL_PID;
    g_loop_angle.enabled     = 1;
    g_loop_angle.divider     = 1;
    g_loop_angle.priority    = 2;
    g_loop_angle.pid.kp      = 4.00f;
    g_loop_angle.pid.ki      = 1.50f;
    /* kd: 误差差分=转弯阻尼，等价于 "-gyro_z" 内环，用来压大误差阶段的过冲摆尾 */
    g_loop_angle.pid.kd      = 1.50f;
    /* 输出限幅 ±200：base=250 时单侧最差 50、最好 450，
     * 大偏航也不会"一侧归零"，调参更直观可控 */
    g_loop_angle.pid.out_min = -200;
    g_loop_angle.pid.out_max = 200;
    /* 积分钳位 ±200(误差累计单位 0.1°)：ki=0.1 时最大 i_term≈20，
     * 只够兜小稳态偏差，防止长时间直行的微量误差滚成积分导致突然发散 */
    g_loop_angle.pid.int_limit = 200;

    /* 角速度环（陀螺仪）：转向类，默认开 */
    g_loop_gyro_rate.name       = "gyro_rate";
    g_loop_gyro_rate.cls        = LOOP_CLASS_TURN;
    g_loop_gyro_rate.ctrl_type  = LOOP_CTRL_PID;
    g_loop_gyro_rate.enabled    = 1;
    g_loop_gyro_rate.divider    = 2;
    g_loop_gyro_rate.priority   = 2;
    g_loop_gyro_rate.pid.kp     = 1.00f;
    g_loop_gyro_rate.pid.ki     = 0.00f;
    g_loop_gyro_rate.pid.kd     = 0.00f;

    /* 循迹位置环：转向类，默认开，低频调度 */
    g_loop_track.name        = "track";
    g_loop_track.cls         = LOOP_CLASS_TURN;
    g_loop_track.ctrl_type   = LOOP_CTRL_PID;
    g_loop_track.enabled     = 1;
    g_loop_track.divider     = 4;
    g_loop_track.priority    = 1;
    g_loop_track.pid.kp      = 1.00f;
    g_loop_track.pid.ki      = 0.00f;
    g_loop_track.pid.kd      = 0.00f;

    /* 统一初始化（清 PID 内部状态） */
    for (i = 0; i < LOOP_TABLE_SIZE; i++)
    {
        loop_init(g_loop_table[i]);
    }
}