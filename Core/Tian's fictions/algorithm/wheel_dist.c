#include "wheel_dist.h"
#include "mixer.h"

/*
 * 轮分布实现。
 *
 * 读取 Mixer 算出的左右指令，按当前形态映射到 2 或 4 个电机通道，
 * 最后通过已注册的驱动原语 wheel_drive_fn 写出。
 */

static wheel_form_t   g_form = WHEEL_FORM_2WHEEL;
static wheel_drive_fn g_drive = 0;   /* 未绑定前为 0，运行无忧刷 */

void wheel_dist_set_form(wheel_form_t form)
{
    g_form = form;
}

void wheel_dist_bind_drive(wheel_drive_fn fn)
{
    g_drive = fn;
}

/* 内部：安全写出单个通道 */
static void write_ch(wheel_motor_t ch, uint32_t v)
{
    if (g_drive)
        g_drive(ch, v);
}

void wheel_dist_run(void)
{
    uint32_t left  = Mixer_GetLeft();
    uint32_t right = Mixer_GetRight();

    if (g_form == WHEEL_FORM_4WHEEL_DIFF)
    {
        /* 4轮差速：同侧联动，左右各 2 个电机 */
        write_ch(WHEEL_MOTOR_LEFT,        left);
        write_ch(WHEEL_MOTOR_LEFT_REAR,   left);
        write_ch(WHEEL_MOTOR_RIGHT,       right);
        write_ch(WHEEL_MOTOR_RIGHT_REAR,  right);
    }
    else
    {
        /* 2轮：左右各 1 个电机 */
        write_ch(WHEEL_MOTOR_LEFT,  left);
        write_ch(WHEEL_MOTOR_RIGHT, right);
    }
}