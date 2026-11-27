#include "key.h"
#include "main.h"
#include "tim.h"

/*
 * 按键功能模块实现 (User/key.c)。
 *
 * 按键 1~12 的逻辑(2025-11-26 重构版)：
 *    1~6   : 目标编号 1~6 (内部库位 A~F)
 *    7     : 总控 = 模式选择(单击在模式0~6之间循环)
 *    8,9,10 : 无功能
 *    11  : 数据确认(存储当前目标编号, 等待填入下一个数, 模式3准备第二个编号)
 *    12  : 上电确认, 按下发车(经 KEY_BindLaunch 注入的驱动回调执行动作)
 *
 * 所有状态可通过 key.h 的 Get 接口查询(驱动层 OLED 反馈见 main.c)。
 */

/* TIM5 CH2 (PA1, BUZZER)：PSC=83, ARR=369 -> ~2.7kHz，50% 占空比发声 */
#define BUZZER_COMPARE 185U

/* ---- 按键模块内部状态 ---- */
static key_slot_t s_slot        = KEY_SLOT_A;
static key_mode_t s_mode        = KEY_MODE_REVERSE;
static uint8_t    s_buzzer_on   = 0U;   /* 0=关 1=开 */
static uint8_t    s_bz_started  = 0U;   /* TIM5 PWM CH2 已启动 */
static uint8_t    s_boot_ok     = 0U;   /* 上电确认标志 */
static uint32_t   s_pending     = 0U;   /* 待确认数据 */
static uint32_t   s_data[KEY_DATA_MAX]; /* 已确认数据表 */
static uint8_t    s_data_count  = 0U;
static key_launch_fn s_launch   = 0;

/* ---- 系统总控: 模式0~6 循环选择(按键1) ---- */
static key_sys_mode_t s_sys_mode        = KEY_SYS_MODE_0;
static key_sys_mode_change_fn s_mode_change = 0;

/* 模式短名表(与枚举下标一一对应, 供 OLED/串口显示: 0 1 2 3 4 5 6) */
static const char s_sys_mode_text[KEY_SYS_MODE_NUM][8] = {
    "0", "1", "2", "3", "4", "5", "6"
};

/* 蜂鸣器实际控制：开=50% 方波发声, 关=停止 PWM */
static void buzzer_apply(void)
{
    if (s_buzzer_on)
    {
        __HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_2, BUZZER_COMPARE);
        if (!s_bz_started)
        {
            if (HAL_TIM_PWM_Start(&htim5, TIM_CHANNEL_2) == HAL_OK)
                s_bz_started = 1U;
        }
    }
    else if (s_bz_started)
    {
        HAL_TIM_PWM_Stop(&htim5, TIM_CHANNEL_2);
        s_bz_started = 0U;
    }
}

void KEY_Init(void)
{
    s_slot       = KEY_SLOT_A;
    s_mode       = KEY_MODE_REVERSE;
    s_buzzer_on  = 0U;
    s_boot_ok    = 0U;
    s_pending    = 0U;
    s_data_count = 0U;
    s_launch     = 0;
    s_sys_mode   = KEY_SYS_MODE_0;  /* 上电默认模式0: 倒车入库 */
    s_mode_change = 0;
    if (s_bz_started)
    {
        HAL_TIM_PWM_Stop(&htim5, TIM_CHANNEL_2);
        s_bz_started = 0U;
    }
}

void KEY_Process(uint8_t key)
{
    switch (key)
    {
        /* 6: 目标编号 6(库位 F, 同时自动填入"待确认值"供 KEY11 确认存储) */
        case 6:  KEY_SetSlot(KEY_SLOT_F); KEY_SetPendingValue((uint32_t)KEY_GetSlot()); break;

        /* 7: 总控=模式选择, 单击在模式0~6之间循环 */
        case 7:
            KEY_SetSysMode((uint8_t)(((uint8_t)s_sys_mode + 1U) % (uint8_t)KEY_SYS_MODE_NUM));
            break;

        /* 1~5: 目标编号 1~5 (内部库位 A~E) */
        case 1:  KEY_SetSlot(KEY_SLOT_A); KEY_SetPendingValue((uint32_t)KEY_GetSlot()); break;
        case 2:  KEY_SetSlot(KEY_SLOT_B); KEY_SetPendingValue((uint32_t)KEY_GetSlot()); break;
        case 3:  KEY_SetSlot(KEY_SLOT_C); KEY_SetPendingValue((uint32_t)KEY_GetSlot()); break;
        case 4:  KEY_SetSlot(KEY_SLOT_D); KEY_SetPendingValue((uint32_t)KEY_GetSlot()); break;
        case 5:  KEY_SetSlot(KEY_SLOT_E); KEY_SetPendingValue((uint32_t)KEY_GetSlot()); break;

        /* 8,9,10: 无功能(按键映射已移除) */

        /* 11: 数据确认 */
        case 11: KEY_ConfirmData(); break;

        /* 12: 上电确认, 按下发车 */
        case 12: KEY_Launch();      break;

        default: break;
    }
}

void KEY_SetSlot(key_slot_t s)
{
    if (s < KEY_SLOT_NUM)
        s_slot = s;
}

void KEY_SetMode(key_mode_t m)
{
    if (m < KEY_MODE_NUM)
        s_mode = m;
}

void KEY_SetBuzzer(uint8_t on)
{
    s_buzzer_on = (uint8_t)(on ? 1U : 0U);
    buzzer_apply();
}

void KEY_SetPendingValue(uint32_t v)
{
    s_pending = v;
}

void KEY_ConfirmData(void)
{
    if (s_data_count < KEY_DATA_MAX)
        s_data[s_data_count++] = s_pending;
}

void KEY_Launch(void)
{
    s_boot_ok = 1U;
    if (s_launch)
        s_launch((uint8_t)s_mode, (uint8_t)s_slot);
}

uint8_t KEY_GetSlot(void)          { return (uint8_t)s_slot; }
uint8_t KEY_GetMode(void)          { return (uint8_t)s_mode; }
uint8_t KEY_GetBuzzer(void)        { return s_buzzer_on; }
uint8_t KEY_GetBootConfirmed(void) { return s_boot_ok; }
uint8_t KEY_GetDataCount(void)     { return s_data_count; }

uint32_t KEY_GetData(uint8_t idx)
{
    return (idx < s_data_count) ? s_data[idx] : 0U;
}

void KEY_BindLaunch(key_launch_fn fn)
{
    s_launch = fn;
}

/* ---- 7 系统模式接口 ---- */

void KEY_SetSysMode(uint8_t m)
{
    if (m >= (uint8_t)KEY_SYS_MODE_NUM)
        return;
    if ((uint8_t)s_sys_mode == m)
        return;
    s_sys_mode = (key_sys_mode_t)m;
    if (s_mode_change)
        s_mode_change(m);
}

uint8_t KEY_GetSysMode(void)
{
    return (uint8_t)s_sys_mode;
}

const char *KEY_GetSysModeText(void)
{
    return s_sys_mode_text[(uint8_t)s_sys_mode];
}

void KEY_BindSysModeChange(key_sys_mode_change_fn fn)
{
    s_mode_change = fn;
}