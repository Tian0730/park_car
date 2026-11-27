#ifndef KEY_H
#define KEY_H

#include <stdint.h>

/*
 * 按键功能模块 (User/key.c)。
 *
 * 按键 1~12 的逻辑全部集中在此，由 main.c 的 app_key_action 转发调用。
 *
 * 按键分配(2025-11-26 重构版)：
 *   1  : 总控 = 模式选择(单击在模式0~6之间循环)
 *   2~7: 目标编号 1~6 (对应内部库位 A~F)
 *   8,9,10 : 无功能
 *   11 : 数据确认(存储当前目标编号, 等待填入下一个数, 模式3准备第二个编号)
 *   12 : 上电确认, 按下发车
 *
 * 可通过 KEY_Process(key) 模拟"按下第 n 个按键"来复用处理逻辑。
 */

/* 目标库位: A~F 对应 0~5 */
typedef enum
{
    KEY_SLOT_A = 0,
    KEY_SLOT_B,
    KEY_SLOT_C,
    KEY_SLOT_D,
    KEY_SLOT_E,
    KEY_SLOT_F,
    KEY_SLOT_NUM
} key_slot_t;

/* 入库方式 */
typedef enum
{
    KEY_MODE_REVERSE = 0,   /* 倒车入库 */
    KEY_MODE_SIDE,          /* 侧方入库 */
    KEY_MODE_NUM
} key_mode_t;

#define KEY_DATA_MAX  8U    /* 可确认存储的数据条数 */

/* 系统总控模式: 模式0~6, KEY1 单击循环 */
typedef enum
{
    KEY_SYS_MODE_0 = 0,     /* 模式0: 选目标编号->12延时0.5s发车->停后倒车入库->停5s->倒车区出库 */
    KEY_SYS_MODE_1,         /* 模式1: 选目标编号->12延时0.5s发车->停后侧方入库->停1.5s->侧方区出库 */
    KEY_SYS_MODE_2,         /* 模式2: 选目标编号->12延时0.5s发车->直行5s后停车结束(逻辑待补充) */
    KEY_SYS_MODE_3,         /* 模式3: 编号1->11确认->编号2->12延时0.5s发车; 两次停车各入库+1.5s+出库 */
    KEY_SYS_MODE_4,         /* 模式4: 选目标编号->12延时0.5s发车->先倒车区出库->直行->停后侧方停车 */
    KEY_SYS_MODE_5,         /* 模式5: 选目标编号->12不发车, 等K230 GO后直行->停后倒车入库->停1.5s->倒车区出库 */
    KEY_SYS_MODE_6,         /* 模式6: 12延时0.5s发车->直行接收K230库位信息->停后OLED打印识别数字 */
    KEY_SYS_MODE_NUM
} key_sys_mode_t;

/* 模式切换回调: 参数为新模式(KEY_SYS_MODE_*), 由驱动层做实际动作切换 */
typedef void (*key_sys_mode_change_fn)(uint8_t mode);

/* 发车回调: 参数为按下时的入库方式与目标库位 */
typedef void (*key_launch_fn)(uint8_t mode, uint8_t slot);

void KEY_Init(void);
void KEY_Process(uint8_t key);      /* 处理一次按键按下(1~12) */

/* KEY1 总控模式接口 */
void KEY_SetSysMode(uint8_t m);          /* 直接指定模式(0~6) */
uint8_t KEY_GetSysMode(void);            /* 查询当前模式 */
const char *KEY_GetSysModeText(void);    /* 当前模式短名(OLED/串口)  */
void KEY_BindSysModeChange(key_sys_mode_change_fn fn);  /* 绑定切换回调 */

/* 单个动作入口(供 KEY1 等组合逻辑直接调用) */
void KEY_SetSlot(key_slot_t s);
void KEY_SetMode(key_mode_t m);
void KEY_SetBuzzer(uint8_t on);
void KEY_SetPendingValue(uint32_t v);  /* 填入待确认数据 */
void KEY_ConfirmData(void);            /* KEY11: 存储确认 */
void KEY_Launch(void);                 /* KEY12: 上电确认发车 */

/* 状态查询 */
uint8_t  KEY_GetSlot(void);
uint8_t  KEY_GetMode(void);
uint8_t  KEY_GetBuzzer(void);
uint8_t  KEY_GetBootConfirmed(void);
uint8_t  KEY_GetDataCount(void);
uint32_t KEY_GetData(uint8_t idx);

void KEY_BindLaunch(key_launch_fn fn);

#endif /* KEY_H */