#ifndef MODE_H
#define MODE_H

#include <stdint.h>
#include "wheel_dist.h"

/*
 * 模式模块 (User/mode.c)。
 *
 * 集中管理模式0~6 的全部业务逻辑：
 *   - 各模式状态机(选目标编号 / KEY11 确认 / 延时0.5s发车 / 等K230发车 / 直行 /
 *     K230 停车指令 / 入库·出库原语调度)
 *   - K230 视觉串口指令解析: 原K230(USART3) 停车 STOP / 库位信息 + 新增K230(USART2) 发车 GO
 *   - KEY12 发车动作分发、KEY7 模式切换后的状态清理与环表重建
 *   - 按键功能: 7=总控模式选择 1~6=目标编号1~6 8~10=无功能 11=确认数据 12=发车
 *
 * 与驱动层(main.c)的边界：
 *   - 电机输出写 / 串口收发 / 蜂鸣器 PWM 等"芯片原语"由 main() 经 mode_init 注入
 *   - 电机总闸 s_motor_enable 归本模块所有，main.c 之 app_motor_write 经
 *     mode_get_motor_enable() 读它做 PWM 输出门控
 *   - 角度环目标航向 g_target_yaw 为全局共享变量(本文件 extern 声明, 定义在 main.c)
 */

/* 直行基础油门 0~999(≈35% 占空比) */
#define STRAIGHT_BASE      350  /* 模式6(信息获取): 保持原样 */
#define STRAIGHT_BASE_LOW  250  /* 模式0~5 直行: 调低一档 */

/* K230 视觉串口通信开关:
 *   1 = 正式通信: 启用 USART2 中断接收 + 行解析 + 库位信息下发(main.c 同开关)
 *   0 = 模拟测试: 不收发串口, 靠定时延时自动置位 STOP/GO 标志(接入前调试用)
 * 模拟代码全部保留在 #if !K230_SERIAL_COMM 中, 改回 0 即可切回调试模式。 */
#define K230_SERIAL_COMM  1

/* 角度环目标 yaw (°): 模式发车时锁定, main.c 主循环角度环取它作目标 */
extern int32_t g_target_yaw;

/* 驱动层原语类型: 电机写幅值 0~999 / 调试串口(USART3)写 / 原K230串口(USART3)写 /
 * 新增K230串口(USART2)写(只发当前模式, 不发目标) */
typedef void (*mode_motor_write_fn)(wheel_motor_t ch, uint32_t value);
typedef void (*mode_tx_fn)(const char *str);

/* 注入驱动层原语; 由 main() 在各模块初始化完成后调用一次 */
void mode_init(mode_motor_write_fn motor_write,
               mode_tx_fn pid_tx,
               mode_tx_fn k230_tx,
               mode_tx_fn k230_go_tx);

/* 主循环节拍: 依次运行模式0~6 状态机 + K230 指令行解析 */
void mode_periodic(void);

/* K230 串口逐字节接收入口(ISR 上下文):
 *   原K230(USART3): 停车 STOP / 库位信息 ------> mode_rx_k230_byte
 *   新增K230(USART2): 发车 GO(模式5) ----------> mode_rx_k230_go_byte */
void mode_rx_k230_byte(uint8_t byte);
void mode_rx_k230_go_byte(uint8_t byte);

/* 按键回调(绑定给 key.c): KEY7 按下切换模式 / KEY12 按下按当前模式发起车流程 */
void mode_sys_changed(uint8_t mode);
void mode_key_launch(uint8_t mode, uint8_t slot);

/* 电机总闸: 主循环 app_motor_write 读它做输出门控, 模式代码通过访问器开关 */
uint8_t mode_get_motor_enable(void);
void    mode_set_motor_enable(uint8_t on);

/* 模式6: K230 库位信息中识别到的数字串(依次追加), 供 main.c OLED 打印 */
const char *mode_get_k230_slot_text(void);

/* 模式2: 点位采集结果 "1E 2F 3E"(E=空 F=禁), 判定后追加 "T<目标>", 供 OLED 打印 */
const char *mode_get_mode2_slot_text(void);

#endif /* MODE_H */