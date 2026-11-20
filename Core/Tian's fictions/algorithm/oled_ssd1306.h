#ifndef __OLED_SSD1306_H
#define __OLED_SSD1306_H

/*
 * SSD1306 OLED 显示协议层（芯片无关）
 *
 * 与原 TI 版 oled_hardware_i2c 的唯一区别：
 *   - 所有硬件访问(寄存器收发)被抽象成 1 个字节发送回调
 *   - 延时被抽象成 1 个回调
 *   - SDA 解锁等硬件时序由驱动层在回调内部实现
 * 芯片/引脚变更时仅需重写回调，本文件与协议逻辑零改动。
 */

#include <stdint.h>

#define OLED_CMD  0  /* 写命令 */
#define OLED_DATA 1  /* 写数据 */

/* 字节发送回调：dat=待发送字节，mode=OLED_CMD/OLED_DATA */
typedef void (*oled_tx_byte_fn)(uint8_t dat, uint8_t mode);
/* 延时回调：ms=毫秒 */
typedef void (*oled_delay_ms_fn)(uint32_t ms);

/* 运行期绑定硬件接缝（驱动层实现） */
void oled_bind_tx_byte(oled_tx_byte_fn tx);
void oled_bind_delay_ms(oled_delay_ms_fn delay);

/* 反显：0正常 1反色 */
void OLED_ColorTurn(uint8_t i);
/* 屏幕旋转：0正常 1旋转180 */
void OLED_DisplayTurn(uint8_t i);
/* 发送一个字节(带命令/数据前缀)，由内部回调完成 */
void OLED_WR_Byte(uint8_t dat, uint8_t mode);
/* 坐标设置 */
void OLED_Set_Pos(uint8_t x, uint8_t y);
/* 开/关显示 */
void OLED_Display_On(void);
void OLED_Display_Off(void);
/* 清屏 */
void OLED_Clear(void);
/* 显示字符 / 字符串 / 数字 / 汉字 / 图片 */
void OLED_ShowChar(uint8_t x, uint8_t y, uint8_t chr, uint8_t sizey);
void OLED_ShowString(uint8_t x, uint8_t y, uint8_t *chr, uint8_t sizey);
void OLED_ShowNum(uint8_t x, uint8_t y, uint32_t num, uint8_t len, uint8_t sizey);
void OLED_ShowChinese(uint8_t x, uint8_t y, uint8_t no, uint8_t sizey);
void OLED_DrawBMP(uint8_t x, uint8_t y, uint8_t sizex, uint8_t sizey, uint8_t BMP[]);
/* 初始化 SSD1306 */
void OLED_Init(void);

/* m^n 幂函数（供显示数字使用） */
uint32_t oled_pow(uint8_t m, uint8_t n);

#endif /* __OLED_SSD1306_H */