#include "oled_ssd1306.h"
#include "oled_font.h"

#include <stddef.h>   /* NULL */

/*
 * SSD1306 OLED 显示协议层实现（芯片无关版）
 *
 * 移植自 TI 版本，仅替换 3 处硬件依赖：
 *   1. OLED_WR_Byte 内部 I2C 收发   ->  oled_tx_byte 回调
 *   2. delay_ms 延时                 ->  oled_delay_ms 回调
 *   3. 初始化时的 SDA 解锁检测       ->  由回调内部处理（含 I2C 总线卡死解锁）
 * 其余 SSD1306 命令序列与显示函数逻辑一字未改。
 */

/* 硬件接缝回调（驱动层负责绑定） */
static oled_tx_byte_fn  g_tx_byte = NULL;
static oled_delay_ms_fn g_delay   = NULL;

void oled_bind_tx_byte(oled_tx_byte_fn tx)
{
    g_tx_byte = tx;
}

void oled_bind_delay_ms(oled_delay_ms_fn delay)
{
    g_delay = delay;
}

/* 发送一个字节。mode: 0命令, 1数据。未绑定时静默丢弃。 */
void OLED_WR_Byte(uint8_t dat, uint8_t mode)
{
    if (g_tx_byte) g_tx_byte(dat, mode);
}

/* 延时。未绑定时静默返回。 */
void delay_ms(uint32_t ms)
{
    if (g_delay) g_delay(ms);
}

/* 反显函数 */
void OLED_ColorTurn(uint8_t i)
{
    if (i == 0)
    {
        OLED_WR_Byte(0xA6, OLED_CMD); /* 正常显示 */
    }
    if (i == 1)
    {
        OLED_WR_Byte(0xA7, OLED_CMD); /* 反色显示 */
    }
}

/* 屏幕旋转180度 */
void OLED_DisplayTurn(uint8_t i)
{
    if (i == 0)
    {
        OLED_WR_Byte(0xC8, OLED_CMD); /* 正常显示 */
        OLED_WR_Byte(0xA1, OLED_CMD);
    }
    if (i == 1)
    {
        OLED_WR_Byte(0xC0, OLED_CMD); /* 反转显示 */
        OLED_WR_Byte(0xA0, OLED_CMD);
    }
}

/* 坐标设置 */
void OLED_Set_Pos(uint8_t x, uint8_t y)
{
    OLED_WR_Byte(0xb0 + y, OLED_CMD);
    OLED_WR_Byte(((x & 0xf0) >> 4) | 0x10, OLED_CMD);
    OLED_WR_Byte((x & 0x0f), OLED_CMD);
}

/* 开启OLED显示 */
void OLED_Display_On(void)
{
    OLED_WR_Byte(0x8D, OLED_CMD); /* SET DCDC命令 */
    OLED_WR_Byte(0x14, OLED_CMD); /* DCDC ON */
    OLED_WR_Byte(0xAF, OLED_CMD); /* DISPLAY ON */
}

/* 关闭OLED显示 */
void OLED_Display_Off(void)
{
    OLED_WR_Byte(0x8D, OLED_CMD); /* SET DCDC命令 */
    OLED_WR_Byte(0x10, OLED_CMD); /* DCDC OFF */
    OLED_WR_Byte(0xAE, OLED_CMD); /* DISPLAY OFF */
}

/* 清屏函数，清完屏整个屏幕是黑色的 */
void OLED_Clear(void)
{
    uint8_t i, n;
    for (i = 0; i < 8; i++)
    {
        OLED_WR_Byte(0xb0 + i, OLED_CMD); /* 设置页地址(0~7) */
        OLED_WR_Byte(0x00, OLED_CMD);     /* 设置显示位置—列低地址 */
        OLED_WR_Byte(0x10, OLED_CMD);     /* 设置显示位置—列高地址 */
        for (n = 0; n < 128; n++) OLED_WR_Byte(0, OLED_DATA);
    }
}

/* 在指定位置显示一个字符
 * x:0~127 y:0~63 sizey:字体大小(6x8 或 8x16) */
void OLED_ShowChar(uint8_t x, uint8_t y, uint8_t chr, uint8_t sizey)
{
    uint8_t c = 0, sizex = sizey / 2;
    uint16_t i = 0, size1;
    if (sizey == 8) size1 = 6;
    else size1 = (sizey / 8 + ((sizey % 8) ? 1 : 0)) * (sizey / 2);
    c = chr - ' '; /* 得到偏移后的值 */
    OLED_Set_Pos(x, y);
    for (i = 0; i < size1; i++)
    {
        if (i % sizex == 0 && sizey != 8) OLED_Set_Pos(x, y++);
        if (sizey == 8) OLED_WR_Byte(asc2_0806[c][i], OLED_DATA);      /* 6x8字号 */
        else if (sizey == 16) OLED_WR_Byte(asc2_1608[c][i], OLED_DATA); /* 8x16字号 */
        else return;
    }
}

/* m^n 函数 */
uint32_t oled_pow(uint8_t m, uint8_t n)
{
    uint32_t result = 1;
    while (n--) result *= m;
    return result;
}

/* 显示数字
 * x,y:起点 num:数字 len:位数 sizey:字体大小 */
void OLED_ShowNum(uint8_t x, uint8_t y, uint32_t num, uint8_t len, uint8_t sizey)
{
    uint8_t t, temp, m = 0;
    uint8_t enshow = 0;
    if (sizey == 8) m = 2;
    for (t = 0; t < len; t++)
    {
        temp = (num / oled_pow(10, len - t - 1)) % 10;
        if (enshow == 0 && t < (len - 1))
        {
            if (temp == 0)
            {
                OLED_ShowChar(x + (sizey / 2 + m) * t, y, ' ', sizey);
                continue;
            }
            else enshow = 1;
        }
        OLED_ShowChar(x + (sizey / 2 + m) * t, y, temp + '0', sizey);
    }
}

/* 显示一个字符串 */
void OLED_ShowString(uint8_t x, uint8_t y, uint8_t *chr, uint8_t sizey)
{
    uint8_t j = 0;
    while (chr[j] != '\0')
    {
        OLED_ShowChar(x, y, chr[j++], sizey);
        if (sizey == 8) x += 6;
        else x += sizey / 2;
    }
}

/* 显示汉字 no:字库索引 */
void OLED_ShowChinese(uint8_t x, uint8_t y, uint8_t no, uint8_t sizey)
{
    uint16_t i, size1 = (sizey / 8 + ((sizey % 8) ? 1 : 0)) * sizey;
    for (i = 0; i < size1; i++)
    {
        if (i % sizey == 0) OLED_Set_Pos(x, y++);
        if (sizey == 16) OLED_WR_Byte(Hzk[no][i], OLED_DATA); /* 16x16字号 */
        else return;
    }
}

/* 显示图片
 * x,y:坐标 sizex,sizey:图片长宽 BMP:图片数据 */
void OLED_DrawBMP(uint8_t x, uint8_t y, uint8_t sizex, uint8_t sizey, uint8_t BMP[])
{
    uint16_t j = 0;
    uint8_t i, m;
    sizey = sizey / 8 + ((sizey % 8) ? 1 : 0);
    for (i = 0; i < sizey; i++)
    {
        OLED_Set_Pos(x, i + y);
        for (m = 0; m < sizex; m++)
        {
            OLED_WR_Byte(BMP[j++], OLED_DATA);
        }
    }
}

/* 初始化 SSD1306 */
void OLED_Init(void)
{
    delay_ms(200);

    OLED_WR_Byte(0xAE, OLED_CMD); /* turn off oled panel */
    OLED_WR_Byte(0x00, OLED_CMD); /* set low column address */
    OLED_WR_Byte(0x10, OLED_CMD); /* set high column address */
    OLED_WR_Byte(0x40, OLED_CMD); /* set start line address */
    OLED_WR_Byte(0x81, OLED_CMD); /* set contrast control register */
    OLED_WR_Byte(0xCF, OLED_CMD); /* set SEG output current brightness */
    OLED_WR_Byte(0xA1, OLED_CMD); /* set SEG/Column Mapping */
    OLED_WR_Byte(0xC8, OLED_CMD); /* set COM/Row Scan Direction */
    OLED_WR_Byte(0xA6, OLED_CMD); /* set normal display */
    OLED_WR_Byte(0xA8, OLED_CMD); /* set multiplex ratio(1 to 64) */
    OLED_WR_Byte(0x3f, OLED_CMD); /* 1/64 duty */
    OLED_WR_Byte(0xD3, OLED_CMD); /* set display offset */
    OLED_WR_Byte(0x00, OLED_CMD); /* not offset */
    OLED_WR_Byte(0xd5, OLED_CMD); /* set display clock divide ratio */
    OLED_WR_Byte(0x80, OLED_CMD); /* set divide ratio, 100 Frames/Sec */
    OLED_WR_Byte(0xD9, OLED_CMD); /* set pre-charge period */
    OLED_WR_Byte(0xF1, OLED_CMD); /* set pre-charge as 15 clocks */
    OLED_WR_Byte(0xDA, OLED_CMD); /* set com pins hardware configuration */
    OLED_WR_Byte(0x12, OLED_CMD);
    OLED_WR_Byte(0xDB, OLED_CMD); /* set vcomh */
    OLED_WR_Byte(0x40, OLED_CMD); /* set VCOM deselect level */
    OLED_WR_Byte(0x20, OLED_CMD); /* set page addressing mode */
    OLED_WR_Byte(0x02, OLED_CMD);
    OLED_WR_Byte(0x8D, OLED_CMD); /* set charge pump enable/disable */
    OLED_WR_Byte(0x14, OLED_CMD); /* set enable */
    OLED_WR_Byte(0xA4, OLED_CMD); /* disable entire display on */
    OLED_WR_Byte(0xA6, OLED_CMD); /* disable inverse display on */
    OLED_Clear();
    OLED_WR_Byte(0xAF, OLED_CMD); /* display ON */
}