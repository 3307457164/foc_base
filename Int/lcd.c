/**
 * @file    lcd.c
 * @brief   ST7735 160x80 TFT 液晶驱动实现
 *
 * @details 通过 SPI 发送命令/数据，支持 RGB565 像素绘制、
 *          矩形填充、6x8 / 8x16 ASCII 字模显示。
 *          上电初始化包含完整的帧速率、电源、Gamma 序列。
 */

#include "lcd.h"

/** @brief 屏幕宽度缓存 */
static uint16_t s_width = LCD_WIDTH;
/** @brief 屏幕高度缓存 */
static uint16_t s_height = LCD_HEIGHT;

/*==================== CubeMX 引脚映射宏 ====================*/
#define LCD_CS_LOW()    HAL_GPIO_WritePin(LCD_CS_GPIO_Port,  LCD_CS_Pin,  GPIO_PIN_RESET)
#define LCD_CS_HIGH()   HAL_GPIO_WritePin(LCD_CS_GPIO_Port,  LCD_CS_Pin,  GPIO_PIN_SET)
#define LCD_DC_LOW()    HAL_GPIO_WritePin(LCD_DC_GPIO_Port,  LCD_DC_Pin,  GPIO_PIN_RESET)
#define LCD_DC_HIGH()   HAL_GPIO_WritePin(LCD_DC_GPIO_Port,  LCD_DC_Pin,  GPIO_PIN_SET)
#define LCD_RST_LOW()   HAL_GPIO_WritePin(LCD_RST_GPIO_Port, LCD_RST_Pin, GPIO_PIN_RESET)
#define LCD_RST_HIGH()  HAL_GPIO_WritePin(LCD_RST_GPIO_Port, LCD_RST_Pin, GPIO_PIN_SET)

/*==================== 底层 SPI 收发 ====================*/

/**
 * @brief  发送 8 位命令字节
 * @param  cmd ST7735 命令码
 * @note   DC=0 表示命令模式，CS 自动包裹传输
 */
void lcd_write_cmd(uint8_t cmd)
{
    LCD_DC_LOW();
    LCD_CS_LOW();
    HAL_SPI_Transmit(&hspi3, &cmd, 1, HAL_MAX_DELAY);
    LCD_CS_HIGH();
}

/**
 * @brief  发送 8 位数据字节
 * @param  data 数据/参数值
 * @note   DC=1 表示数据模式
 */
void lcd_write_data(uint8_t data)
{
    LCD_DC_HIGH();
    LCD_CS_LOW();
    HAL_SPI_Transmit(&hspi3, &data, 1, HAL_MAX_DELAY);
    LCD_CS_HIGH();
}

/**
 * @brief  发送 16 位像素数据（RGB565）
 * @param  data 像素颜色值，高字节在前
 */
void lcd_write_data16(uint16_t data)
{
    uint8_t buf[2];
    buf[0] = data >> 8;
    buf[1] = data & 0xFF;
    LCD_DC_HIGH();
    LCD_CS_LOW();
    HAL_SPI_Transmit(&hspi3, buf, 2, HAL_MAX_DELAY);
    LCD_CS_HIGH();
}

/*==================== 初始化 ====================*/

/**
 * @brief  ST7735 完整上电初始化
 *
 * @details 流程依次为：
 *          - 硬件复位（RST 引脚脉冲）
 *          - 软件复位 + 退出睡眠模式
 *          - 帧速率控制（FRMCTR1-3）
 *          - 显示反转控制（INVCTR）
 *          - 电源与 VCOM 设置（PWCTR1-5、VMCTR1）
 *          - Gamma 校正表（GMCTRP1 / GMCTRN1）
 *          - 16-bit 色深（COLMOD=0x05）
 *          - 横屏映射（MADCTL=0x60）
 *          - 开启显示、清屏为黑色
 */
void lcd_init(void)
{
    /* ---- 硬件复位 ---- */
    LCD_RST_HIGH();
    HAL_Delay(10);
    LCD_RST_LOW();
    HAL_Delay(10);
    LCD_RST_HIGH();
    HAL_Delay(120);

    lcd_write_cmd(0x01);   /* SWRESET: 软件复位 */
    HAL_Delay(150);
    lcd_write_cmd(0x11);   /* SLPOUT: 退出睡眠模式 */
    HAL_Delay(120);

    /* ---- 帧速率控制 ---- */
    lcd_write_cmd(0xB1);   /* FRMCTR1: 正常模式 */
    lcd_write_data(0x01); lcd_write_data(0x2C); lcd_write_data(0x2D);
    lcd_write_cmd(0xB2);   /* FRMCTR2: 空闲模式 */
    lcd_write_data(0x01); lcd_write_data(0x2C); lcd_write_data(0x2D);
    lcd_write_cmd(0xB3);   /* FRMCTR3: 部分模式 */
    lcd_write_data(0x01); lcd_write_data(0x2C); lcd_write_data(0x2D);
    lcd_write_data(0x01); lcd_write_data(0x2C); lcd_write_data(0x2D);

    lcd_write_cmd(0xB4);   /* INVCTR: 反转控制 */
    lcd_write_data(0x07);

    /* ---- 电源控制 ---- */
    lcd_write_cmd(0xC0);   /* PWCTR1: GVDD 电平 */
    lcd_write_data(0xA2); lcd_write_data(0x02); lcd_write_data(0x84);
    lcd_write_cmd(0xC1);   /* PWCTR2: VGH/VGL 电平 */
    lcd_write_data(0xC5);
    lcd_write_cmd(0xC2);   /* PWCTR3: 运放电流（正常） */
    lcd_write_data(0x0A); lcd_write_data(0x00);
    lcd_write_cmd(0xC3);   /* PWCTR4: 运放电流（空闲） */
    lcd_write_data(0x8A); lcd_write_data(0x2A);
    lcd_write_cmd(0xC4);   /* PWCTR5: 运放电流（部分） */
    lcd_write_data(0x8A); lcd_write_data(0xEE);
    lcd_write_cmd(0xC5);   /* VMCTR1: VCOM 控制 */
    lcd_write_data(0x0E);

    /* ---- Gamma 校正（正极性） ---- */
    lcd_write_cmd(0xE0);
    lcd_write_data(0x0F); lcd_write_data(0x1A); lcd_write_data(0x0F);
    lcd_write_data(0x18); lcd_write_data(0x2F); lcd_write_data(0x28);
    lcd_write_data(0x20); lcd_write_data(0x22); lcd_write_data(0x1F);
    lcd_write_data(0x1B); lcd_write_data(0x23); lcd_write_data(0x37);
    lcd_write_data(0x00); lcd_write_data(0x07); lcd_write_data(0x02);
    lcd_write_data(0x10);

    /* ---- Gamma 校正（负极性） ---- */
    lcd_write_cmd(0xE1);
    lcd_write_data(0x0F); lcd_write_data(0x1B); lcd_write_data(0x0F);
    lcd_write_data(0x17); lcd_write_data(0x33); lcd_write_data(0x2C);
    lcd_write_data(0x29); lcd_write_data(0x2E); lcd_write_data(0x30);
    lcd_write_data(0x30); lcd_write_data(0x39); lcd_write_data(0x3F);
    lcd_write_data(0x00); lcd_write_data(0x07); lcd_write_data(0x03);
    lcd_write_data(0x10);

    lcd_write_cmd(0x3A);   /* COLMOD: 16-bit/pixel RGB565 */
    lcd_write_data(0x05);

    lcd_write_cmd(0x36);   /* MADCTL=0x60: MX+MV 横屏映射 */
    lcd_write_data(0xA8); //0xA8

    lcd_write_cmd(0x20);   /* INVOFF: 关闭颜色反转 20*/
    lcd_write_cmd(0x29);   /* DISPON: 开启显示 */
    HAL_Delay(100);

    lcd_clear(BLACK);
}

/*==================== 地址窗口 ====================*/

/**
 * @brief  设定 GRAM 写入窗口
 *
 * @param  x0  起始列（逻辑横屏 X 坐标）
 * @param  y0  起始行（逻辑横屏 Y 坐标）
 * @param  x1  结束列
 * @param  y1  结束行
 *
 * @details 内部自动叠加 LCD_COL_OFFSET / LCD_ROW_OFFSET 面板偏移量。
 *          先后写入 CASET(0x2A) 和 RASET(0x2B) 指令，
 *          最后发送 RAMWR(0x2C) 使后续 SPI 数据逐像素填入窗口区域。
 */
void lcd_set_addr_window(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1)
{
    uint16_t xs = x0 + LCD_COL_OFFSET;
    uint16_t xe = x1 + LCD_COL_OFFSET;
    uint16_t ys = y0 + LCD_ROW_OFFSET;
    uint16_t ye = y1 + LCD_ROW_OFFSET;

    lcd_write_cmd(0x2A);   /* CASET: 列地址 */
    lcd_write_data(xs >> 8); lcd_write_data(xs & 0xFF);
    lcd_write_data(xe >> 8); lcd_write_data(xe & 0xFF);

    lcd_write_cmd(0x2B);   /* RASET: 行地址 */
    lcd_write_data(ys >> 8); lcd_write_data(ys & 0xFF);
    lcd_write_data(ye >> 8); lcd_write_data(ye & 0xFF);

    lcd_write_cmd(0x2C);   /* RAMWR: 内存写入 */
}

/*==================== 绘图 ====================*/

/**
 * @brief  全屏填充单一颜色
 * @param  color RGB565 颜色值
 */
void lcd_clear(uint16_t color)
{
    uint32_t total = s_width * s_height;
    lcd_set_addr_window(0, 0, s_width - 1, s_height - 1);
    LCD_DC_HIGH();
    LCD_CS_LOW();
    for (uint32_t i = 0; i < total; i++) {
        uint8_t buf[2] = { color >> 8, color & 0xFF };
        HAL_SPI_Transmit(&hspi3, buf, 2, HAL_MAX_DELAY);
    }
    LCD_CS_HIGH();
}

/**
 * @brief  绘制单个像素
 * @param  x     横坐标，范围 [0, LCD_WIDTH - 1]
 * @param  y     纵坐标，范围 [0, LCD_HEIGHT - 1]
 * @param  color RGB565 颜色值
 * @note   超出屏幕范围自动忽略
 */
void lcd_draw_pixel(uint16_t x, uint16_t y, uint16_t color)
{
    if (x >= s_width || y >= s_height) return;
    lcd_set_addr_window(x, y, x, y);
    lcd_write_data16(color);
}

/**
 * @brief  矩形区域填充
 *
 * @param  x0    左上角横坐标
 * @param  y0    左上角纵坐标
 * @param  x1    右下角横坐标
 * @param  y1    右下角纵坐标
 * @param  color RGB565 填充颜色
 *
 * @note   自动处理坐标交换（x0 > x1 或 y0 > y1）和屏幕边界裁剪。
 */
void lcd_fill(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1, uint16_t color)
{
    if (x0 > x1) { uint16_t t = x0; x0 = x1; x1 = t; }
    if (y0 > y1) { uint16_t t = y0; y0 = y1; y1 = t; }
    if (x0 >= s_width || y0 >= s_height) return;
    if (x1 >= s_width)  x1 = s_width - 1;
    if (y1 >= s_height) y1 = s_height - 1;

    uint32_t count = (x1 - x0 + 1) * (y1 - y0 + 1);
    lcd_set_addr_window(x0, y0, x1, y1);
    LCD_DC_HIGH();
    LCD_CS_LOW();
    for (uint32_t i = 0; i < count; i++) {
        uint8_t buf[2] = { color >> 8, color & 0xFF };
        HAL_SPI_Transmit(&hspi3, buf, 2, HAL_MAX_DELAY);
    }
    LCD_CS_HIGH();
}

/*==================== 字符显示 ====================*/

/**
 * @brief  在指定位置显示一个 ASCII 字符
 *
 * @param  x     字符左上角横坐标
 * @param  y     字符左上角纵坐标
 * @param  ch    待显示字符，范围 32~126（不可打印字符显示为 '?'）
 * @param  color 前景色（RGB565）
 * @param  bg    背景色（RGB565）
 * @param  font  字体选择，见 Font_t 枚举
 *
 * @note   字模数据来自 font.h 中的 ascii_6x8 / ascii_8x16 数组。
 *         超出屏幕范围自动裁剪。
 */
void lcd_show_char(uint16_t x, uint16_t y, char ch, uint16_t color, uint16_t bg, Font_t font)
{
    if (x >= s_width || y >= s_height) return;
    if (ch < 32 || ch > 126) ch = '?';

    const uint8_t* font_data = NULL;
    uint8_t char_width = 0, char_height = 0;
    switch (font) {
        case FONT_6X8:  font_data = ascii_6x8[ch-32];  char_width = 6;  char_height = 8;  break;
        case FONT_8X16: font_data = ascii_8x16[ch-32]; char_width = 8;  char_height = 16; break;
        default: return;
    }

    if (x + char_width  > s_width)  x = s_width  - char_width;
    if (y + char_height > s_height) y = s_height - char_height;

    lcd_set_addr_window(x, y, x + char_width - 1, y + char_height - 1);
    LCD_DC_HIGH(); LCD_CS_LOW();
    for (uint8_t r = 0; r < char_height; r++) {
        uint8_t byte = font_data[r];
        for (uint8_t c = 0; c < char_width; c++) {
            uint16_t pixel = (byte & (0x80 >> c)) ? color : bg;
            uint8_t buf[2] = { pixel >> 8, pixel & 0xFF };
            HAL_SPI_Transmit(&hspi3, buf, 2, HAL_MAX_DELAY);
        }
    }
    LCD_CS_HIGH();
}

/**
 * @brief  显示字符串，超出宽度自动换行
 *
 * @param  x     起始横坐标
 * @param  y     起始纵坐标
 * @param  str   待显示字符串（以 '\0' 结尾）
 * @param  color 前景色（RGB565）
 * @param  bg    背景色（RGB565）
 * @param  font  字体选择
 *
 * @note   超出 LCD_WIDTH 自动换到下一行；超出屏幕底部截断不显示。
 */
void lcd_show_string(uint16_t x, uint16_t y, const char* str, uint16_t color, uint16_t bg, Font_t font)
{
    uint8_t char_w = (font == FONT_6X8) ? 6 : 8;
    uint8_t char_h = (font == FONT_6X8) ? 8 : 16;
    while (*str) {
        if (x + char_w > s_width) { x = 0; y += char_h; if (y + char_h > s_height) break; }
        lcd_show_char(x, y, *str, color, bg, font);
        x += char_w; str++;
    }
}

void lcd_test(void)
{
    lcd_clear(BLACK);
    HAL_Delay(300);

    /* 纯色测试 */
    lcd_clear(RED);    HAL_Delay(500);
    lcd_clear(GREEN);  HAL_Delay(500);
    lcd_clear(BLUE);   HAL_Delay(500);
    lcd_clear(BLACK);

    /* 四角画点：确认边界 */
    lcd_draw_pixel(0,   0,   WHITE);
    lcd_draw_pixel(159, 0,   WHITE);
    lcd_draw_pixel(0,   79,  WHITE);
    lcd_draw_pixel(159, 79,  WHITE);

    /* 边框 */
    lcd_fill(0, 0, 159, 1, RED);     // 上
    lcd_fill(0, 78, 159, 79, BLUE);  // 下
    lcd_fill(0, 0, 1, 79, GREEN);    // 左
    lcd_fill(158, 0, 159, 79, YELLOW); // 右

    /* 文字 */
    lcd_show_string(5, 20, "LCD OK", WHITE, BLACK, FONT_8X16);
    lcd_show_string(5, 40, "160x80", CYAN, BLACK, FONT_6X8);

    HAL_Delay(2000);
}
