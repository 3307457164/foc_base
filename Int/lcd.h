/**
 * @file    lcd.h
 * @brief   ST7735 160x80 TFT 液晶驱动头文件
 *
 * @details 基于 STM32 HAL + SPI 的 ST7735 驱动。
 *          物理竖屏 80x160，通过 MADCTL=0x60 映射为逻辑横屏 160x80。
 *          支持 RGB565 颜色、8x16 / 6x8 ASCII 字模、画点、矩形填充。
 */

#ifndef __LCD_H
#define __LCD_H

#include "main.h"
#include "font.h"
#include <stdint.h>
#include <string.h>

/** @brief 屏幕逻辑宽度（横屏方向） */
#define LCD_WIDTH   160
/** @brief 屏幕逻辑高度（横屏方向） */
#define LCD_HEIGHT  80

/** @brief GRAM 列偏移，用于对齐物理像素 */
#define LCD_COL_OFFSET  0
/** @brief GRAM 行偏移，用于对齐物理像素 */
#define LCD_ROW_OFFSET  24

/** @name RGB565 预定义颜色 */
/** @{ */
#define WHITE           0xFFFF  /**< 白色 */
#define BLACK           0x0000  /**< 黑色 */
#define RED             0xF800  /**< 红色 */
#define GREEN           0x07E0  /**< 绿色 */
#define BLUE            0x001F  /**< 蓝色 */
#define YELLOW          0xFFE0  /**< 黄色 */
#define CYAN            0x07FF  /**< 青色 */
#define MAGENTA         0xF81F  /**< 品红 */
/** @} */

/**
 * @brief 字体类型枚举
 */
typedef enum {
    FONT_6X8 = 0,   /**< 6x8 像素 ASCII 字体 */
    FONT_8X16,      /**< 8x16 像素 ASCII 字体 */
} Font_t;

/** @brief CubeMX 生成的 SPI1 句柄 */
extern SPI_HandleTypeDef hspi3;

/*==================== 基础操作 ====================*/
void lcd_init(void);
void lcd_write_cmd(uint8_t cmd);
void lcd_write_data(uint8_t data);
void lcd_write_data16(uint16_t data);
void lcd_set_addr_window(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1);

/*==================== 绘图 ====================*/
void lcd_fill(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1, uint16_t color);
void lcd_draw_pixel(uint16_t x, uint16_t y, uint16_t color);
void lcd_clear(uint16_t color);

/*==================== 文字显示 ====================*/
void lcd_show_char(uint16_t x, uint16_t y, char ch, uint16_t color, uint16_t bg, Font_t font);
void lcd_show_string(uint16_t x, uint16_t y, const char* str, uint16_t color, uint16_t bg, Font_t font);

void lcd_test(void);
#endif
