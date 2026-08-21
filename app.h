#pragma once

#include "main.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#define ST7735_WIDTH  128
#define ST7735_HEIGHT 160
#define GRID_W        16
#define GRID_H        10
#define CELL_SIZE     6
#define OFFSET_X      6
#define OFFSET_Y      18
#define ST7735_MADCTL_VALUE 0xC0U

#define ST7735_SCL_Pin GPIO_PIN_15
#define ST7735_SDA_Pin GPIO_PIN_13
#define ST7735_RST_Pin GPIO_PIN_12
#define ST7735_DC_Pin  GPIO_PIN_14
#define ST7735_CS_Pin  GPIO_PIN_5
#define ST7735_BLK_Pin GPIO_PIN_1
#define BUZZER_Pin     GPIO_PIN_7

#define BTN_UP_Pin    GPIO_PIN_4
#define BTN_DOWN_Pin  GPIO_PIN_5
#define BTN_LEFT_Pin  GPIO_PIN_6
#define BTN_RIGHT_Pin GPIO_PIN_7

#define ST7735_SCL_GPIO_Port GPIOB
#define ST7735_SDA_GPIO_Port GPIOB
#define ST7735_RST_GPIO_Port GPIOB
#define ST7735_DC_GPIO_Port  GPIOB
#define ST7735_CS_GPIO_Port  GPIOC
#define ST7735_BLK_GPIO_Port GPIOB
#define BUZZER_GPIO_Port     GPIOB

#define BTN_UP_GPIO_Port    GPIOE
#define BTN_DOWN_GPIO_Port  GPIOE
#define BTN_LEFT_GPIO_Port  GPIOE
#define BTN_RIGHT_GPIO_Port GPIOE

/* Micro-USB (USB OTG FS) 引脚, 依据原理图 "STM32-USB Slave接口":
 *   USB_DM -> PA11  (经 0R 电阻 R2 到 D-)
 *   USB_DP -> PA12  (经 0R 电阻 R3 到 D+)
 *   VBUS   -> 5V, 经磁珠 L1 (500mA)
 * 如需使用 USB 设备功能 (MSC/CDC), 需启用 HAL_PCD_MODULE 并添加 USB 协议栈。 */
#define USB_DM_Pin      GPIO_PIN_11
#define USB_DP_Pin      GPIO_PIN_12
#define USB_GPIO_Port   GPIOA

#define BEEP_KEY_FREQ      900U
#define BEEP_COLLECT_FREQ  1200U
#define BEEP_GAME_FREQ     220U
#define BEEP_START_FREQ    660U

#define RGB565(r, g, b) ((uint16_t)(((r & 0xF8U) << 8U) | ((g & 0xFCU) << 3U) | ((b & 0xF8U) >> 3U)))
#define BLACK RGB565(0U, 0U, 0U)
#define WHITE RGB565(255U, 255U, 255U)
#define RED   RGB565(255U, 0U, 0U)
#define GREEN RGB565(0U, 255U, 0U)
#define BLUE  RGB565(0U, 0U, 255U)
#define YELLOW RGB565(255U, 255U, 0U)
#define GRAY  RGB565(128U, 128U, 128U)

void user_main(void);
