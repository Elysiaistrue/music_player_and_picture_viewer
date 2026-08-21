#include "app.h"
#include "sd_card.h"
#include "fatfs.h"
#include "jpeg.h"
#include "bmp.h"
#include "wav_player.h"
#include "mp3_player.h"
#include "flac_player.h"
#include "font16.h"

static uint16_t g_frame[ST7735_HEIGHT][ST7735_WIDTH];
static uint32_t g_rand_state = 0x13579BDFU;

/* 16x16 字库点阵文件 (SD 卡根目录 FONT16.BIN) */
static FAT_FILE g_font_file;
static bool     g_font_ready = false;

/* 字库点阵 FIFO 缓存: 避免每次渲染都从 SD 跳读 (fat_seek 回退遍历簇链慢) */
#define FONT_CACHE_N 64
static int      g_font_cache_idx[FONT_CACHE_N];   /* 字符索引, -1=空 */
static uint8_t  g_font_cache_data[FONT_CACHE_N][32];
static int      g_font_cache_next = 0;

typedef struct {
    int x;
    int y;
} Point;

static Point snake[64];
static int snake_len = 0;
static int dir_x = 1;
static int dir_y = 0;
static Point fruit = {0, 0};
static bool game_over = false;
static int score = 0;

/* 贪吃蛇按键边沿检测状态: 文件级静态, 开局时用当前电平重新种子化,
   避免上一局残留的按键被当作新按下 (吞掉首次输入)。 */
static bool snake_up_last = false;
static bool snake_down_last = false;
static bool snake_left_last = false;
static bool snake_right_last = false;

/* ---------------------------------------------------------------------------
 * Multi-game launcher: game registry + per-game difficulty
 * ------------------------------------------------------------------------ */
typedef enum {
    GAME_SNAKE,
    GAME_TETRIS,
    GAME_BREAKOUT,
    GAME_COUNT
} GameId;

#define MENU_ITEM_COUNT (GAME_COUNT + 4)   /* +4: SD test + photo + music + key test */

static const char *const g_menu_names[MENU_ITEM_COUNT] = {
    "贪吃蛇",
    "俄罗斯方块",
    "打砖块",
    "SD卡测试",
    "相册",
    "音乐",
    "按键测试"
};

static int g_sel_item = 0;
static int g_level[GAME_COUNT] = {2, 2, 2};   /* 1 = slow, 2 = normal, 3 = fast */

static void gpio_write(GPIO_TypeDef *gpio, uint16_t pin, GPIO_PinState value)
{
    /* pin is a GPIO_PIN_x mask (e.g. GPIO_PIN_15 = 0x8000), which maps
       directly onto the BSRR set/clear bit positions. */
    if (value == GPIO_PIN_SET) {
        gpio->BSRR = (uint32_t)pin;
    } else {
        gpio->BSRR = ((uint32_t)pin << 16U);
    }
}

static void delay_us(uint32_t us)
{
    if (us == 0U) {
        return;
    }

    /* Use the DWT cycle counter, which does NOT touch SysTick,
       so HAL_Delay / HAL_GetTick keep working correctly. */
    uint32_t start = DWT->CYCCNT;
    uint32_t ticks = us * (SystemCoreClock / 1000000UL);
    while ((DWT->CYCCNT - start) < ticks) {
    }
}

static void delay_ms(uint32_t ms)
{
    HAL_Delay(ms);
}

static void buzzer_beep(uint32_t frequency_hz, uint32_t duration_ms)
{
    if (frequency_hz == 0U) {
        delay_ms(duration_ms);
        return;
    }

    uint32_t half_period_us = 500000U / frequency_hz;
    uint32_t total_ticks = (duration_ms * 1000U) / (half_period_us * 2U);
    for (uint32_t i = 0U; i < total_ticks; ++i) {
        gpio_write(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_SET);
        delay_us(half_period_us);
        gpio_write(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_RESET);
        delay_us(half_period_us);
    }
    gpio_write(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_RESET);
}

static void buzzer_start_game(void)
{
    buzzer_beep(BEEP_START_FREQ, 50U);
    delay_ms(20U);
    buzzer_beep(BEEP_START_FREQ + 220U, 45U);
}

static void buzzer_key_click(void)
{
    buzzer_beep(BEEP_KEY_FREQ, 25U);
}

static void buzzer_collect(void)
{
    buzzer_beep(BEEP_COLLECT_FREQ, 40U);
    delay_ms(10U);
    buzzer_beep(BEEP_COLLECT_FREQ + 300U, 30U);
}

static void buzzer_game_over(void)
{
    buzzer_beep(BEEP_GAME_FREQ, 90U);
    delay_ms(20U);
    buzzer_beep(BEEP_GAME_FREQ - 50U, 110U);
}

/* ------------------------------------------------------------------ */
/* 氛围灯: PA1-8, PD4-15, PE0-3, 每 4 个为一列 (共 6 列 x 4 = 24 灯)   */
/* ------------------------------------------------------------------ */
#define AMBIENT_LED_N 24
#define AMBIENT_LED_PORT(g, p)  { (GPIO_TypeDef *)g, (uint16_t)p }

typedef struct {
    GPIO_TypeDef *port;
    uint16_t      pin;
} AMBIENT_LED;

static const AMBIENT_LED g_leds[AMBIENT_LED_N] = {
    /* 列1: PA1-4 */
    AMBIENT_LED_PORT(GPIOA, GPIO_PIN_1), AMBIENT_LED_PORT(GPIOA, GPIO_PIN_2),
    AMBIENT_LED_PORT(GPIOA, GPIO_PIN_3), AMBIENT_LED_PORT(GPIOA, GPIO_PIN_4),
    /* 列2: PA5-8 */
    AMBIENT_LED_PORT(GPIOA, GPIO_PIN_5), AMBIENT_LED_PORT(GPIOA, GPIO_PIN_6),
    AMBIENT_LED_PORT(GPIOA, GPIO_PIN_7), AMBIENT_LED_PORT(GPIOA, GPIO_PIN_8),
    /* 列3: PD4-7 */
    AMBIENT_LED_PORT(GPIOD, GPIO_PIN_4), AMBIENT_LED_PORT(GPIOD, GPIO_PIN_5),
    AMBIENT_LED_PORT(GPIOD, GPIO_PIN_6), AMBIENT_LED_PORT(GPIOD, GPIO_PIN_7),
    /* 列4: PD8-11 */
    AMBIENT_LED_PORT(GPIOD, GPIO_PIN_8), AMBIENT_LED_PORT(GPIOD, GPIO_PIN_9),
    AMBIENT_LED_PORT(GPIOD, GPIO_PIN_10), AMBIENT_LED_PORT(GPIOD, GPIO_PIN_11),
    /* 列5: PD12-15 */
    AMBIENT_LED_PORT(GPIOD, GPIO_PIN_12), AMBIENT_LED_PORT(GPIOD, GPIO_PIN_13),
    AMBIENT_LED_PORT(GPIOD, GPIO_PIN_14), AMBIENT_LED_PORT(GPIOD, GPIO_PIN_15),
    /* 列6: PE0-3 */
    AMBIENT_LED_PORT(GPIOE, GPIO_PIN_0), AMBIENT_LED_PORT(GPIOE, GPIO_PIN_1),
    AMBIENT_LED_PORT(GPIOE, GPIO_PIN_2), AMBIENT_LED_PORT(GPIOE, GPIO_PIN_3),
};

static int g_ambient_count = 0;   /* 当前亮的灯数 0-24 */

static void ambient_init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();   /* 氛围灯含 PE0-3, 自身使能时钟不依赖调用顺序 */

    GPIO_InitTypeDef gpio = {0};
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;

    gpio.Pin = GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 | GPIO_PIN_4 |
               GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7 | GPIO_PIN_8;
    HAL_GPIO_Init(GPIOA, &gpio);

    gpio.Pin = GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7 |
               GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10 | GPIO_PIN_11 |
               GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15;
    HAL_GPIO_Init(GPIOD, &gpio);

    gpio.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3;
    HAL_GPIO_Init(GPIOE, &gpio);

    g_ambient_count = 0;
    for (int i = 0; i < AMBIENT_LED_N; ++i) {
        gpio_write(g_leds[i].port, g_leds[i].pin, GPIO_PIN_SET);   /* 低电平点亮: 灭=高 */
    }
}

/* 音乐电平回调: peak 0-255, 平滑后点亮前 N 个灯 (LED 低电平触发) */
static void ambient_update(int peak)
{
    int target = (peak * AMBIENT_LED_N) / 256;
    if (target > AMBIENT_LED_N) target = AMBIENT_LED_N;

    /* 上升快, 回落慢 (峰值保持) */
    if (target > g_ambient_count) {
        g_ambient_count = target;
    } else if (g_ambient_count > 0) {
        g_ambient_count--;
    }

    for (int i = 0; i < AMBIENT_LED_N; ++i) {
        /* 低电平点亮: 亮=RESET, 灭=SET */
        gpio_write(g_leds[i].port, g_leds[i].pin,
                   (i < g_ambient_count) ? GPIO_PIN_RESET : GPIO_PIN_SET);
    }
}

static void joy_init(void);   /* 摇杆初始化 (实现见下) */

static void board_init(void)
{
    /* Enable the DWT cycle counter used by delay_us().
       Must not be disabled or reconfigured afterwards. */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    DWT->CYCCNT = 0U;

    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();

    GPIO_InitTypeDef gpio_init = {0};

    /* ST7735 control lines + buzzer: push-pull outputs */
    gpio_init.Pin = ST7735_SCL_Pin | ST7735_SDA_Pin | ST7735_RST_Pin |
                    ST7735_DC_Pin | ST7735_BLK_Pin | BUZZER_Pin;
    gpio_init.Mode = GPIO_MODE_OUTPUT_PP;
    gpio_init.Pull = GPIO_NOPULL;
    gpio_init.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    HAL_GPIO_Init(GPIOB, &gpio_init);

    /* ST7735 CS: push-pull output */
    gpio_init.Pin = ST7735_CS_Pin;
    HAL_GPIO_Init(GPIOC, &gpio_init);

    /* Direction keys: inputs with pull-up (active low) */
    gpio_init.Pin = BTN_UP_Pin | BTN_DOWN_Pin | BTN_LEFT_Pin | BTN_RIGHT_Pin;
    gpio_init.Mode = GPIO_MODE_INPUT;
    gpio_init.Pull = GPIO_PULLUP;
    gpio_init.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOE, &gpio_init);

    joy_init();   /* 摇杆: ADC(PC0/PC1) + 按键(PE8) */

    gpio_write(GPIOC, ST7735_CS_Pin, GPIO_PIN_SET);
    gpio_write(GPIOB, ST7735_SCL_Pin, GPIO_PIN_RESET);
    gpio_write(GPIOB, ST7735_SDA_Pin, GPIO_PIN_RESET);
    gpio_write(GPIOB, ST7735_RST_Pin, GPIO_PIN_SET);
    gpio_write(GPIOB, ST7735_BLK_Pin, GPIO_PIN_SET);
    gpio_write(GPIOB, ST7735_DC_Pin, GPIO_PIN_RESET);
    gpio_write(GPIOB, BUZZER_Pin, GPIO_PIN_RESET);

    ambient_init();   /* 氛围灯: PA1-8/PD4-15/PE0-3 */
}

static void st7735_scl_hold(void)
{
    __NOP(); __NOP();   /* SCL 高电平最小保持 (软件 SPI 提速) */
}

/* 发送一个字节 (假设 CS 已拉低, 不切换 CS), 用于批量推屏 */
static void st7735_write_byte_nocs(uint8_t value)
{
    for (uint8_t bit = 0U; bit < 8U; ++bit) {
        gpio_write(GPIOB, ST7735_SCL_Pin, GPIO_PIN_RESET);
        gpio_write(GPIOB, ST7735_SDA_Pin, ((value & 0x80U) != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
        gpio_write(GPIOB, ST7735_SCL_Pin, GPIO_PIN_SET);
        st7735_scl_hold();
        value <<= 1U;
    }
    gpio_write(GPIOB, ST7735_SCL_Pin, GPIO_PIN_RESET);
}

static void st7735_write_byte(uint8_t value)
{
    gpio_write(GPIOC, ST7735_CS_Pin, GPIO_PIN_RESET);
    st7735_write_byte_nocs(value);
    gpio_write(GPIOC, ST7735_CS_Pin, GPIO_PIN_SET);
}

static void st7735_write_cmd(uint8_t cmd)
{
    gpio_write(GPIOC, ST7735_CS_Pin, GPIO_PIN_RESET);
    gpio_write(GPIOB, ST7735_DC_Pin, GPIO_PIN_RESET);
    st7735_write_byte(cmd);
    gpio_write(GPIOC, ST7735_CS_Pin, GPIO_PIN_SET);
}

static void st7735_write_data(uint8_t data)
{
    gpio_write(GPIOC, ST7735_CS_Pin, GPIO_PIN_RESET);
    gpio_write(GPIOB, ST7735_DC_Pin, GPIO_PIN_SET);
    st7735_write_byte(data);
    gpio_write(GPIOC, ST7735_CS_Pin, GPIO_PIN_SET);
}

static void st7735_reset(void)
{
    gpio_write(GPIOB, ST7735_RST_Pin, GPIO_PIN_RESET);
    delay_ms(20U);
    gpio_write(GPIOB, ST7735_RST_Pin, GPIO_PIN_SET);
    delay_ms(20U);
}

static void st7735_set_window(uint8_t x0, uint8_t y0, uint8_t x1, uint8_t y1)
{
    st7735_write_cmd(0x2AU);
    st7735_write_data(0x00U);
    st7735_write_data(x0);
    st7735_write_data(0x00U);
    st7735_write_data(x1);

    st7735_write_cmd(0x2BU);
    st7735_write_data(0x00U);
    st7735_write_data(y0);
    st7735_write_data(0x00U);
    st7735_write_data(y1);

    st7735_write_cmd(0x2CU);
}

static void st7735_clear(uint16_t color)
{
    for (uint16_t y = 0U; y < ST7735_HEIGHT; ++y) {
        for (uint16_t x = 0U; x < ST7735_WIDTH; ++x) {
            g_frame[y][x] = color;
        }
    }
}

static void st7735_push_region(uint8_t x0, uint8_t y0, uint8_t x1, uint8_t y1)
{
    st7735_set_window(x0, y0, x1, y1);
    /* 批量: CS 保持低, 连续发数据字节, 消除每像素 CS 切换 */
    gpio_write(GPIOC, ST7735_CS_Pin, GPIO_PIN_RESET);
    gpio_write(GPIOB, ST7735_DC_Pin, GPIO_PIN_SET);
    for (uint16_t y = (uint16_t)y0; y <= (uint16_t)y1; ++y) {
        for (uint16_t x = (uint16_t)x0; x <= (uint16_t)x1; ++x) {
            uint16_t c = g_frame[y][x];
            st7735_write_byte_nocs((uint8_t)(c >> 8U));
            st7735_write_byte_nocs((uint8_t)(c & 0xFFU));
        }
    }
    gpio_write(GPIOC, ST7735_CS_Pin, GPIO_PIN_SET);
}

static void st7735_push_buffer(void)
{
    st7735_set_window(0U, 0U, ST7735_WIDTH - 1U, ST7735_HEIGHT - 1U);
    gpio_write(GPIOC, ST7735_CS_Pin, GPIO_PIN_RESET);
    gpio_write(GPIOB, ST7735_DC_Pin, GPIO_PIN_SET);
    for (uint16_t y = 0U; y < ST7735_HEIGHT; ++y) {
        for (uint16_t x = 0U; x < ST7735_WIDTH; ++x) {
            uint16_t c = g_frame[y][x];
            st7735_write_byte_nocs((uint8_t)(c >> 8U));
            st7735_write_byte_nocs((uint8_t)(c & 0xFFU));
        }
    }
    gpio_write(GPIOC, ST7735_CS_Pin, GPIO_PIN_SET);
}

static void st7735_set_pixel(int x, int y, uint16_t color)
{
    if ((x < 0) || (y < 0) || (x >= ST7735_WIDTH) || (y >= ST7735_HEIGHT)) {
        return;
    }
    g_frame[y][x] = color;
}

static void st7735_draw_rect(int x, int y, int w, int h, uint16_t color)
{
    for (int yy = y; yy < y + h; ++yy) {
        for (int xx = x; xx < x + w; ++xx) {
            if ((xx >= 0) && (xx < ST7735_WIDTH) && (yy >= 0) && (yy < ST7735_HEIGHT)) {
                st7735_set_pixel(xx, yy, color);
            }
        }
    }
}

static const uint8_t font_lut[] = {
    0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x5F, 0x00, 0x00,
    0x00, 0x07, 0x00, 0x07, 0x00,
    0x14, 0x7F, 0x14, 0x7F, 0x14,
    0x24, 0x2A, 0x7F, 0x2A, 0x12,
    0x23, 0x13, 0x08, 0x64, 0x62,
    0x36, 0x49, 0x55, 0x22, 0x50,
    0x00, 0x05, 0x03, 0x00, 0x00,
    0x00, 0x1C, 0x22, 0x41, 0x00,
    0x00, 0x41, 0x22, 0x1C, 0x00,
    0x14, 0x08, 0x3E, 0x08, 0x14,
    0x08, 0x08, 0x3E, 0x08, 0x08,
    0x00, 0x50, 0x30, 0x00, 0x00,
    0x08, 0x08, 0x08, 0x08, 0x08,
    0x00, 0x60, 0x60, 0x00, 0x00,
    0x20, 0x10, 0x08, 0x04, 0x02,
    0x3E, 0x51, 0x49, 0x45, 0x3E,
    0x00, 0x42, 0x7F, 0x40, 0x00,
    0x72, 0x49, 0x49, 0x49, 0x46,
    0x21, 0x41, 0x49, 0x4D, 0x33,
    0x18, 0x14, 0x12, 0x7F, 0x10,
    0x27, 0x45, 0x45, 0x45, 0x39,
    0x3C, 0x4A, 0x49, 0x49, 0x31,
    0x41, 0x21, 0x11, 0x09, 0x07,
    0x36, 0x49, 0x49, 0x49, 0x36,
    0x26, 0x49, 0x49, 0x49, 0x3E,
    0x00, 0x36, 0x36, 0x00, 0x00,
    0x00, 0x56, 0x36, 0x00, 0x00,
    0x08, 0x14, 0x22, 0x41, 0x00,
    0x14, 0x14, 0x14, 0x14, 0x14,
    0x00, 0x41, 0x22, 0x14, 0x08,
    0x02, 0x01, 0x59, 0x09, 0x06,
    0x3E, 0x41, 0x5D, 0x59, 0x4E,
    0x7C, 0x12, 0x11, 0x12, 0x7C,
    0x7F, 0x49, 0x49, 0x49, 0x36,
    0x3E, 0x41, 0x41, 0x41, 0x22,
    0x7F, 0x41, 0x41, 0x22, 0x1C,
    0x7F, 0x49, 0x49, 0x49, 0x41,
    0x7F, 0x09, 0x09, 0x09, 0x01,
    0x3E, 0x41, 0x49, 0x49, 0x7A,
    0x7F, 0x08, 0x08, 0x08, 0x7F,
    0x00, 0x41, 0x7F, 0x41, 0x00,
    0x20, 0x40, 0x41, 0x3F, 0x01,
    0x7F, 0x08, 0x14, 0x22, 0x41,
    0x7F, 0x40, 0x40, 0x40, 0x40,
    0x7F, 0x02, 0x0C, 0x02, 0x7F,
    0x7F, 0x04, 0x08, 0x10, 0x7F,
    0x3E, 0x41, 0x41, 0x41, 0x3E,
    0x7F, 0x09, 0x09, 0x09, 0x06,
    0x3E, 0x41, 0x51, 0x21, 0x5E,
    0x7F, 0x09, 0x19, 0x29, 0x46,
    0x46, 0x49, 0x49, 0x49, 0x31,
    0x01, 0x01, 0x7F, 0x01, 0x01,
    0x3F, 0x40, 0x40, 0x40, 0x3F,
    0x1F, 0x20, 0x40, 0x20, 0x1F,
    0x7F, 0x20, 0x18, 0x20, 0x7F,
    0x63, 0x14, 0x08, 0x14, 0x63,
    0x03, 0x04, 0x78, 0x04, 0x03,
    0x61, 0x51, 0x49, 0x45, 0x43,
    0x00, 0x00, 0x7F, 0x41, 0x41,
    0x02, 0x04, 0x08, 0x10, 0x20,
    0x41, 0x41, 0x7F, 0x00, 0x00,
    0x04, 0x02, 0x01, 0x02, 0x04,
    0x40, 0x40, 0x40, 0x40, 0x40,
    0x00, 0x01, 0x02, 0x04, 0x00,
    0x20, 0x54, 0x54, 0x54, 0x78,
    0x7F, 0x48, 0x44, 0x44, 0x38,
    0x38, 0x44, 0x44, 0x44, 0x20,
    0x38, 0x44, 0x44, 0x48, 0x7F,
    0x38, 0x54, 0x54, 0x54, 0x18,
    0x08, 0x7E, 0x09, 0x01, 0x02,
    0x0C, 0x52, 0x52, 0x52, 0x3E,
    0x7F, 0x08, 0x04, 0x04, 0x78,
    0x00, 0x44, 0x7D, 0x40, 0x00,
    0x20, 0x44, 0x3D, 0x40, 0x00,
    0x7F, 0x10, 0x28, 0x44, 0x00,
    0x00, 0x41, 0x7F, 0x40, 0x00,
    0x7C, 0x04, 0x18, 0x04, 0x78,
    0x7C, 0x08, 0x04, 0x04, 0x78,
    0x38, 0x44, 0x44, 0x44, 0x38,
    0xFC, 0x18, 0x24, 0x24, 0x18,
    0x18, 0x24, 0x24, 0x18, 0xFC,
    0x00, 0x44, 0x7D, 0x41, 0x00,
    0x30, 0x48, 0x48, 0x48, 0x3F,
    0x7F, 0x48, 0x48, 0x30, 0x00,
    0x38, 0x44, 0x44, 0x44, 0x38,
    0x7F, 0x28, 0x28, 0x28, 0x1F,
    0x00, 0x00, 0x7F, 0x00, 0x00,
    0x00, 0x7F, 0x00, 0x00, 0x00,
    0x61, 0x51, 0x49, 0x45, 0x43,
    0x08, 0x36, 0x41, 0x00, 0x00,
    0x00, 0x00, 0x7F, 0x00, 0x00,
    0x00, 0x41, 0x36, 0x08, 0x00,
    0x08, 0x08, 0x2A, 0x1C, 0x08,
    0x08, 0x1C, 0x2A, 0x08, 0x08
};

static void st7735_draw_char(int x, int y, char ch, uint16_t color)
{
    unsigned char c = (unsigned char)ch;
    if ((c < 32U) || (c > 127U)) c = '?';
    uint8_t index = (uint8_t)c - 32U;
    const uint8_t *glyph = &font_lut[index * 5U];
    for (uint8_t col = 0U; col < 5U; ++col) {
        uint8_t byte = glyph[col];
        for (uint8_t row = 0U; row < 8U; ++row) {
            if ((byte & (1U << row)) != 0U) {
                st7735_set_pixel(x + (int)col, y + (int)row, color);
            }
        }
    }
}

static void st7735_draw_text(int x, int y, const char *text, uint16_t color)
{
    while (*text != '\0') {
        st7735_draw_char(x, y, *text, color);
        x += 6;
        ++text;
    }
}

static void st7735_draw_char_scaled(int x, int y, char ch, uint16_t color, uint8_t scale)
{
    unsigned char c = (unsigned char)ch;
    if ((c < 32U) || (c > 127U)) c = '?';
    uint8_t index = (uint8_t)c - 32U;
    const uint8_t *glyph = &font_lut[index * 5U];
    for (uint8_t col = 0U; col < 5U; ++col) {
        uint8_t byte = glyph[col];
        for (uint8_t row = 0U; row < 8U; ++row) {
            if ((byte & (1U << row)) != 0U) {
                int px = x + (int)col * (int)scale;
                int py = y + (int)row * (int)scale;
                for (uint8_t sy = 0U; sy < scale; ++sy) {
                    for (uint8_t sx = 0U; sx < scale; ++sx) {
                        st7735_set_pixel(px + (int)sx, py + (int)sy, color);
                    }
                }
            }
        }
    }
}

static void st7735_draw_text_scaled(int x, int y, const char *text, uint16_t color, uint8_t scale)
{
    while (*text != '\0') {
        st7735_draw_char_scaled(x, y, *text, color, scale);
        x += 6 * (int)scale;
        ++text;
    }
}

/* ------------------------------------------------------------------ */
/* 16x16 点阵字库渲染 (支持 UTF-8: 汉字/希腊/西里尔/ASCII)             */
/* ------------------------------------------------------------------ */

/* 二分查找 Unicode 码点, 返回字库索引, 找不到返回 -1 */
static int font16_find(uint32_t cp)
{
    int lo = 0;
    int hi = FONT16_COUNT - 1;
    while (lo <= hi) {
        int mid = (lo + hi) / 2;
        uint16_t c = font16_codes[mid];
        if (c == cp) {
            return mid;
        }
        if (c < cp) {
            lo = mid + 1;
        } else {
            hi = mid - 1;
        }
    }
    return -1;
}

/* UTF-8 解码下一个码点, 并前进指针。非法/截断字节返回 0 (不会越过字符串结尾)。 */
static uint32_t utf8_next(const char **s)
{
    const uint8_t *p = (const uint8_t *)*s;

    if (p[0] < 0x80U) {                     /* 1 字节 ASCII */
        *s = (const char *)(p + 1);
        return p[0];
    }
    if ((p[0] & 0xE0U) == 0xC0U) {          /* 2 字节 */
        if ((p[1] & 0xC0U) != 0x80U) {      /* 截断/非法后续字节 (含字符串结尾) */
            *s = (const char *)(p + 1);
            return 0U;
        }
        uint32_t cp = ((uint32_t)(p[0] & 0x1FU) << 6U) | (uint32_t)(p[1] & 0x3FU);
        *s = (const char *)(p + 2);
        return cp;
    }
    if ((p[0] & 0xF0U) == 0xE0U) {          /* 3 字节 */
        if (((p[1] & 0xC0U) != 0x80U) || ((p[2] & 0xC0U) != 0x80U)) {
            *s = (const char *)(p + 1);
            return 0U;
        }
        uint32_t cp = ((uint32_t)(p[0] & 0x0FU) << 12U) |
                      ((uint32_t)(p[1] & 0x3FU) << 6U) | (uint32_t)(p[2] & 0x3FU);
        *s = (const char *)(p + 3);
        return cp;
    }
    *s = (const char *)(p + 1);             /* 4 字节或非法, 跳过 */
    return 0U;
}

/* 绘制单个 16x16 字符 (可缩放)。点阵从 FIFO 缓存或 SD 卡 FONT16.BIN 读取。 */
static void st7735_draw_char16(int x, int y, uint32_t cp, uint16_t color, uint8_t scale)
{
    /* 画空心方框占位 (按 scale 放大) */
    int idx = font16_find(cp);
    if (idx < 0 || !g_font_ready) {
        for (int yy = 0; yy < 16; ++yy) {
            for (int xx = 0; xx < 16; ++xx) {
                if (xx == 0 || yy == 0 || xx == 15 || yy == 15) {
                    int px = x + xx * (int)scale;
                    int py = y + yy * (int)scale;
                    for (uint8_t sy = 0U; sy < scale; ++sy) {
                        for (uint8_t sx = 0U; sx < scale; ++sx) {
                            st7735_set_pixel(px + (int)sx, py + (int)sy, color);
                        }
                    }
                }
            }
        }
        return;
    }

    /* 查缓存 */
    const uint8_t *b = NULL;
    for (int i = 0; i < FONT_CACHE_N; ++i) {
        if (g_font_cache_idx[i] == idx) {
            b = g_font_cache_data[i];
            break;
        }
    }
    if (b == NULL) {
        /* 缓存 miss: 从 SD 读取, 写入缓存 */
        uint8_t tmp[32];
        if (fat_seek(&g_font_file, (uint32_t)idx * 32U) != 0) {
            return;
        }
        for (int i = 0; i < 32; ++i) {
            if (fat_read_byte(&g_font_file, &tmp[i]) != 0) {
                return;
            }
        }
        int slot = g_font_cache_next;
        g_font_cache_next = (g_font_cache_next + 1) % FONT_CACHE_N;
        g_font_cache_idx[slot] = idx;
        memcpy(g_font_cache_data[slot], tmp, 32U);
        b = g_font_cache_data[slot];
    }

    for (int row = 0; row < 16; ++row) {
        uint16_t bits = ((uint16_t)b[2U * row] << 8U) | (uint16_t)b[2U * row + 1U];
        for (int col = 0; col < 16; ++col) {
            if ((bits & (1U << (15 - col))) != 0U) {
                int px = x + col * (int)scale;
                int py = y + row * (int)scale;
                for (uint8_t sy = 0U; sy < scale; ++sy) {
                    for (uint8_t sx = 0U; sx < scale; ++sx) {
                        st7735_set_pixel(px + (int)sx, py + (int)sy, color);
                    }
                }
            }
        }
    }
}

/* 绘制 UTF-8 字符串 (16x16 全角字宽, 可缩放) */
static void st7735_draw_text16(int x, int y, const char *s, uint16_t color, uint8_t scale)
{
    const char *p = s;
    while (*p != '\0') {
        uint32_t cp = utf8_next(&p);
        if (cp == 0U) {
            continue;
        }
        if (cp == '\n') {
            continue;
        }
        st7735_draw_char16(x, y, cp, color, scale);
        x += 16 * (int)scale;
    }
}

/* 初始化 SD + FAT 并打开字库点阵文件 FONT16.BIN (若存在) */
static void font_init(void)
{
    g_font_ready = false;
    for (int i = 0; i < FONT_CACHE_N; ++i) {
        g_font_cache_idx[i] = -1;
    }

    SD_CardInfo sdinfo;
    if (SD_Init(&sdinfo) != 0) {
        SD_Init(&sdinfo);   /* 重试一次 */
    }
    if (fat_init() != 0) {
        return;
    }

    FAT_DIRENT ent;
    if (fat_find_file(&ent, "FONT16.BIN") != 0) {
        return;
    }
    if (fat_open(&g_font_file, ent.start_cluster, ent.size) != 0) {
        return;
    }
    g_font_ready = true;
}

/* ------------------------------------------------------------------ */
/* 超长文件名滚动显示 (相册/音乐列表选中行)                            */
/* ------------------------------------------------------------------ */
#define LIST_ROW_W 116   /* 列表行文本显示宽度 (px) */

static int      g_scroll_off = 0;    /* 当前滚动像素偏移 */
static uint32_t g_scroll_tick = 0;   /* 上次滚动时间 */

/* UTF-8 字符串在 scale=1 下的像素宽度 (每字符 16px) */
static int text16_width(const char *s)
{
    int n = 0;
    const char *p = s;
    while (*p != '\0') {
        uint32_t cp = utf8_next(&p);
        if (cp != 0U && cp != '\n') {
            ++n;
        }
    }
    return n * 16;
}

/* 字符串是否超出列表行宽 */
static bool row_overflow(const char *s)
{
    return text16_width(s) > LIST_ROW_W;
}

/* Level 1 menu: pick a game. UP/DOWN select, LEFT/RIGHT enter. */
static void draw_main_menu(void)
{
    st7735_clear(BLACK);
    st7735_draw_rect(0, 0, ST7735_WIDTH, 1, GRAY);
    st7735_draw_rect(0, ST7735_HEIGHT - 1, ST7735_WIDTH, 1, GRAY);
    st7735_draw_rect(0, 0, 1, ST7735_HEIGHT, GRAY);
    st7735_draw_rect(ST7735_WIDTH - 1, 0, 1, ST7735_HEIGHT, GRAY);

    st7735_draw_text16(40, 4, "主菜单", GREEN, 1U);

    for (int i = 0; i < MENU_ITEM_COUNT; ++i) {
        int y = 24 + i * 17;
        if (i == g_sel_item) {
            st7735_draw_rect(8, y - 1, 112, 17, GREEN);
            st7735_draw_text16(12, y, g_menu_names[i], BLACK, 1U);
        } else {
            st7735_draw_text16(12, y, g_menu_names[i], WHITE, 1U);
        }
    }

    st7735_draw_text(8, 150, "UP/DN SEL  LF/RT ENT", GRAY);
    st7735_push_buffer();
}

/* Level 2 menu: adjust difficulty. UP/DOWN change level, RIGHT starts,
   LEFT goes back to the game selection. */
static void draw_level_menu(GameId id)
{
    st7735_clear(BLACK);
    st7735_draw_rect(0, 0, ST7735_WIDTH, 1, GRAY);
    st7735_draw_rect(0, ST7735_HEIGHT - 1, ST7735_WIDTH, 1, GRAY);
    st7735_draw_rect(0, 0, 1, ST7735_HEIGHT, GRAY);
    st7735_draw_rect(ST7735_WIDTH - 1, 0, 1, ST7735_HEIGHT, GRAY);

    st7735_draw_text16(8, 8, g_menu_names[id], GREEN, 1U);

    st7735_draw_text(10, 46, "LEVEL", WHITE);
    for (int i = 0; i < 3; ++i) {
        int bx = 70 + i * 16;
        if (i < g_level[id]) {
            st7735_draw_rect(bx, 44, 10, 8, GREEN);
        } else {
            st7735_draw_rect(bx, 44, 10, 8, GRAY);
        }
    }

    st7735_draw_text(10, 78, "UP/DN: LEVEL", GRAY);
    st7735_draw_text(10, 90, "LF: BACK", GRAY);
    st7735_draw_text(10, 102, "RT: START", GRAY);
    st7735_push_buffer();
}

static uint32_t rng_next(void)
{
    g_rand_state = g_rand_state * 1664525U + 1013904223U;
    return g_rand_state;
}

/* ---------------------------------------------------------------------------
 * 摇杆模块 (KY-023 / Arduino 双轴摇杆, 含按键)
 *
 *   接线:
 *     VRx  -> PC0 (ADC1_IN10)    X 轴模拟输出
 *     VRy  -> PC1 (ADC1_IN11)    Y 轴模拟输出
 *     SW   -> PE8 (按键, 按下接地, 内部上拉, 低电平有效)
 *     VCC  -> 3.3V
 *     GND  -> GND
 *
 *   PC0/PC1/PE8 均为工程空闲引脚 (SDIO 用 PC8-12, LCD 用 PB/PC5, 按键用 PE4-7)。
 *   摇杆断电磁中 ~1.65V(≈2048/4095); 推杆使 X/Y 电压在各轴电位器上变化。
 *   Y 轴方向: 推向上=电压升高定义 UP (若你的模块方向相反, 交换 g_joy.up/down 两行即可)。
 * ------------------------------------------------------------------------ */
#define JOY_X_CH              10U   /* ADC1 通道 10 = PC0 */
#define JOY_Y_CH              11U   /* ADC1 通道 11 = PC1 */
#define JOY_SW_Pin            GPIO_PIN_8
#define JOY_SW_GPIO_Port      GPIOE
#define JOY_ADC_VREF_POS      2600U /* ADC 12-bit, 超过视为高侧(右/上) */
#define JOY_ADC_VREF_NEG      1400U /* ADC 12-bit, 低于视为低侧(左/下) */

static struct {
    bool up, down, left, right;   /* 由模拟量阈值得到的离散方向 */
    bool sw;                      /* 按键(SW), 按下=true */
} g_joy;

/* 是否只读物理方向按键 (摇杆中心抖动不影响) */
static bool is_phys_key_pressed(uint16_t pin)
{
    return (HAL_GPIO_ReadPin(GPIOE, pin) == GPIO_PIN_RESET);
}

/* 音量电位器 (WH148 B10k): 两端接 3.3V/GND, 中间抽头接 PA0 (ADC1_IN0) */
#define VOL_CH 0U   /* ADC1 通道 0 = PA0 */

/* 摇杆初始化: ADC1(PC0/PC1/PA0) + 按键输入(PE8) */
static void joy_init(void)
{
    __HAL_RCC_ADC1_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();

    /* PC0/PC1 -> 模拟 */
    GPIO_InitTypeDef g = {0};
    g.Mode = GPIO_MODE_ANALOG;
    g.Pull = GPIO_NOPULL;
    g.Pin = GPIO_PIN_0 | GPIO_PIN_1;
    HAL_GPIO_Init(GPIOC, &g);

    /* PA0 -> 音量电位器模拟输入 */
    GPIO_InitTypeDef vol = {0};
    vol.Mode = GPIO_MODE_ANALOG;
    vol.Pull = GPIO_NOPULL;
    vol.Pin = GPIO_PIN_0;
    HAL_GPIO_Init(GPIOA, &vol);

    /* PE8 -> 按键输入, 内部上拉 (按下=低) */
    GPIO_InitTypeDef k = {0};
    k.Mode = GPIO_MODE_INPUT;
    k.Pull = GPIO_PULLUP;
    k.Speed = GPIO_SPEED_FREQ_LOW;
    k.Pin = JOY_SW_Pin;
    HAL_GPIO_Init(JOY_SW_GPIO_Port, &k);

    /* ADC 时钟 = APB2(84MHz)/6 = 14MHz (≤36MHz 上限) */
    ADC->CCR = (2UL << 16U);
    ADC1->CR2 = 0U;
    ADC1->SQR1 = 0U;                                  /* L=0: 单次单通道 */
    ADC1->SMPR1 = ADC_SMPR1_SMP10_2 | ADC_SMPR1_SMP11_2;  /* 84 周期采样, 兼容 ~10k 摇杆电位器 */
    ADC1->SMPR2 = ADC_SMPR2_SMP0_2;                   /* 通道 0 (PA0 音量) 84 周期采样 */
}

/* 软件触发单次转换指定通道 (12-bit)
 * 注意: F407(与 F4 全系) 必须置位 SWSTART 触发转换, 不能像 F1 那样二次置 ADON,
 * 否则 EOC 永不置位; 加超时保护防止卡死阻塞整个主程序。 */
static uint32_t joy_adc_convert(uint8_t channel)
{
    ADC1->CR2 |= ADC_CR2_ADON;            /* 上电 */
    ADC1->SQR3 = (uint32_t)channel;       /* 仅 SQ1 = 目标通道 */
    ADC1->SR = 0U;                        /* 清 EOC 等标志 */
    ADC1->CR2 |= ADC_CR2_SWSTART;         /* F4: 置 SWSTART 触发软件转换 */
    uint32_t timeout = 100000U;           /* 超时保护, 防死循环 */
    while (((ADC1->SR & ADC_SR_EOC) == 0U) && (timeout-- > 0U)) {
    }
    uint32_t v = (timeout > 0U) ? ADC1->DR : 2048U;  /* 超时返回中点值 */
    ADC1->CR2 &= ~ADC_CR2_SWSTART;
    ADC1->CR2 &= ~ADC_CR2_ADON;           /* 关 ADC, 省电 */
    return v;
}

/* 周期性采样摇杆, 刷新离散方向 + 按键状态 */
static void joy_poll(void)
{
    uint32_t x = joy_adc_convert(JOY_X_CH);
    uint32_t y = joy_adc_convert(JOY_Y_CH);

    g_joy.left  = (x < JOY_ADC_VREF_NEG);
    g_joy.right = (x > JOY_ADC_VREF_POS);
    g_joy.down  = (y > JOY_ADC_VREF_POS);   /* 方向相反则交换 up/down */
    g_joy.up    = (y < JOY_ADC_VREF_NEG);

    g_joy.sw = (HAL_GPIO_ReadPin(JOY_SW_GPIO_Port, JOY_SW_Pin) == GPIO_PIN_RESET);
}

/* 采样音量电位器 (PA0) 并更新播放音量 (0..256)。播放期间周期性调用。 */
static uint32_t g_vol_pct = 100;   /* 当前音量百分比 (显示用) */
static void vol_poll(void)
{
    uint32_t adc = joy_adc_convert(VOL_CH);      /* 0..4095 */
    uint32_t vol = (adc * 256U) / 4096U;         /* 映射到 0..256 */
    audio_set_volume(vol);
    g_vol_pct = (adc * 100U) / 4096U;            /* 百分比显示 */
}

static bool is_key_pressed(uint16_t pin)
{
    if (is_phys_key_pressed(pin)) {
        return true;
    }
    /* 摇杆方向/按键融合到同一套方向键: 断电磁中时全部为 false */
    joy_poll();
    switch (pin) {
        case BTN_UP_Pin:    return g_joy.up;
        case BTN_DOWN_Pin:  return g_joy.down;
        case BTN_LEFT_Pin:  return g_joy.left;
        case BTN_RIGHT_Pin: return g_joy.right || g_joy.sw;   /* SW=选择/确认≈右 */
        default:            return false;
    }
}

static bool key_event(uint16_t pin, bool *last_state)
{
    bool current = is_key_pressed(pin);
    bool event = current && !(*last_state);
    *last_state = current;
    return event;
}

static bool any_key_event(bool *up_last, bool *down_last, bool *left_last, bool *right_last)
{
    return key_event(BTN_UP_Pin, up_last) ||
           key_event(BTN_DOWN_Pin, down_last) ||
           key_event(BTN_LEFT_Pin, left_last) ||
           key_event(BTN_RIGHT_Pin, right_last);
}

/* Seed the edge-detection state with the CURRENT level, so a key that is
   still held when a menu/screen is entered is not reported as a new press. */
static void init_key_states(bool *up, bool *down, bool *left, bool *right)
{
    *up = is_key_pressed(BTN_UP_Pin);
    *down = is_key_pressed(BTN_DOWN_Pin);
    *left = is_key_pressed(BTN_LEFT_Pin);
    *right = is_key_pressed(BTN_RIGHT_Pin);
}

static void place_fruit(void)
{
    int x = 0;
    int y = 0;
    bool valid = false;
    while (!valid) {
        x = (int)(rng_next() % GRID_W);
        y = (int)(rng_next() % GRID_H);
        valid = true;
        for (int i = 0; i < snake_len; ++i) {
            if ((snake[i].x == x) && (snake[i].y == y)) {
                valid = false;
                break;
            }
        }
    }
    fruit.x = x;
    fruit.y = y;
}

static void init_game(void)
{
    snake_len = 3;
    snake[0].x = 4;
    snake[0].y = 3;
    snake[1].x = 3;
    snake[1].y = 3;
    snake[2].x = 2;
    snake[2].y = 3;
    dir_x = 1;
    dir_y = 0;
    game_over = false;
    score = 0;
    place_fruit();
}

static bool any_key_pressed(void)
{
    /* 仅统计物理方向按键; 摇杆电磁中/残留不参与"等待释放"以免阻塞切屏/切歌 */
    return is_phys_key_pressed(BTN_UP_Pin) || is_phys_key_pressed(BTN_DOWN_Pin) ||
           is_phys_key_pressed(BTN_LEFT_Pin) || is_phys_key_pressed(BTN_RIGHT_Pin);
}

static void wait_key_release(void)
{
    while (any_key_pressed()) {
        delay_ms(10U);
    }
    delay_ms(30U);
}

static void format_score(char *buf, int value)
{
    int n = 0;
    int temp = value;
    do {
        buf[n++] = (char)('0' + (temp % 10));
        temp /= 10;
    } while (temp > 0);
    for (int i = 0; i < n / 2; ++i) {
        char c = buf[i];
        buf[i] = buf[n - 1 - i];
        buf[n - 1 - i] = c;
    }
    buf[n] = '\0';
}

static void draw_head_eyes(int px, int py)
{
    if (dir_x == 1) {
        st7735_set_pixel(px + 3, py + 1, BLACK);
        st7735_set_pixel(px + 3, py + 3, BLACK);
    } else if (dir_x == -1) {
        st7735_set_pixel(px + 1, py + 1, BLACK);
        st7735_set_pixel(px + 1, py + 3, BLACK);
    } else if (dir_y == -1) {
        st7735_set_pixel(px + 1, py + 1, BLACK);
        st7735_set_pixel(px + 3, py + 1, BLACK);
    } else {
        st7735_set_pixel(px + 1, py + 3, BLACK);
        st7735_set_pixel(px + 3, py + 3, BLACK);
    }
}

static void draw_board_and_snake(void)
{
    st7735_clear(BLACK);
    for (uint16_t x = 0U; x < ST7735_WIDTH; ++x) {
        g_frame[12U][x] = GRAY;
    }
    st7735_draw_rect(4, 16, 99, 1, WHITE);
    st7735_draw_rect(4, 78, 99, 1, WHITE);
    st7735_draw_rect(4, 16, 1, 63, WHITE);
    st7735_draw_rect(102, 16, 1, 63, WHITE);
    for (int x = 0; x < GRID_W; ++x) {
        for (int y = 0; y < GRID_H; ++y) {
            int screen_x = OFFSET_X + x * CELL_SIZE;
            int screen_y = OFFSET_Y + y * CELL_SIZE;
            st7735_draw_rect(screen_x, screen_y, CELL_SIZE - 1, CELL_SIZE - 1, GRAY);
        }
    }
    for (int i = 0; i < snake_len; ++i) {
        int px = OFFSET_X + snake[i].x * CELL_SIZE;
        int py = OFFSET_Y + snake[i].y * CELL_SIZE;
        st7735_draw_rect(px, py, CELL_SIZE - 1, CELL_SIZE - 1, GREEN);
        if (i == 0) {
            draw_head_eyes(px, py);
        }
    }
    int fx = OFFSET_X + fruit.x * CELL_SIZE;
    int fy = OFFSET_Y + fruit.y * CELL_SIZE;
    st7735_draw_rect(fx + 1, fy + 1, CELL_SIZE - 3, CELL_SIZE - 3, RED);
    char score_text[16];
    score_text[0] = 'S'; score_text[1] = 'C'; score_text[2] = 'O'; score_text[3] = 'R'; score_text[4] = 'E'; score_text[5] = ':';
    format_score(&score_text[6], score);
    st7735_draw_text(2, 2, score_text, WHITE);
    st7735_push_buffer();
}

static void draw_snake_head(int cx, int cy)
{
    int px = OFFSET_X + cx * CELL_SIZE;
    int py = OFFSET_Y + cy * CELL_SIZE;
    st7735_draw_rect(px, py, CELL_SIZE - 1, CELL_SIZE - 1, GREEN);
    draw_head_eyes(px, py);
    st7735_push_region((uint8_t)px, (uint8_t)py, (uint8_t)(px + CELL_SIZE - 2), (uint8_t)(py + CELL_SIZE - 2));
}

static void draw_empty_cell(int cx, int cy)
{
    int px = OFFSET_X + cx * CELL_SIZE;
    int py = OFFSET_Y + cy * CELL_SIZE;
    st7735_draw_rect(px, py, CELL_SIZE - 1, CELL_SIZE - 1, GRAY);
    st7735_push_region((uint8_t)px, (uint8_t)py, (uint8_t)(px + CELL_SIZE - 2), (uint8_t)(py + CELL_SIZE - 2));
}

static void draw_fruit_cell(int cx, int cy)
{
    int px = OFFSET_X + cx * CELL_SIZE;
    int py = OFFSET_Y + cy * CELL_SIZE;
    st7735_draw_rect(px + 1, py + 1, CELL_SIZE - 3, CELL_SIZE - 3, RED);
    st7735_push_region((uint8_t)px, (uint8_t)py, (uint8_t)(px + CELL_SIZE - 2), (uint8_t)(py + CELL_SIZE - 2));
}

static void draw_score(void)
{
    char score_text[16];
    score_text[0] = 'S'; score_text[1] = 'C'; score_text[2] = 'O'; score_text[3] = 'R'; score_text[4] = 'E'; score_text[5] = ':';
    format_score(&score_text[6], score);
    for (uint16_t y = 0U; y <= 11U; ++y) {
        for (uint16_t x = 0U; x < ST7735_WIDTH; ++x) {
            g_frame[y][x] = BLACK;
        }
    }
    for (uint16_t x = 0U; x < ST7735_WIDTH; ++x) {
        g_frame[12U][x] = GRAY;
    }
    st7735_draw_text(2, 2, score_text, WHITE);
    st7735_push_region(0U, 0U, (uint8_t)(ST7735_WIDTH - 1U), 12U);
}

static void handle_input(void)
{
    int new_dir_x = dir_x;
    int new_dir_y = dir_y;

    if (key_event(BTN_UP_Pin, &snake_up_last) && dir_y != 1) {
        new_dir_x = 0; new_dir_y = -1;
    } else if (key_event(BTN_DOWN_Pin, &snake_down_last) && dir_y != -1) {
        new_dir_x = 0; new_dir_y = 1;
    } else if (key_event(BTN_LEFT_Pin, &snake_left_last) && dir_x != 1) {
        new_dir_x = -1; new_dir_y = 0;
    } else if (key_event(BTN_RIGHT_Pin, &snake_right_last) && dir_x != -1) {
        new_dir_x = 1; new_dir_y = 0;
    }

    if ((new_dir_x != dir_x) || (new_dir_y != dir_y)) {
        dir_x = new_dir_x; dir_y = new_dir_y; buzzer_key_click();
    }
}

static bool game_tick(void)
{
    Point new_head = snake[0];
    new_head.x += dir_x;
    new_head.y += dir_y;
    if ((new_head.x < 0) || (new_head.x >= GRID_W) || (new_head.y < 0) || (new_head.y >= GRID_H)) {
        game_over = true; return false;
    }
    bool will_eat = (new_head.x == fruit.x) && (new_head.y == fruit.y);
    int body_len = will_eat ? snake_len : snake_len - 1;
    for (int i = 0; i < body_len; ++i) {
        if ((snake[i].x == new_head.x) && (snake[i].y == new_head.y)) {
            game_over = true; return false;
        }
    }
    /* Remember the tail BEFORE the shift: it only vacates its cell
       when the snake does not grow. */
    Point old_tail = snake[snake_len - 1];

    /* Shift the body forward, leaving the head slot for the new head. */
    for (int i = snake_len - 1; i > 0; --i) {
        snake[i] = snake[i - 1];
    }
    snake[0] = new_head;

    if (will_eat) {
        if (snake_len < 64) {
            /* The tail does NOT move away: append it so the body grows
               by exactly one segment (no duplicate tail block). */
            snake[snake_len] = old_tail;
            ++snake_len;
        }
        ++score;
        buzzer_collect();
        place_fruit();
        return true;
    }
    return false;
}

static void draw_game_over_prompt(bool visible)
{
    for (uint16_t y = 114U; y <= 128U; ++y) {
        for (uint16_t x = 0U; x < ST7735_WIDTH; ++x) {
            g_frame[y][x] = BLACK;
        }
    }
    if (visible) {
        st7735_draw_text(25, 120, "PRESS ANY KEY", WHITE);
    }
    st7735_push_region(0U, 114U, (uint8_t)(ST7735_WIDTH - 1U), 128U);
}

static void show_game_over_screen(void)
{
    buzzer_game_over();
    st7735_clear(BLACK);
    st7735_draw_rect(0, 0, ST7735_WIDTH, 1, GRAY);
    st7735_draw_rect(0, ST7735_HEIGHT - 1, ST7735_WIDTH, 1, GRAY);
    st7735_draw_rect(0, 0, 1, ST7735_HEIGHT, GRAY);
    st7735_draw_rect(ST7735_WIDTH - 1, 0, 1, ST7735_HEIGHT, GRAY);
    st7735_draw_text_scaled(10, 20, "GAME OVER", RED, 2U);
    st7735_draw_text(24, 64, "SCORE:", WHITE);
    char score_text[8];
    format_score(score_text, score);
    /* scale=2 时每字符推进 6*2=12px, 用于水平居中 */
    int score_w = (int)strlen(score_text) * 12;
    st7735_draw_text_scaled((128 - score_w) / 2, 78, score_text, GREEN, 2U);
    st7735_push_buffer();

    bool prompt_visible = true;
    bool up_last = false;
    bool down_last = false;
    bool left_last = false;
    bool right_last = false;
    draw_game_over_prompt(true);

    while (!any_key_event(&up_last, &down_last, &left_last, &right_last)) {
        delay_ms(400U);
        prompt_visible = !prompt_visible;
        draw_game_over_prompt(prompt_visible);
    }
    wait_key_release();
}

static uint32_t level_speed_ms(int level)
{
    if (level == 1) {
        return 240U;
    }
    if (level == 3) {
        return 80U;
    }
    return 140U;
}

static void run_snake_game(void)
{
    buzzer_start_game();
    init_game();
    /* 用当前电平初始化边沿检测状态, 防止上局按住未松开的键被当成新按下 */
    init_key_states(&snake_up_last, &snake_down_last, &snake_left_last, &snake_right_last);
    draw_board_and_snake();
    while (true) {
        handle_input();
        Point old_tail = snake[snake_len - 1];
        bool ate = game_tick();
        if (game_over) {
            show_game_over_screen();
            break;
        }
        Point head = snake[0];
        draw_snake_head(head.x, head.y);
        if (ate) {
            draw_fruit_cell(fruit.x, fruit.y);
            draw_score();
        } else if (!((old_tail.x == head.x) && (old_tail.y == head.y))) {
            draw_empty_cell(old_tail.x, old_tail.y);
        }
        delay_ms(level_speed_ms(g_level[GAME_SNAKE]));
    }
}

/* =============================== TETRIS ==================================== */
#define TETRIS_W    10
#define TETRIS_H    16
#define TETRIS_CELL 6
#define TETRIS_OX   34
#define TETRIS_OY   28
#define TETRIS_PX1  (TETRIS_OX + TETRIS_W * TETRIS_CELL - 1)
#define TETRIS_PY1  (TETRIS_OY + TETRIS_H * TETRIS_CELL - 1)

static const uint8_t tetris_shapes[7][4][4] = {
    { {0,0,0,0},{1,1,1,1},{0,0,0,0},{0,0,0,0} },  /* I */
    { {1,1,0,0},{1,1,0,0},{0,0,0,0},{0,0,0,0} },  /* O */
    { {0,1,0,0},{1,1,1,0},{0,0,0,0},{0,0,0,0} },  /* T */
    { {0,1,1,0},{1,1,0,0},{0,0,0,0},{0,0,0,0} },  /* S */
    { {1,1,0,0},{0,1,1,0},{0,0,0,0},{0,0,0,0} },  /* Z */
    { {1,0,0,0},{1,1,1,0},{0,0,0,0},{0,0,0,0} },  /* J */
    { {0,0,1,0},{1,1,1,0},{0,0,0,0},{0,0,0,0} },  /* L */
};

static uint8_t tetris_board[TETRIS_H][TETRIS_W];
static int tetris_type;
static int tetris_rot;
static int tetris_px;
static int tetris_py;
static int tetris_score;
static bool tetris_over;

static int tetris_cell(int type, int rot, int x, int y)
{
    int tx = x;
    int ty = y;
    for (int r = 0; r < rot; ++r) {
        int nx = 3 - ty;
        int ny = tx;
        tx = nx;
        ty = ny;
    }
    return tetris_shapes[type][ty][tx] != 0;
}

static bool tetris_valid(int px, int py, int type, int rot)
{
    for (int y = 0; y < 4; ++y) {
        for (int x = 0; x < 4; ++x) {
            if (!tetris_cell(type, rot, x, y)) {
                continue;
            }
            int bx = px + x;
            int by = py + y;
            if (bx < 0 || bx >= TETRIS_W || by >= TETRIS_H) {
                return false;
            }
            if (by >= 0 && tetris_board[by][bx]) {
                return false;
            }
        }
    }
    return true;
}

static void tetris_spawn(void)
{
    tetris_type = (int)(rng_next() % 7U);
    tetris_rot = 0;
    tetris_px = (TETRIS_W - 4) / 2;
    tetris_py = 0;
    if (!tetris_valid(tetris_px, tetris_py, tetris_type, tetris_rot)) {
        tetris_over = true;
    }
}

static void tetris_place(void)
{
    for (int y = 0; y < 4; ++y) {
        for (int x = 0; x < 4; ++x) {
            if (!tetris_cell(tetris_type, tetris_rot, x, y)) {
                continue;
            }
            int bx = tetris_px + x;
            int by = tetris_py + y;
            if (bx >= 0 && bx < TETRIS_W && by >= 0 && by < TETRIS_H) {
                tetris_board[by][bx] = 1;
            }
        }
    }

    int cleared = 0;
    for (int y = TETRIS_H - 1; y >= 0; --y) {
        bool full = true;
        for (int x = 0; x < TETRIS_W; ++x) {
            if (!tetris_board[y][x]) {
                full = false;
                break;
            }
        }
        if (full) {
            cleared++;
            for (int yy = y; yy > 0; --yy) {
                for (int x = 0; x < TETRIS_W; ++x) {
                    tetris_board[yy][x] = tetris_board[yy - 1][x];
                }
            }
            for (int x = 0; x < TETRIS_W; ++x) {
                tetris_board[0][x] = 0;
            }
            y++;   /* re-check the same row index */
        }
    }

    if (cleared > 0) {
        tetris_score += cleared * 100;
        buzzer_collect();
    }
}

static void tetris_draw_playfield(void)
{
    for (uint16_t yy = (uint16_t)(TETRIS_OY - 2U); yy <= (uint16_t)(TETRIS_PY1 + 1U); ++yy) {
        for (uint16_t xx = (uint16_t)(TETRIS_OX - 2U); xx <= (uint16_t)(TETRIS_PX1 + 1U); ++xx) {
            g_frame[yy][xx] = BLACK;
        }
    }

    /* border */
    st7735_draw_rect(TETRIS_OX - 2, TETRIS_OY - 2, TETRIS_W * TETRIS_CELL + 4, 1, WHITE);
    st7735_draw_rect(TETRIS_OX - 2, TETRIS_PY1 + 1, TETRIS_W * TETRIS_CELL + 4, 1, WHITE);
    st7735_draw_rect(TETRIS_OX - 2, TETRIS_OY - 2, 1, TETRIS_H * TETRIS_CELL + 4, WHITE);
    st7735_draw_rect(TETRIS_PX1 + 1, TETRIS_OY - 2, 1, TETRIS_H * TETRIS_CELL + 4, WHITE);

    /* settled blocks */
    for (int y = 0; y < TETRIS_H; ++y) {
        for (int x = 0; x < TETRIS_W; ++x) {
            if (tetris_board[y][x]) {
                st7735_draw_rect(TETRIS_OX + x * TETRIS_CELL, TETRIS_OY + y * TETRIS_CELL,
                                 TETRIS_CELL - 1, TETRIS_CELL - 1, GREEN);
            }
        }
    }

    /* falling piece */
    for (int y = 0; y < 4; ++y) {
        for (int x = 0; x < 4; ++x) {
            if (!tetris_cell(tetris_type, tetris_rot, x, y)) {
                continue;
            }
            int bx = tetris_px + x;
            int by = tetris_py + y;
            if (by < 0 || by >= TETRIS_H) {
                continue;
            }
            st7735_draw_rect(TETRIS_OX + bx * TETRIS_CELL, TETRIS_OY + by * TETRIS_CELL,
                             TETRIS_CELL - 1, TETRIS_CELL - 1, WHITE);
        }
    }

    st7735_push_region((uint8_t)(TETRIS_OX - 2), (uint8_t)(TETRIS_OY - 2),
                       (uint8_t)(TETRIS_PX1 + 1), (uint8_t)(TETRIS_PY1 + 1));
}

static void tetris_draw_hud(void)
{
    for (uint16_t y = 0U; y < 26U; ++y) {
        for (uint16_t x = 0U; x < ST7735_WIDTH; ++x) {
            g_frame[y][x] = BLACK;
        }
    }

    char buf[24];
    const char *label = "SCORE:";
    int n = 0;
    while (*label) {
        buf[n++] = *label++;
    }
    format_score(&buf[n], tetris_score);
    st7735_draw_text(2, 4, buf, WHITE);

    label = "LV:";
    n = 0;
    while (*label) {
        buf[n++] = *label++;
    }
    format_score(&buf[n], g_level[GAME_TETRIS]);
    st7735_draw_text(80, 4, buf, GREEN);

    st7735_push_region(0U, 0U, (uint8_t)(ST7735_WIDTH - 1U), 25U);
}

static uint32_t tetris_drop_interval(int level)
{
    if (level == 1) {
        return 700U;
    }
    if (level == 3) {
        return 260U;
    }
    return 450U;
}

static void tetris_run(void)
{
    memset(tetris_board, 0, sizeof(tetris_board));
    tetris_score = 0;
    tetris_over = false;

    buzzer_start_game();
    tetris_spawn();
    tetris_draw_hud();
    tetris_draw_playfield();

    bool up_last = false, down_last = false, left_last = false, right_last = false;
    init_key_states(&up_last, &down_last, &left_last, &right_last);

    uint32_t last_drop = HAL_GetTick();

    while (!tetris_over) {
        bool ev_left = key_event(BTN_LEFT_Pin, &left_last);
        bool ev_right = key_event(BTN_RIGHT_Pin, &right_last);
        bool ev_up = key_event(BTN_UP_Pin, &up_last);
        bool ev_down = key_event(BTN_DOWN_Pin, &down_last);

        if (ev_left && tetris_valid(tetris_px - 1, tetris_py, tetris_type, tetris_rot)) {
            tetris_px--;
            buzzer_key_click();
        } else if (ev_right && tetris_valid(tetris_px + 1, tetris_py, tetris_type, tetris_rot)) {
            tetris_px++;
            buzzer_key_click();
        } else if (ev_up) {
            int nr = (tetris_rot + 1) & 3;
            if (tetris_valid(tetris_px, tetris_py, tetris_type, nr)) {
                tetris_rot = nr;
                buzzer_key_click();
            }
        } else if (ev_down) {
            if (tetris_valid(tetris_px, tetris_py + 1, tetris_type, tetris_rot)) {
                tetris_py++;
                buzzer_key_click();
            } else {
                tetris_place();
                tetris_spawn();
                if (tetris_over) {
                    break;
                }
                tetris_draw_hud();
                buzzer_key_click();
            }
        }

        if (ev_left || ev_right || ev_up || ev_down) {
            tetris_draw_playfield();
        }

        uint32_t now = HAL_GetTick();
        if ((now - last_drop) >= tetris_drop_interval(g_level[GAME_TETRIS])) {
            last_drop = now;
            if (tetris_valid(tetris_px, tetris_py + 1, tetris_type, tetris_rot)) {
                tetris_py++;
            } else {
                tetris_place();
                tetris_spawn();
                if (tetris_over) {
                    break;
                }
                tetris_draw_hud();
            }
            tetris_draw_playfield();
        }

        delay_ms(15U);
    }

    score = tetris_score;
    show_game_over_screen();
}

/* =============================== BREAKOUT ================================= */
#define BR_BALL_R    3
#define BR_PAD_H     6
#define BR_PAD_Y     148
#define BR_BRICK_TOP 34
#define BR_BRICK_H   7
#define BR_BRICK_GAP 3
#define BR_COLS      8

static float br_pad_x;
static float br_ball_x;
static float br_ball_y;
static float br_vx;
static float br_vy;
static float br_last_pad_x;
static float br_last_ball_x;
static float br_last_ball_y;
static uint8_t br_bricks[8][BR_COLS];
static int br_score;
static bool br_over;

static int breakout_pad_half_w(void)
{
    int lv = g_level[GAME_BREAKOUT];
    if (lv == 1) {
        return 22;
    }
    if (lv == 3) {
        return 12;
    }
    return 17;
}

static void breakout_init_bricks(void)
{
    memset(br_bricks, 0, sizeof(br_bricks));
    int rows = (g_level[GAME_BREAKOUT] == 1) ? 4 : (g_level[GAME_BREAKOUT] == 3 ? 7 : 6);
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < BR_COLS; ++c) {
            br_bricks[r][c] = 1;
        }
    }
}

static void breakout_draw_bricks_all(void)
{
    for (int r = 0; r < 8; ++r) {
        for (int c = 0; c < BR_COLS; ++c) {
            if (br_bricks[r][c]) {
                st7735_draw_rect(2 + c * 16, BR_BRICK_TOP + r * (BR_BRICK_H + BR_BRICK_GAP),
                                 14, BR_BRICK_H, GREEN);
            }
        }
    }
    st7735_push_region(0U, BR_BRICK_TOP, (uint8_t)(ST7735_WIDTH - 1U), 100U);
}

static void breakout_clear_rect(int x, int y, int w, int h)
{
    for (int yy = y; yy < y + h; ++yy) {
        for (int xx = x; xx < x + w; ++xx) {
            if (xx >= 0 && xx < ST7735_WIDTH && yy >= 0 && yy < ST7735_HEIGHT) {
                g_frame[yy][xx] = BLACK;
            }
        }
    }
    int x0 = x < 0 ? 0 : x;
    int y0 = y < 0 ? 0 : y;
    int x1 = x + w - 1; if (x1 > ST7735_WIDTH - 1) { x1 = ST7735_WIDTH - 1; }
    int y1 = y + h - 1; if (y1 > ST7735_HEIGHT - 1) { y1 = ST7735_HEIGHT - 1; }
    st7735_push_region((uint8_t)x0, (uint8_t)y0, (uint8_t)x1, (uint8_t)y1);
}

static void breakout_redraw_pad(void)
{
    int pad_w = breakout_pad_half_w() * 2;
    breakout_clear_rect((int)(br_last_pad_x - pad_w / 2.0f) - 1, BR_PAD_Y - 1, pad_w + 2, BR_PAD_H + 2);
    int px = (int)(br_pad_x - pad_w / 2.0f);
    if (px < 0) { px = 0; }
    if (px + pad_w > ST7735_WIDTH) { px = ST7735_WIDTH - pad_w; }
    st7735_draw_rect(px, BR_PAD_Y, pad_w, BR_PAD_H, WHITE);
    st7735_push_region((uint8_t)px, BR_PAD_Y, (uint8_t)(px + pad_w - 1), BR_PAD_Y + BR_PAD_H - 1);
    br_last_pad_x = br_pad_x;
}

static void breakout_redraw_ball(void)
{
    breakout_clear_rect((int)(br_last_ball_x - BR_BALL_R) - 1, (int)(br_last_ball_y - BR_BALL_R) - 1,
                        BR_BALL_R * 2 + 2, BR_BALL_R * 2 + 2);
    int bx = (int)(br_ball_x - BR_BALL_R);
    int by = (int)(br_ball_y - BR_BALL_R);
    st7735_draw_rect(bx, by, BR_BALL_R * 2, BR_BALL_R * 2, RED);
    int x0 = bx < 0 ? 0 : bx;
    int y0 = by < 0 ? 0 : by;
    int x1 = bx + BR_BALL_R * 2 - 1; if (x1 > ST7735_WIDTH - 1) { x1 = ST7735_WIDTH - 1; }
    int y1 = by + BR_BALL_R * 2 - 1; if (y1 > ST7735_HEIGHT - 1) { y1 = ST7735_HEIGHT - 1; }
    st7735_push_region((uint8_t)x0, (uint8_t)y0, (uint8_t)x1, (uint8_t)y1);
    br_last_ball_x = br_ball_x;
    br_last_ball_y = br_ball_y;
}

static void breakout_draw_hud(void)
{
    for (uint16_t y = 0U; y < 30U; ++y) {
        for (uint16_t x = 0U; x < ST7735_WIDTH; ++x) {
            g_frame[y][x] = BLACK;
        }
    }
    char buf[24];
    const char *label = "SCORE:";
    int n = 0;
    while (*label) {
        buf[n++] = *label++;
    }
    format_score(&buf[n], br_score);
    st7735_draw_text(2, 4, buf, WHITE);

    label = "LV:";
    n = 0;
    while (*label) {
        buf[n++] = *label++;
    }
    format_score(&buf[n], g_level[GAME_BREAKOUT]);
    st7735_draw_text(80, 4, buf, GREEN);

    st7735_push_region(0U, 0U, (uint8_t)(ST7735_WIDTH - 1U), 29U);
}

static void breakout_step(void)
{
    br_ball_x += br_vx;
    br_ball_y += br_vy;

    if (br_ball_x < BR_BALL_R) {
        br_ball_x = BR_BALL_R; br_vx = -br_vx;
    }
    if (br_ball_x > (ST7735_WIDTH - 1 - BR_BALL_R)) {
        br_ball_x = ST7735_WIDTH - 1 - BR_BALL_R; br_vx = -br_vx;
    }
    if (br_ball_y < (BR_BRICK_TOP - BR_BALL_R)) {
        br_ball_y = BR_BRICK_TOP - BR_BALL_R; br_vy = -br_vy;
    }

    int pad_hw = breakout_pad_half_w();
    if (br_ball_y > (BR_PAD_Y - BR_BALL_R) && br_vy > 0) {
        float pad_l = br_pad_x - pad_hw;
        float pad_r = br_pad_x + pad_hw;
        if (br_ball_x >= pad_l && br_ball_x <= pad_r) {
            br_ball_y = BR_PAD_Y - BR_BALL_R;
            br_vy = -br_vy;
            br_vx += (br_ball_x - br_pad_x) * 0.12f;
            buzzer_key_click();
        } else {
            br_over = true;
        }
    }

    for (int r = 0; r < 8; ++r) {
        for (int c = 0; c < BR_COLS; ++c) {
            if (!br_bricks[r][c]) {
                continue;
            }
            int bx = 2 + c * 16;
            int by = BR_BRICK_TOP + r * (BR_BRICK_H + BR_BRICK_GAP);
            if ((br_ball_x + BR_BALL_R >= bx) && (br_ball_x - BR_BALL_R <= bx + 14) &&
                (br_ball_y + BR_BALL_R >= by) && (br_ball_y - BR_BALL_R <= by + BR_BRICK_H)) {
                br_bricks[r][c] = 0;
                br_vy = -br_vy;
                br_score += 10;
                breakout_clear_rect(bx, by, 14, BR_BRICK_H);
                breakout_draw_hud();
                buzzer_collect();
            }
        }
    }
}

static void breakout_run(void)
{
    breakout_init_bricks();
    br_score = 0;
    br_over = false;
    br_pad_x = ST7735_WIDTH / 2.0f;
    br_ball_x = ST7735_WIDTH / 2.0f;
    br_ball_y = 90.0f;
    br_vx = (g_level[GAME_BREAKOUT] == 3) ? 1.6f : 1.1f;
    br_vy = (g_level[GAME_BREAKOUT] == 1) ? 1.3f : 1.7f;
    br_last_pad_x = br_pad_x;
    br_last_ball_x = br_ball_x;
    br_last_ball_y = br_ball_y;

    buzzer_start_game();
    breakout_draw_hud();
    breakout_draw_bricks_all();
    breakout_redraw_pad();
    breakout_redraw_ball();

    bool up_last = false, down_last = false, left_last = false, right_last = false;
    init_key_states(&up_last, &down_last, &left_last, &right_last);

    uint32_t last_step = HAL_GetTick();
    uint32_t last_move = HAL_GetTick();

    while (!br_over) {
        bool ev_up = key_event(BTN_UP_Pin, &up_last);
        bool ev_down = key_event(BTN_DOWN_Pin, &down_last);
        bool ev_left = key_event(BTN_LEFT_Pin, &left_last);
        bool ev_right = key_event(BTN_RIGHT_Pin, &right_last);
        if (ev_up || ev_down || ev_left || ev_right) {
            buzzer_key_click();
        }

        /* continuous pad movement while held */
        if (is_key_pressed(BTN_LEFT_Pin)) {
            br_pad_x -= 3.0f;
            if (br_pad_x < 10.0f) { br_pad_x = 10.0f; }
        }
        if (is_key_pressed(BTN_RIGHT_Pin)) {
            br_pad_x += 3.0f;
            if (br_pad_x > (ST7735_WIDTH - 10.0f)) { br_pad_x = ST7735_WIDTH - 10.0f; }
        }

        uint32_t now = HAL_GetTick();
        if ((now - last_move) >= 30U) {
            last_move = now;
            breakout_redraw_pad();
        }
        if ((now - last_step) >= 50U) {
            last_step = now;
            breakout_step();
            if (br_over) {
                break;
            }
            breakout_redraw_pad();
            breakout_redraw_ball();
        }

        delay_ms(5U);
    }

    score = br_score;
    show_game_over_screen();
}

static void run_selected_game(GameId id)
{
    switch (id) {
    case GAME_SNAKE:
        run_snake_game();
        break;
    case GAME_TETRIS:
        tetris_run();
        break;
    case GAME_BREAKOUT:
        breakout_run();
        break;
    default:
        break;
    }
}

static void st7735_init(void)
{
    st7735_reset();
    st7735_write_cmd(0x01U); delay_ms(120U);
    st7735_write_cmd(0x11U); delay_ms(120U);
    st7735_write_cmd(0xB1U); st7735_write_data(0x05U); st7735_write_data(0x3AU); st7735_write_data(0x3AU);
    st7735_write_cmd(0xB2U); st7735_write_data(0x05U); st7735_write_data(0x3AU); st7735_write_data(0x3AU);
    st7735_write_cmd(0xB3U); st7735_write_data(0x05U); st7735_write_data(0x3AU); st7735_write_data(0x3AU); st7735_write_data(0x05U); st7735_write_data(0x3AU); st7735_write_data(0x3AU);
    st7735_write_cmd(0xB4U); st7735_write_data(0x03U);
    st7735_write_cmd(0xC0U); st7735_write_data(0xA2U); st7735_write_data(0x02U); st7735_write_data(0x84U);
    st7735_write_cmd(0xC1U); st7735_write_data(0xC5U);
    st7735_write_cmd(0xC2U); st7735_write_data(0x0AU); st7735_write_data(0x00U);
    st7735_write_cmd(0xC3U); st7735_write_data(0x8AU); st7735_write_data(0x2AU);
    st7735_write_cmd(0xC4U); st7735_write_data(0x8AU); st7735_write_data(0xEEU);
    st7735_write_cmd(0xC5U); st7735_write_data(0x0FU);
    st7735_write_cmd(0x36U); st7735_write_data(ST7735_MADCTL_VALUE);
    st7735_write_cmd(0x13U); st7735_write_cmd(0x20U);
    st7735_write_cmd(0xE0U); st7735_write_data(0x02U); st7735_write_data(0x1CU); st7735_write_data(0x07U); st7735_write_data(0x12U); st7735_write_data(0x37U); st7735_write_data(0x32U); st7735_write_data(0x29U); st7735_write_data(0x2DU); st7735_write_data(0x29U); st7735_write_data(0x25U); st7735_write_data(0x2BU); st7735_write_data(0x39U); st7735_write_data(0x00U); st7735_write_data(0x01U); st7735_write_data(0x03U); st7735_write_data(0x10U);
    st7735_write_cmd(0xE1U); st7735_write_data(0x03U); st7735_write_data(0x1DU); st7735_write_data(0x07U); st7735_write_data(0x06U); st7735_write_data(0x2EU); st7735_write_data(0x2CU); st7735_write_data(0x29U); st7735_write_data(0x2DU); st7735_write_data(0x2EU); st7735_write_data(0x2EU); st7735_write_data(0x37U); st7735_write_data(0x3FU); st7735_write_data(0x00U); st7735_write_data(0x02U); st7735_write_data(0x10U);
    st7735_write_cmd(0x3AU); st7735_write_data(0x05U);
    st7735_write_cmd(0x29U); delay_ms(50U);
    st7735_write_cmd(0x2CU); st7735_clear(BLACK); st7735_push_buffer(); delay_ms(50U);
}

/* ---------------------------------------------------------------------------
 * SD card test: init + write/read-back self test shown on the LCD
 * ------------------------------------------------------------------------ */
static void sd_wait_any_key(void)
{
    bool up = false, down = false, left = false, right = false;
    wait_key_release();
    init_key_states(&up, &down, &left, &right);
    while (!any_key_event(&up, &down, &left, &right)) {
        delay_ms(30U);
    }
    wait_key_release();
}

static const char *sd_rw_err_str(int code)
{
    switch (code) {
    case 1:  return "CMD/ADDR ERR";
    case 2:  return "DATA CRC ERR";
    case 3:  return "DATA TIMEOUT";
    case 4:  return "RX FIFO OVER";
    case 5:  return "TX FIFO UNDER";
    case 6:  return "START BIT ERR";
    case 7:  return "CARD BUSY";
    default: return "UNKNOWN ERR";
    }
}

static void run_sd_test(void)
{
    st7735_clear(BLACK);
    st7735_draw_rect(0, 0, ST7735_WIDTH, 1, GRAY);
    st7735_draw_rect(0, ST7735_HEIGHT - 1, ST7735_WIDTH, 1, GRAY);
    st7735_draw_rect(0, 0, 1, ST7735_HEIGHT, GRAY);
    st7735_draw_rect(ST7735_WIDTH - 1, 0, 1, ST7735_HEIGHT, GRAY);

    st7735_draw_text_scaled(16, 8, "SD CARD", GREEN, 2U);
    st7735_draw_text(8, 34, "INIT...", WHITE);
    st7735_push_buffer();

    SD_CardInfo info;
    int ret = SD_Init(&info);
    if (ret != 0) {
        /* 首次失败后重试一次 (外设已复位, 排除偶发时序问题) */
        ret = SD_Init(&info);
    }
    if (ret != 0) {
        st7735_draw_text(8, 34, "INIT FAIL", RED);
        const char *err = SD_GetLastInitError();
        st7735_draw_text(8, 46, (err != NULL) ? err : "NO CARD / ERR", RED);

        /* 显示 ACMD41 读到的 OCR 原始值 (诊断用) */
        char ocr_line[16];
        uint32_t ocr = SD_GetLastOCR();
        ocr_line[0] = 'O';
        ocr_line[1] = 'C';
        ocr_line[2] = 'R';
        ocr_line[3] = ':';
        for (int i = 0; i < 8; ++i) {
            uint8_t nib = (uint8_t)((ocr >> (28U - 4U * (uint32_t)i)) & 0x0FU);
            ocr_line[4 + i] = (char)((nib < 10U) ? ('0' + nib) : ('A' + nib - 10U));
        }
        ocr_line[12] = '\0';
        st7735_draw_text(8, 58, ocr_line, WHITE);

        st7735_draw_text(8, 96, "PRESS ANY KEY", GRAY);
        st7735_push_buffer();
        sd_wait_any_key();
        return;
    }

    st7735_draw_text(8, 34, "INIT OK", GREEN);

    const char *type_s = (info.type == SD_TYPE_SDHC) ? "TYPE:SDHC/SDXC"
                       : (info.type == SD_TYPE_SDSC) ? "TYPE:SDSC"
                       : "TYPE:UNKNOWN";
    st7735_draw_text(8, 46, type_s, WHITE);

    char cap[32];
    memcpy(cap, "CAP: ", 5U);
    format_score(&cap[5], (int)info.capacity_mb);
    size_t clen = strlen(cap);
    cap[clen] = 'M';
    cap[clen + 1U] = 'B';
    cap[clen + 2U] = '\0';
    st7735_draw_text(8, 58, cap, WHITE);

    /* 写读回测试: 使用卡片最后一个扇区 (最不容易覆盖已有数据的位置) */
    uint32_t test_block = (info.blocks > 1U) ? (info.blocks - 1U) : 0U;

    static uint8_t sd_tx[SD_BLOCK_SIZE];
    static uint8_t sd_rx[SD_BLOCK_SIZE];
    for (uint32_t i = 0U; i < SD_BLOCK_SIZE; ++i) {
        sd_tx[i] = (uint8_t)(0xA0U + (i & 0x0FU));
    }
    memcpy(sd_tx, "STM32 SD CARD TEST", 18U);

    st7735_draw_text(8, 76, "WRITE...", WHITE);
    st7735_push_buffer();

    if (SD_WriteBlocks(test_block, sd_tx, 1U) != 0) {
        st7735_draw_text(8, 76, "WRITE FAIL", RED);
        st7735_draw_text(8, 88, sd_rw_err_str(SD_GetLastRWError()), WHITE);
        st7735_draw_text(8, 96, "PRESS ANY KEY", GRAY);
        st7735_push_buffer();
        sd_wait_any_key();
        return;
    }

    if (SD_ReadBlocks(test_block, sd_rx, 1U) != 0) {
        st7735_draw_text(8, 88, "READ FAIL", RED);
        st7735_draw_text(8, 100, sd_rw_err_str(SD_GetLastRWError()), WHITE);
        st7735_draw_text(8, 120, "PRESS ANY KEY", GRAY);
        st7735_push_buffer();
        sd_wait_any_key();
        return;
    }

    bool match = (memcmp(sd_tx, sd_rx, SD_BLOCK_SIZE) == 0);
    st7735_draw_text(8, 76, "WRITE OK", GREEN);
    st7735_draw_text(8, 88, match ? "READ OK" : "READ MISMATCH",
                     match ? GREEN : RED);

    if (match) {
        st7735_draw_text(8, 104, "DATA MATCH", GREEN);
    } else {
        st7735_draw_text(8, 104, "DATA ERROR", RED);

        /* 定位第一个不一致字节并显示: 偏移 + 写入值 + 读回值 */
        uint32_t off = 0U;
        while ((off < SD_BLOCK_SIZE) && (sd_tx[off] == sd_rx[off])) {
            ++off;
        }
        uint8_t wb = (off < SD_BLOCK_SIZE) ? sd_tx[off] : 0U;
        uint8_t rb = (off < SD_BLOCK_SIZE) ? sd_rx[off] : 0U;
        const char hexc[] = "0123456789ABCDEF";

        char dbg[24];
        dbg[0] = 'O';
        dbg[1] = ':';
        format_score(&dbg[2], (int)off);
        size_t n = strlen(dbg);
        dbg[n]     = ' ';
        dbg[n + 1] = 'W';
        dbg[n + 2] = ':';
        dbg[n + 3] = hexc[wb >> 4U];
        dbg[n + 4] = hexc[wb & 0x0FU];
        dbg[n + 5] = ' ';
        dbg[n + 6] = 'R';
        dbg[n + 7] = ':';
        dbg[n + 8] = hexc[rb >> 4U];
        dbg[n + 9] = hexc[rb & 0x0FU];
        dbg[n + 10] = '\0';
        st7735_draw_text(8, 116, dbg, WHITE);
    }

    st7735_draw_text(8, 132, "PRESS ANY KEY", GRAY);
    st7735_push_buffer();
    sd_wait_any_key();
}

/* ---------------------------------------------------------------------------
 * Photo browser: 列出 SD 卡根目录下的图片文件, 选择后解码显示
 * ------------------------------------------------------------------------ */
#define PHOTO_MAX_FILES 32
#define PHOTO_VISIBLE   5

static FAT_DIRENT g_photo_files[PHOTO_MAX_FILES];
static int       g_photo_count = 0;
static int       g_photo_sel = 0;
static FAT_FILE  g_photo_file;

/* 图片数据读取: 批量读 (fat_read_bytes 走 CMD18 多块), 大图打开更快。 */
static int photo_read(void *user, uint8_t *buf, int len)
{
    (void)user;
    return (int)fat_read_bytes(&g_photo_file, buf, (uint32_t)len);
}

static void photo_draw_list(void)
{
    st7735_clear(BLACK);
    st7735_draw_rect(0, 0, ST7735_WIDTH, 1, GRAY);
    st7735_draw_rect(0, ST7735_HEIGHT - 1, ST7735_WIDTH, 1, GRAY);
    st7735_draw_rect(0, 0, 1, ST7735_HEIGHT, GRAY);
    st7735_draw_rect(ST7735_WIDTH - 1, 0, 1, ST7735_HEIGHT, GRAY);

    st7735_draw_text16(48, 4, "相册", GREEN, 1U);

    char info[16];
    memcpy(info, "FILES:", 6U);
    format_score(&info[6], g_photo_count);
    st7735_draw_text(8, 26, info, GRAY);

    int top = g_photo_sel - PHOTO_VISIBLE + 1;
    if (top < 0) {
        top = 0;
    }

    for (int i = 0; i < PHOTO_VISIBLE; ++i) {
        int idx = top + i;
        if (idx >= g_photo_count) {
            break;
        }
        int y = 40 + i * 17;
        if (idx == g_photo_sel) {
            st7735_draw_rect(6, y - 1, 116, 17, GREEN);
            if (row_overflow(g_photo_files[idx].name)) {
                st7735_draw_text16(10 - g_scroll_off, y, g_photo_files[idx].name, BLACK, 1U);
            } else {
                st7735_draw_text16(10, y, g_photo_files[idx].name, BLACK, 1U);
            }
        } else {
            st7735_draw_text16(10, y, g_photo_files[idx].name, WHITE, 1U);
        }
    }

    char sz[16];
    memcpy(sz, "SIZE:", 5U);
    format_score(&sz[5], (int)(g_photo_files[g_photo_sel].size / 1024U));
    size_t szn = strlen(sz);
    sz[szn] = 'K';
    sz[szn + 1U] = 'B';
    sz[szn + 2U] = '\0';
    st7735_draw_text(8, 136, sz, WHITE);

    st7735_draw_text(4, 150, "RT OPEN", GRAY);
    st7735_draw_text(76, 150, "LF BACK", GRAY);
    st7735_push_buffer();
}

static void photo_hex_line(char *out, const uint8_t *b, int n)
{
    static const char hexc[] = "0123456789ABCDEF";
    int o = 0;
    for (int i = 0; i < n; ++i) {
        out[o++] = hexc[b[i] >> 4U];
        out[o++] = hexc[b[i] & 0x0FU];
        if (i < n - 1) {
            out[o++] = ' ';
        }
    }
    out[o] = '\0';
}

static void photo_show(const FAT_DIRENT *ent)
{
    if (fat_open(&g_photo_file, ent->start_cluster, ent->size) != 0) {
        st7735_clear(BLACK);
        st7735_draw_rect(0, 0, ST7735_WIDTH, 1, GRAY);
        st7735_draw_rect(0, ST7735_HEIGHT - 1, ST7735_WIDTH, 1, GRAY);
        st7735_draw_rect(0, 0, 1, ST7735_HEIGHT, GRAY);
        st7735_draw_rect(ST7735_WIDTH - 1, 0, 1, ST7735_HEIGHT, GRAY);
        st7735_draw_text_scaled(12, 36, "SD READ FAIL", RED, 2U);
        st7735_draw_text(8, 120, "PRESS ANY KEY", GRAY);
        st7735_push_buffer();
        sd_wait_any_key();
        return;
    }

    /* 读取文件头 16 字节并显示为十六进制 (诊断用, 确认 SD/FAT 读到的数据正确) */
    uint8_t dbg[16];
    int dbg_n = 0;
    while (dbg_n < 16) {
        uint8_t b;
        if (fat_read_byte(&g_photo_file, &b) != 0) {
            break;
        }
        dbg[dbg_n++] = b;
    }
    fat_rewind(&g_photo_file);

    /* 检测文件类型 (fat_rewind 后首扇区在 cache 中) */
    uint8_t m0 = g_photo_file.cache[0];
    uint8_t m1 = g_photo_file.cache[1];

    st7735_clear(BLACK);
    st7735_draw_rect(0, 0, ST7735_WIDTH, 1, GRAY);
    st7735_draw_rect(0, ST7735_HEIGHT - 1, ST7735_WIDTH, 1, GRAY);
    st7735_draw_rect(0, 0, 1, ST7735_HEIGHT, GRAY);
    st7735_draw_rect(ST7735_WIDTH - 1, 0, 1, ST7735_HEIGHT, GRAY);
    st7735_draw_text_scaled(8, 4, "OPENING", GREEN, 2U);
    st7735_draw_text16(8, 26, ent->name, WHITE, 1U);

    char sz[16];
    memcpy(sz, "SIZE:", 5U);
    format_score(&sz[5], (int)(ent->size / 1024U));
    size_t szn = strlen(sz);
    sz[szn] = 'K';
    sz[szn + 1U] = 'B';
    sz[szn + 2U] = '\0';
    st7735_draw_text(8, 38, sz, WHITE);

    char h1[40];
    char h2[40];
    int half = (dbg_n > 8) ? 8 : dbg_n;
    photo_hex_line(h1, dbg, half);
    photo_hex_line(h2, &dbg[half], dbg_n - half);
    st7735_draw_text(8, 56, h1, GRAY);
    st7735_draw_text(8, 68, h2, GRAY);
    st7735_draw_text(8, 100, "DECODING...", WHITE);
    st7735_push_buffer();

    /* 清屏为黑边 */
    memset(g_frame, 0, sizeof(g_frame));

    int ret;
    const char *err;
    if ((m0 == 0xFFU) && (m1 == 0xD8U)) {
        ret = jpeg_decode(&g_photo_file, photo_read,
                          &g_frame[0][0], ST7735_WIDTH, ST7735_HEIGHT);
        err = jpeg_get_last_error();
    } else if ((m0 == 'B') && (m1 == 'M')) {
        ret = bmp_decode(&g_photo_file, photo_read,
                         &g_frame[0][0], ST7735_WIDTH, ST7735_HEIGHT);
        err = bmp_get_last_error();
    } else {
        ret = -1;
        err = "UNSUPPORTED TYPE";
    }

    if (ret != 0) {
        st7735_clear(BLACK);
        st7735_draw_rect(0, 0, ST7735_WIDTH, 1, GRAY);
        st7735_draw_rect(0, ST7735_HEIGHT - 1, ST7735_WIDTH, 1, GRAY);
        st7735_draw_rect(0, 0, 1, ST7735_HEIGHT, GRAY);
        st7735_draw_rect(ST7735_WIDTH - 1, 0, 1, ST7735_HEIGHT, GRAY);
        st7735_draw_text_scaled(8, 36, "DECODE FAIL", RED, 2U);
        st7735_draw_text(8, 68, (err != NULL) ? err : "ERROR", WHITE);
        st7735_draw_text(8, 120, "PRESS ANY KEY", GRAY);
        st7735_push_buffer();
        sd_wait_any_key();
        return;
    }

    /* 成功: 在图片上叠加返回提示 */
    st7735_draw_text(2, 2, "ANY KEY BACK", GRAY);
    st7735_push_buffer();
    sd_wait_any_key();
}

static void run_photo(void)
{
    st7735_clear(BLACK);
    st7735_draw_rect(0, 0, ST7735_WIDTH, 1, GRAY);
    st7735_draw_rect(0, ST7735_HEIGHT - 1, ST7735_WIDTH, 1, GRAY);
    st7735_draw_rect(0, 0, 1, ST7735_HEIGHT, GRAY);
    st7735_draw_rect(ST7735_WIDTH - 1, 0, 1, ST7735_HEIGHT, GRAY);

    st7735_draw_text_scaled(24, 8, "PHOTO", GREEN, 2U);
    st7735_draw_text(8, 34, "SD INIT...", WHITE);
    st7735_push_buffer();

    SD_CardInfo info;
    int ret = SD_Init(&info);
    if (ret != 0) {
        ret = SD_Init(&info);   /* 重试一次 */
    }
    if (ret != 0) {
        st7735_draw_text(8, 34, "INIT FAIL", RED);
        st7735_draw_text(8, 46, "NO CARD / ERR", RED);
        st7735_draw_text(8, 96, "PRESS ANY KEY", GRAY);
        st7735_push_buffer();
        sd_wait_any_key();
        return;
    }

    if (fat_init() != 0) {
        st7735_draw_text(8, 34, "FAT INIT FAIL", RED);
        st7735_draw_text(8, 46, "NOT FAT32?", WHITE);
        st7735_draw_text(8, 96, "PRESS ANY KEY", GRAY);
        st7735_push_buffer();
        sd_wait_any_key();
        return;
    }

    g_photo_count = fat_list_images(g_photo_files, PHOTO_MAX_FILES);
    if (g_photo_count < 0) {
        st7735_draw_text(8, 34, "DIR READ FAIL", RED);
        st7735_draw_text(8, 96, "PRESS ANY KEY", GRAY);
        st7735_push_buffer();
        sd_wait_any_key();
        return;
    }
    if (g_photo_count == 0) {
        st7735_draw_text(8, 34, "NO IMAGE FOUND", RED);
        st7735_draw_text(8, 46, "PUT .JPG/.BMP", WHITE);
        st7735_draw_text(8, 58, "IN ROOT DIR", WHITE);
        st7735_draw_text(8, 96, "PRESS ANY KEY", GRAY);
        st7735_push_buffer();
        sd_wait_any_key();
        return;
    }

    g_photo_sel = 0;

    bool up, down, left, right;
    for (;;) {
        photo_draw_list();
        init_key_states(&up, &down, &left, &right);

        bool redraw = false;
        while (!redraw) {
            bool ev_up = key_event(BTN_UP_Pin, &up);
            bool ev_down = key_event(BTN_DOWN_Pin, &down);
            bool ev_left = key_event(BTN_LEFT_Pin, &left);
            bool ev_right = key_event(BTN_RIGHT_Pin, &right);

            if (ev_up && (g_photo_sel > 0)) {
                --g_photo_sel;
                g_scroll_off = 0;
                buzzer_key_click();
                redraw = true;
            } else if (ev_down && (g_photo_sel < (g_photo_count - 1))) {
                ++g_photo_sel;
                g_scroll_off = 0;
                buzzer_key_click();
                redraw = true;
            } else if (ev_right) {
                wait_key_release();
                buzzer_key_click();
                photo_show(&g_photo_files[g_photo_sel]);
                redraw = true;
            } else if (ev_left) {
                wait_key_release();
                buzzer_key_click();
                return;   /* 返回主菜单 */
            } else {
                /* 超长文件名滚动: 选中行未超长则快速循环, 否则滚动刷新 */
                const char *sel = g_photo_files[g_photo_sel].name;
                if (row_overflow(sel)) {
                    uint32_t now = HAL_GetTick();
                    if ((now - g_scroll_tick) >= 50U) {
                        g_scroll_tick = now;
                        g_scroll_off += 2;
                        if (g_scroll_off > (text16_width(sel) - LIST_ROW_W)) {
                            g_scroll_off = 0;
                        }
                        photo_draw_list();
                    }
                    delay_ms(30U);
                } else {
                    delay_ms(120U);
                }
                continue;
            }
            delay_ms(120U);
        }
    }
}

/* ---------------------------------------------------------------------------
 * Music player: 列出 SD 卡根目录下的 .WAV/.MP3, 选中后通过 PB7 蜂鸣器播放
 * ------------------------------------------------------------------------ */
#define MUSIC_MAX_FILES 32
#define MUSIC_VISIBLE   5

static FAT_DIRENT g_music_files[MUSIC_MAX_FILES];
static int       g_music_count = 0;
static int       g_music_sel = 0;
static FAT_FILE  g_music_file;

/* 判断扩展名是否为 MP3 (长文件名可能保留原始大小写) */
static bool music_is_mp3(const FAT_DIRENT *ent)
{
    size_t n = strlen(ent->name);
    if (n < 4U) {
        return false;
    }
    char a = ent->name[n - 3U];
    char b = ent->name[n - 2U];
    char c = ent->name[n - 1U];
    /* 大小写不敏感 */
    if (a >= 'a' && a <= 'z') a = (char)(a - 'a' + 'A');
    if (b >= 'a' && b <= 'z') b = (char)(b - 'a' + 'A');
    if (c >= 'a' && c <= 'z') c = (char)(c - 'a' + 'A');
    return (a == 'M') && (b == 'P') && (c == '3');
}

/* 判断文件是否为 FLAC (长名 .flac 或 8.3 短名 .FLA, 大小写不敏感) */
static bool music_is_flac(const FAT_DIRENT *ent)
{
    size_t n = strlen(ent->name);
    if (n < 5U) {
        return false;
    }
    char e[5];
    for (int i = 0; i < 4; ++i) {
        e[i] = ent->name[n - 4 + i];
    }
    e[4] = '\0';
    for (int i = 0; i < 4; ++i) {
        if (e[i] >= 'a' && e[i] <= 'z') e[i] = (char)(e[i] - 'a' + 'A');
    }
    if (strcmp(e, "FLAC") == 0) {
        return true;
    }
    /* 短名 fallback: ".FLA" (仅当长名截断为 "FLA" 时) */
    if (n == 4 && strcmp(e, "FLA.") == 0) {
        return true;
    }
    return false;
}

/* 音乐播放的控制检测 (边沿): UP=上一首 DN=下一首 RT=暂停 LF=退出 */
static bool g_music_up, g_music_dn, g_music_lf, g_music_rt;

static audio_ctrl music_stop_check(void)
{
    if (key_event(BTN_UP_Pin, &g_music_up)) {
        return AUDIO_CTRL_PREV;
    }
    if (key_event(BTN_DOWN_Pin, &g_music_dn)) {
        return AUDIO_CTRL_NEXT;
    }
    if (key_event(BTN_RIGHT_Pin, &g_music_rt)) {
        return AUDIO_CTRL_PAUSE;
    }
    if (key_event(BTN_LEFT_Pin, &g_music_lf)) {
        return AUDIO_CTRL_STOP;
    }
    return AUDIO_CTRL_NONE;
}

static void music_draw_list(void);
static int music_window_top(int sel)
{
    int top = sel - MUSIC_VISIBLE + 1;
    return (top < 0) ? 0 : top;
}

/* 取 s 的超宽截断前缀: 从开头逐字符累计, 超过 max_px 即停止, 输出到 out。
 * 在 UTF-8 字符边界截断, 避免切坏多字节汉字。 */
#define MUSIC_FIT_MAX 24
static void music_fit_prefix(const char *s, char *out, int max_px)
{
    int px = 0;
    const char *p = s;
    char *o = out;
    while (*p != '\0') {
        const char *start = p;
        uint32_t cp = utf8_next(&p);
        if (cp == 0U) {
            break;
        }
        px += 16;
        if (px > max_px) {
            break;
        }
        while (start < p) {
            *o++ = *start++;
        }
    }
    *o = '\0';
}

/* 重绘列表的一行并推送该行区域。selected=选中(绿底黑字, 可滚动),
 * 否则普通(黑底白字, 超长名只显示前缀, 避免整屏重绘时逐个读 SD 卡顿)。 */
static void music_draw_row(int idx, bool selected)
{
    int top = music_window_top(g_music_sel);
    int i = idx - top;
    if ((i < 0) || (i >= MUSIC_VISIBLE) || (idx >= g_music_count)) {
        return;
    }
    int y = 40 + i * 17;
    const char *name = g_music_files[idx].name;
    bool over = row_overflow(name);

    if (selected) {
        st7735_draw_rect(6, y - 1, 116, 17, GREEN);
        if (over) {
            st7735_draw_text16(10 - g_scroll_off, y, name, BLACK, 1U);
        } else {
            st7735_draw_text16(10, y, name, BLACK, 1U);
        }
    } else {
        st7735_draw_rect(6, y - 1, 116, 17, BLACK);
        if (over) {
            char tmp[MUSIC_FIT_MAX];
            music_fit_prefix(name, tmp, LIST_ROW_W);
            st7735_draw_text16(10, y, tmp, WHITE, 1U);
        } else {
            st7735_draw_text16(10, y, name, WHITE, 1U);
        }
    }
    st7735_push_region(6, (uint8_t)(y - 1), 121, (uint8_t)(y + 15));
}

/* 选择由 old 变为 new: 窗口未滚动时只局部重绘两行 (避免整屏重绘卡顿),
 * 否则退回全屏重绘。 */
static void music_switch_sel(int old_sel, int new_sel)
{
    if (music_window_top(old_sel) == music_window_top(new_sel) &&
        old_sel < g_music_count && new_sel < g_music_count) {
        music_draw_row(old_sel, false);
        music_draw_row(new_sel, true);
    } else {
        music_draw_list();
    }
}

static void music_draw_list(void)
{
    st7735_clear(BLACK);
    st7735_draw_rect(0, 0, ST7735_WIDTH, 1, GRAY);
    st7735_draw_rect(0, ST7735_HEIGHT - 1, ST7735_WIDTH, 1, GRAY);
    st7735_draw_rect(0, 0, 1, ST7735_HEIGHT, GRAY);
    st7735_draw_rect(ST7735_WIDTH - 1, 0, 1, ST7735_HEIGHT, GRAY);

    st7735_draw_text16(48, 4, "音乐", GREEN, 1U);

    char info[16];
    memcpy(info, "AUDIO:", 6U);
    format_score(&info[6], g_music_count);
    st7735_draw_text(8, 26, info, GRAY);

    int top = music_window_top(g_music_sel);
    for (int i = 0; i < MUSIC_VISIBLE; ++i) {
        int idx = top + i;
        if (idx >= g_music_count) {
            break;
        }
        music_draw_row(idx, (idx == g_music_sel));
    }

    st7735_draw_text(4, 150, "RT PLAY", GRAY);
    st7735_draw_text(76, 150, "LF BACK", GRAY);
    st7735_push_buffer();
}

/* ============================ 播放界面 ============================ */
/* 播放界面固定分区 (128x160, 互不重叠, 每行 8px/16px 字号以保证完整显示):
 *   y 4..20   播放/暂停 状态        (scale2, 16px)
 *   y 22..38  歌名滚动               (16px)
 *   y 42..45  进度条轨道+进度        (4px)
 *   y 47..55  时长  mm:ss/mm:ss      (8px)
 *   y 63..70  格式信息 1 (RATE/MP3)  (8px)
 *   y 71..78  格式信息 2 (CH/B)      (8px)
 *   y 79..86  音量  VOL:xxx%         (8px)
 *   y 95..102 操作提示 1             (8px)
 *   y 112..119 操作提示 2            (8px)
 * 刷新策略: 只在值变化时重绘对应分区并 push_region, 不做全屏刷新。 */
#define UI_TITLE_Y  4
#define UI_SONG_Y   22
#define UI_BAR_Y    42
#define UI_TIME_Y   47
#define UI_INFO1_Y  63
#define UI_INFO2_Y  71
#define UI_VOL_Y    79
#define UI_HINT_Y   95
#define UI_HINT2_Y  112

static const char *g_play_name = NULL;
static char        g_play_info1[24];
static char        g_play_info2[24];
static int         g_play_scroll = 0;
static uint32_t    g_play_scroll_tick = 0;

/* 动态值去重缓存 */
static bool        g_ui_paused_last = false;
static uint32_t    g_ui_vol_last = 0xFFFFFFFFU;
static char        g_ui_time_last[16];

/* 毫秒 -> "mm:ss" (5 字符 + '\0'), 超 99:59 封顶 */
static void fmt_mmss(uint32_t ms, char *out)
{
    uint32_t s = ms / 1000U;
    if (s > 5999U) {
        s = 5999U;
    }
    out[0] = (char)('0' + (s / 600U) % 10U);
    out[1] = (char)('0' + (s / 60U) % 10U);
    out[2] = ':';
    out[3] = (char)('0' + (s % 60U) / 10U);
    out[4] = (char)('0' + (s % 60U) % 10U);
    out[5] = '\0';
}

/* 一次性绘制静态部分 (边框/歌名/进度轨道/格式信息/提示), 开播前调用一次 */
static void music_play_ui_static(void)
{
    st7735_clear(BLACK);
    st7735_draw_rect(0, 0, ST7735_WIDTH, 1, GRAY);
    st7735_draw_rect(0, ST7735_HEIGHT - 1, ST7735_WIDTH, 1, GRAY);
    st7735_draw_rect(0, 0, 1, ST7735_HEIGHT, GRAY);
    st7735_draw_rect(ST7735_WIDTH - 1, 0, 1, ST7735_HEIGHT, GRAY);

    g_ui_paused_last = false;
    g_ui_vol_last = 0xFFFFFFFFU;
    g_ui_time_last[0] = '\0';

    st7735_draw_text_scaled(6, UI_TITLE_Y, "PLAYING", GREEN, 2U);
    st7735_draw_text16(6, UI_SONG_Y, g_play_name, WHITE, 1U);
    st7735_draw_rect(6, UI_BAR_Y, 116, 4, GRAY);           /* 进度轨道 */
    st7735_draw_text(6, UI_TIME_Y, "00:00/--:--", WHITE);
    if (g_play_info1[0] != '\0') {
        st7735_draw_text(6, UI_INFO1_Y, g_play_info1, WHITE);
    }
    if (g_play_info2[0] != '\0') {
        st7735_draw_text(6, UI_INFO2_Y, g_play_info2, WHITE);
    }
    st7735_draw_text(6, UI_VOL_Y, "VOL :   0%", WHITE);
    st7735_draw_text(6, UI_HINT_Y, "UP PV DN NX RT PS", GRAY);
    st7735_draw_text(6, UI_HINT2_Y, "LF : BACK", GRAY);
    st7735_push_buffer();
}

/* 播放期间每 ~200ms 回调: 仅刷新变化的动态分区 */
static void music_play_ui(void)
{
    uint32_t now = HAL_GetTick();
    if ((now - g_play_scroll_tick) < 200U) {
        return;
    }
    g_play_scroll_tick = now;

    /* 1) 播放/暂停状态 (变化才重绘) */
    bool paused = audio_is_paused();
    if (paused != g_ui_paused_last) {
        g_ui_paused_last = paused;
        st7735_draw_rect(0, 3, ST7735_WIDTH, 18, BLACK);
        st7735_draw_text_scaled(6, UI_TITLE_Y,
                                paused ? "PAUSED" : "PLAYING",
                                paused ? YELLOW : GREEN, 2U);
        st7735_push_region(0, 3, ST7735_WIDTH - 1, 20);
    }

    /* 2) 歌名滚动 (超长才滚动, 且仅在滚动时刷新该行) */
    int w = 0;
    if (g_play_name != NULL) {
        w = text16_width(g_play_name);
        if (w > LIST_ROW_W) {
            g_play_scroll += 2;
            if (g_play_scroll > (w - LIST_ROW_W)) {
                g_play_scroll = 0;
            }
            st7735_draw_rect(0, UI_SONG_Y - 1, ST7735_WIDTH, 18, BLACK);
            st7735_draw_text16(6 - g_play_scroll, UI_SONG_Y, g_play_name, WHITE, 1U);
            st7735_push_region(0, UI_SONG_Y - 1, ST7735_WIDTH - 1, UI_SONG_Y + 16);
        }
    }

    /* 3) 进度条 + 时长 (每拍都更新, 只推小分区) */
    uint32_t el = audio_elapsed_ms();
    uint32_t tot = audio_total_ms();
    int pct = 0;
    if (tot > 0U) {
        pct = (int)(el * 100ULL / tot);
        if (pct > 100) pct = 100;
    }
    st7735_draw_rect(6, UI_BAR_Y, 116, 4, GRAY);
    int wbar = (116 * pct) / 100;
    if (wbar > 0) {
        st7735_draw_rect(6, UI_BAR_Y, wbar, 4, GREEN);
    }
    st7735_push_region(0, UI_BAR_Y, ST7735_WIDTH - 1, UI_BAR_Y + 3);

    char t[16];
    fmt_mmss(el, t);
    size_t n = strlen(t);
    t[n++] = '/';
    if (tot > 0U) {
        fmt_mmss(tot, &t[n]);
    } else {
        t[n++] = '-'; t[n++] = '-'; t[n++] = ':';
        t[n++] = '-'; t[n++] = '-'; t[n] = '\0';
    }
    if (strcmp(t, g_ui_time_last) != 0) {
        size_t tl = strlen(t);
        memcpy(g_ui_time_last, t, tl + 1U);
        st7735_draw_rect(0, UI_TIME_Y - 1, ST7735_WIDTH, 10, BLACK);
        st7735_draw_text(6, UI_TIME_Y, t, WHITE);
        st7735_push_region(0, UI_TIME_Y - 1, ST7735_WIDTH - 1, UI_TIME_Y + 8);
    }

    /* 4) 音量 (变化才重绘) */
    vol_poll();
    if (g_vol_pct != g_ui_vol_last) {
        g_ui_vol_last = g_vol_pct;
        char vbuf[16];
        memcpy(vbuf, "VOL : ", 6U);
        vbuf[6] = (char)('0' + (g_vol_pct / 100U) % 10U);
        vbuf[7] = (char)('0' + (g_vol_pct / 10U) % 10U);
        vbuf[8] = (char)('0' + g_vol_pct % 10U);
        vbuf[9] = '%';
        vbuf[10] = '\0';
        st7735_draw_rect(0, UI_VOL_Y - 1, ST7735_WIDTH, 10, BLACK);
        st7735_draw_text(6, UI_VOL_Y, vbuf, WHITE);
        st7735_push_region(0, UI_VOL_Y - 1, ST7735_WIDTH - 1, UI_VOL_Y + 8);
    }
}

static audio_ctrl music_play(const FAT_DIRENT *ent)
{
    if (fat_open(&g_music_file, ent->start_cluster, ent->size) != 0) {
        st7735_clear(BLACK);
        st7735_draw_rect(0, 0, ST7735_WIDTH, 1, GRAY);
        st7735_draw_rect(0, ST7735_HEIGHT - 1, ST7735_WIDTH, 1, GRAY);
        st7735_draw_rect(0, 0, 1, ST7735_HEIGHT, GRAY);
        st7735_draw_rect(ST7735_WIDTH - 1, 0, 1, ST7735_HEIGHT, GRAY);
        st7735_draw_text_scaled(12, 36, "SD READ FAIL", RED, 2U);
        st7735_draw_text(8, 120, "PRESS ANY KEY", GRAY);
        st7735_push_buffer();
        sd_wait_any_key();
        return AUDIO_CTRL_STOP;
    }

    if (music_is_flac(ent)) {
        /* FLAC 播放界面 (静态部分由 music_play_ui_static 绘制) */
        memcpy(g_play_info1, "FLAC (dr_flac)", sizeof("FLAC (dr_flac)"));
        g_play_info2[0] = '\0';
        g_play_name = ent->name;
        g_play_scroll = 0;
        music_play_ui_static();

        /* 种子化边沿检测, 防止按键残留导致立即停止 */
        init_key_states(&g_music_up, &g_music_dn, &g_music_lf, &g_music_rt);
        audio_set_ui_cb(music_play_ui);
        audio_ctrl result = flac_play(&g_music_file, music_stop_check);
        audio_deinit();
        audio_set_ui_cb(NULL);
        g_play_name = NULL;

        if (flac_open_failed) {
            /* 打开失败(典型: FLAC 块过大超出解码池), 明确提示而非闪退回列表 */
            st7735_clear(BLACK);
            st7735_draw_rect(0, 0, ST7735_WIDTH, 1, GRAY);
            st7735_draw_rect(0, ST7735_HEIGHT - 1, ST7735_WIDTH, 1, GRAY);
            st7735_draw_rect(0, 0, 1, ST7735_HEIGHT, GRAY);
            st7735_draw_rect(ST7735_WIDTH - 1, 0, 1, ST7735_HEIGHT, GRAY);
            st7735_draw_text_scaled(8, 30, "FLAC BLOCK", RED, 2U);
            st7735_draw_text_scaled(24, 56, "TOO BIG", RED, 2U);
            st7735_draw_text(8, 96, "RE-ENCODE", GRAY);
            st7735_draw_text(8, 112, "BLOCK=4096", GRAY);
            st7735_draw_text(8, 136, "PRESS ANY KEY", GRAY);
            st7735_push_buffer();
            sd_wait_any_key();
            return AUDIO_CTRL_STOP;
        }

        /* 若 return 与进入前一致(STOP)且实际是解析失败, 播放界面会被覆盖;
           因无法区分, 这里不重复报错, 直接返回切割下一首逻辑照常。 */
        wait_key_release();
        return result;
    }

    if (music_is_mp3(ent)) {
        /* MP3 播放界面 (静态部分由 music_play_ui_static 绘制) */
        memcpy(g_play_info1, "MP3 (minimp3)", sizeof("MP3 (minimp3)"));
        g_play_info2[0] = '\0';
        g_play_name = ent->name;
        g_play_scroll = 0;
        music_play_ui_static();

        /* 种子化边沿检测, 防止按键残留导致立即停止 */
        init_key_states(&g_music_up, &g_music_dn, &g_music_lf, &g_music_rt);
        audio_set_ui_cb(music_play_ui);
        audio_ctrl result = mp3_play(&g_music_file, music_stop_check);
        audio_deinit();
        audio_set_ui_cb(NULL);
        g_play_name = NULL;

        wait_key_release();
        return result;
    }

    WAV_INFO winfo;
    int rc = wav_parse(&g_music_file, &winfo);
    if (rc != 0) {
        st7735_clear(BLACK);
        st7735_draw_rect(0, 0, ST7735_WIDTH, 1, GRAY);
        st7735_draw_rect(0, ST7735_HEIGHT - 1, ST7735_WIDTH, 1, GRAY);
        st7735_draw_rect(0, 0, 1, ST7735_HEIGHT, GRAY);
        st7735_draw_rect(ST7735_WIDTH - 1, 0, 1, ST7735_HEIGHT, GRAY);
        st7735_draw_text_scaled(12, 36, "BAD WAV", RED, 2U);
        st7735_draw_text(8, 68, rc == -2 ? "NOT PCM" : "NOT WAV", WHITE);
        st7735_draw_text(8, 120, "PRESS ANY KEY", GRAY);
        st7735_push_buffer();
        sd_wait_any_key();
        return AUDIO_CTRL_STOP;
    }

    /* 播放界面静态信息 */
    memcpy(g_play_info1, "RATE:", 5U);
    format_score(&g_play_info1[5], (int)winfo.sample_rate);
    {
        size_t rn = strlen(g_play_info1);
        memcpy(&g_play_info1[rn], "Hz", 2U);
        g_play_info1[rn + 2U] = '\0';
    }
    memcpy(g_play_info2, "CH:", 3U);
    g_play_info2[3] = (char)('0' + winfo.channels);
    g_play_info2[4] = ' ';
    g_play_info2[5] = 'B';
    g_play_info2[6] = ':';
    format_score(&g_play_info2[7], (int)winfo.bits_per_sample);

    g_play_name = ent->name;
    g_play_scroll = 0;
    music_play_ui_static();

    /* 种子化边沿检测, 防止按键残留导致立即停止 */
    init_key_states(&g_music_up, &g_music_dn, &g_music_lf, &g_music_rt);
    audio_set_ui_cb(music_play_ui);
    audio_ctrl result = wav_play(&g_music_file, &winfo, music_stop_check);
    audio_deinit();
    audio_set_ui_cb(NULL);
    g_play_name = NULL;

    wait_key_release();
    return result;
}

static void run_music(void)
{
    st7735_clear(BLACK);
    st7735_draw_rect(0, 0, ST7735_WIDTH, 1, GRAY);
    st7735_draw_rect(0, ST7735_HEIGHT - 1, ST7735_WIDTH, 1, GRAY);
    st7735_draw_rect(0, 0, 1, ST7735_HEIGHT, GRAY);
    st7735_draw_rect(ST7735_WIDTH - 1, 0, 1, ST7735_HEIGHT, GRAY);

    st7735_draw_text_scaled(22, 8, "MUSIC", GREEN, 2U);
    st7735_draw_text(8, 34, "SD INIT...", WHITE);
    st7735_push_buffer();

    SD_CardInfo info;
    int ret = SD_Init(&info);
    if (ret != 0) {
        ret = SD_Init(&info);   /* 重试一次 */
    }
    if (ret != 0) {
        st7735_draw_text(8, 34, "INIT FAIL", RED);
        st7735_draw_text(8, 96, "PRESS ANY KEY", GRAY);
        st7735_push_buffer();
        sd_wait_any_key();
        return;
    }

    if (fat_init() != 0) {
        st7735_draw_text(8, 34, "FAT INIT FAIL", RED);
        st7735_draw_text(8, 96, "PRESS ANY KEY", GRAY);
        st7735_push_buffer();
        sd_wait_any_key();
        return;
    }

    g_music_count = fat_list_audio(g_music_files, MUSIC_MAX_FILES);
    if (g_music_count < 0) {
        st7735_draw_text(8, 34, "DIR READ FAIL", RED);
        st7735_draw_text(8, 96, "PRESS ANY KEY", GRAY);
        st7735_push_buffer();
        sd_wait_any_key();
        return;
    }
    if (g_music_count == 0) {
        st7735_draw_text(8, 34, "NO AUDIO FOUND", RED);
        st7735_draw_text(8, 46, "PUT WAV/MP3", WHITE);
        st7735_draw_text(8, 58, "IN ROOT", WHITE);
        st7735_draw_text(8, 96, "PRESS ANY KEY", GRAY);
        st7735_push_buffer();
        sd_wait_any_key();
        return;
    }

    g_music_sel = 0;

    bool up, down, left, right;
    for (;;) {
        music_draw_list();
        init_key_states(&up, &down, &left, &right);

        bool redraw = false;
        while (!redraw) {
            bool ev_up = key_event(BTN_UP_Pin, &up);
            bool ev_down = key_event(BTN_DOWN_Pin, &down);
            bool ev_left = key_event(BTN_LEFT_Pin, &left);
            bool ev_right = key_event(BTN_RIGHT_Pin, &right);

            if (ev_up && (g_music_sel > 0)) {
                int old_sel = g_music_sel;
                --g_music_sel;
                g_scroll_off = 0;
                buzzer_key_click();
                music_switch_sel(old_sel, g_music_sel);
                delay_ms(60U);
                continue;
            } else if (ev_down && (g_music_sel < (g_music_count - 1))) {
                int old_sel = g_music_sel;
                ++g_music_sel;
                g_scroll_off = 0;
                buzzer_key_click();
                music_switch_sel(old_sel, g_music_sel);
                delay_ms(60U);
                continue;
            } else if (ev_right) {
                wait_key_release();
                buzzer_key_click();
                /* 播放 + 自动连播: AUDIO_CTRL_NONE=自然播完→自动切下一首,
                   UP/DN 手动切歌, LF=退出 */
                for (;;) {
                    audio_ctrl r = music_play(&g_music_files[g_music_sel]);
                    if (r == AUDIO_CTRL_NEXT || r == AUDIO_CTRL_NONE) {
                        g_music_sel = (g_music_sel + 1) % g_music_count;   /* 连播下一首 */
                    } else if (r == AUDIO_CTRL_PREV) {
                        g_music_sel = (g_music_sel - 1 + g_music_count) % g_music_count;
                    } else {
                        break;   /* AUDIO_CTRL_STOP = 退出播放 */
                    }
                }
                redraw = true;
            } else if (ev_left) {
                wait_key_release();
                buzzer_key_click();
                return;   /* 返回主菜单 */
            } else {
                const char *sel = g_music_files[g_music_sel].name;
                if (row_overflow(sel)) {
                    uint32_t now = HAL_GetTick();
                    if ((now - g_scroll_tick) >= 50U) {
                        g_scroll_tick = now;
                        g_scroll_off += 2;
                        if (g_scroll_off > (text16_width(sel) - LIST_ROW_W)) {
                            g_scroll_off = 0;
                        }
                        music_draw_row(g_music_sel, true);
                    }
                    delay_ms(30U);
                } else {
                    delay_ms(120U);
                }
                continue;
            }
            delay_ms(120U);
        }
    }
}

/* ---------------------------------------------------------------------------
 * Key test: 实时显示四个按键的电平, 用于定位按键接线/硬件问题
 * ------------------------------------------------------------------------ */
static void run_key_test(void)
{
    st7735_clear(BLACK);
    st7735_draw_rect(0, 0, ST7735_WIDTH, 1, GRAY);
    st7735_draw_rect(0, ST7735_HEIGHT - 1, ST7735_WIDTH, 1, GRAY);
    st7735_draw_rect(0, 0, 1, ST7735_HEIGHT, GRAY);
    st7735_draw_rect(ST7735_WIDTH - 1, 0, 1, ST7735_HEIGHT, GRAY);
    st7735_draw_text_scaled(20, 8, "KEY TEST", GREEN, 2U);
    st7735_draw_text(8, 120, "PRESS RIGHT TO EXIT", GRAY);
    st7735_push_buffer();

    bool right_last = false;
    right_last = is_key_pressed(BTN_RIGHT_Pin);

    char line[24];
    while (1) {
        bool u = is_key_pressed(BTN_UP_Pin);
        bool d = is_key_pressed(BTN_DOWN_Pin);
        bool l = is_key_pressed(BTN_LEFT_Pin);
        bool r = is_key_pressed(BTN_RIGHT_Pin);

        /* UP/DN 一行 */
        line[0] = 'U'; line[1] = 'P'; line[2] = ' '; line[3] = u ? '1' : '0';
        line[4] = ' '; line[5] = ' '; line[6] = ' '; line[7] = ' '; line[8] = ' '; line[9] = ' ';
        line[10] = 'D'; line[11] = 'N'; line[12] = ' '; line[13] = d ? '1' : '0';
        line[14] = '\0';
        st7735_draw_text(8, 42, line, WHITE);

        /* LEFT/RIGHT 一行 */
        line[0] = 'L'; line[1] = 'F'; line[2] = ' '; line[3] = l ? '1' : '0';
        line[4] = ' '; line[5] = ' '; line[6] = ' '; line[7] = ' '; line[8] = ' '; line[9] = ' ';
        line[10] = 'R'; line[11] = 'T'; line[12] = ' '; line[13] = r ? '1' : '0';
        line[14] = '\0';
        st7735_draw_text(8, 64, line, WHITE);

        st7735_push_buffer();

        if (key_event(BTN_RIGHT_Pin, &right_last)) {
            buzzer_key_click();
            break;
        }
        delay_ms(50U);
    }
    wait_key_release();
}

void user_main(void)
{
    bool up_last, down_last, left_last, right_last;
    board_init();
    st7735_init();
    gpio_write(GPIOB, ST7735_BLK_Pin, GPIO_PIN_SET);
    st7735_clear(BLACK);
    st7735_push_buffer();
    delay_ms(300U);
    font_init();   /* 打开 SD 上的字库点阵文件 (若插卡且有 FONT16.BIN) */
    audio_set_level_cb(ambient_update);   /* 氛围灯随音乐 */

    while (1) {
        /* ---- Level 1: game selection ---- */
        draw_main_menu();
        init_key_states(&up_last, &down_last, &left_last, &right_last);

        while (1) {
            bool ev_up = key_event(BTN_UP_Pin, &up_last);
            bool ev_down = key_event(BTN_DOWN_Pin, &down_last);
            bool ev_left = key_event(BTN_LEFT_Pin, &left_last);
            bool ev_right = key_event(BTN_RIGHT_Pin, &right_last);

            if (ev_up && (g_sel_item > 0)) {
                --g_sel_item;
                buzzer_key_click();
                draw_main_menu();
            } else if (ev_down && (g_sel_item < (MENU_ITEM_COUNT - 1))) {
                ++g_sel_item;
                buzzer_key_click();
                draw_main_menu();
            } else if (ev_left || ev_right) {
                buzzer_key_click();
                break;   /* enter selection */
            }
            delay_ms(120U);
        }
        wait_key_release();

        /* ---- SD card test entry (no difficulty setting) ---- */
        if (g_sel_item == (int)GAME_COUNT) {
            run_sd_test();
            continue;   /* back to main menu */
        }

        /* ---- Photo viewer entry ---- */
        if (g_sel_item == (int)GAME_COUNT + 1) {
            run_photo();
            continue;   /* back to main menu */
        }

        /* ---- Music player entry ---- */
        if (g_sel_item == (int)GAME_COUNT + 2) {
            run_music();
            continue;   /* back to main menu */
        }

        /* ---- Key test entry ---- */
        if (g_sel_item == (int)GAME_COUNT + 3) {
            run_key_test();
            continue;   /* back to main menu */
        }

        /* ---- Level 2: difficulty setting ---- */
        draw_level_menu((GameId)g_sel_item);
        init_key_states(&up_last, &down_last, &left_last, &right_last);

        while (1) {
            bool ev_up = key_event(BTN_UP_Pin, &up_last);
            bool ev_down = key_event(BTN_DOWN_Pin, &down_last);
            bool ev_left = key_event(BTN_LEFT_Pin, &left_last);
            bool ev_right = key_event(BTN_RIGHT_Pin, &right_last);

            if (ev_up && (g_level[g_sel_item] < 3)) {
                g_level[g_sel_item]++;
                buzzer_key_click();
                draw_level_menu((GameId)g_sel_item);
            } else if (ev_down && (g_level[g_sel_item] > 1)) {
                g_level[g_sel_item]--;
                buzzer_key_click();
                draw_level_menu((GameId)g_sel_item);
            } else if (ev_left) {
                buzzer_key_click();
                break;   /* back to game selection */
            } else if (ev_right) {
                wait_key_release();
                buzzer_key_click();
                run_selected_game((GameId)g_sel_item);
                break;   /* back to game selection after game over */
            }
            delay_ms(120U);
        }
        wait_key_release();
    }
}
