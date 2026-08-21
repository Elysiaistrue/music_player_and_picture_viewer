/*
 * wav_player.c - 音频播放引擎 + WAV (PCM) 音源
 *
 * 播放引擎: 板载双通道 DAC (PA4=DAC1_OUT 左声道, PA5=DAC2_OUT 右声道),
 *           TIM6 8kHz 中断把交织立体声采样写入 DAC, 经 RC 低通进 3.5mm 座。
 *           无锁单生产者/单消费者环形缓冲。
 * WAV: 支持 8/16-bit 单/双声道 PCM, 自动降采样到 8kHz。
 */

#include "wav_player.h"

#include "main.h"

#include <string.h>

/* 音频环形缓冲: 放大到 32KB (2^15, 8kHz*2ch = 16KB/s 下约 2s)。
 * 放在 CCMRAM(64KB, 空闲) 以避开已占用 92% 的主 RAM; 本缓冲仅被 CPU 读写
 * (轮询读盘写入 + TIM6 中断读出), 无 DMA 访问, CCMRAM 完全安全。
 * 深度越大, 越能吸收大文件/碎片簇带来的 SD 读取尖峰, 避免下溢卡顿。 */
#define AUDIO_BUF_SIZE 32768  /* 环形缓冲字节数 (8kHz 下约 2s, 2 的幂便于取模) */
#define AUDIO_CHUNK    512    /* 主循环每次填充的字节数 */

/* 放置到 CCMRAM (0x10000000), 由链接脚本 .ccmram 段承载 */
#define __CCM __attribute__((section(".ccmram")))

static volatile uint8_t  g_buf[AUDIO_BUF_SIZE] __CCM;
static volatile uint16_t g_read;    /* ISR 读下标 (仅 ISR 写) */
static volatile uint16_t g_write;   /* 主循环写下标 (仅主循环写) */
static volatile bool     g_playing;
static volatile int      g_rb_last = 0;   /* 最近一次批量读回读字节 (诊断用) */
static volatile uint32_t g_fill_total = 0; /* 累计写入环形缓冲字节 */
static volatile uint32_t g_fill_calls = 0; /* 累计 fill 调用次数 */

static uint8_t g_tmp[AUDIO_CHUNK];

static audio_level_fn g_level_cb = NULL;   /* 电平回调 (氛围灯) */
static audio_ui_fn    g_ui_cb = NULL;      /* UI 回调 (歌名滚动) */

void audio_set_level_cb(audio_level_fn cb)
{
    g_level_cb = cb;
}

void audio_set_ui_cb(audio_ui_fn cb)
{
    g_ui_cb = cb;
}

/* 计算 8-bit 采样峰值 (0-255), 供电平回调 */
static int audio_peak(const uint8_t *buf, int n)
{
    int peak = 0;
    for (int i = 0; i < n; ++i) {
        int v = (int)buf[i] - 128;
        if (v < 0) v = -v;
        if (v > peak) peak = v;
    }
    return peak * 2;   /* 0-255 */
}

/* ------------------------------------------------------------------ */
/* 播放引擎 (板载双 DAC, PA4=左 PA5=右)                                */
/* ------------------------------------------------------------------ */
/* DAC 12-bit 输出两端存在非线性区, 将采样限制在 [300,3000] 安全带内,
   避开两端饱和, 减轻人声发破/嘶哑。此区中点 1650 作为静音电平。 */
#define DAC_LO  300U
#define DAC_HI  3000U
#define DAC_MID 1650U   /* (LO+HI)/2, 静音 */

static volatile uint32_t g_volume = 256;  /* 音量 0..256, 256=全量 (=×1.0) */

/* 把 8-bit 采样线性映射到 [300,3000], 再按 g_volume 向中点 1650 收缩
 * (0=静音, 256=全量)。v = 0..4080 --映射--> LO..HI。 */
static uint32_t dac_map(uint8_t s)
{
    uint32_t v = ((uint32_t)s) << 4U;                    /* 0..4080 */
    uint32_t mapped = DAC_LO + (v * (DAC_HI - DAC_LO)) / 4080U;  /* 300..3000 */
    int32_t diff = (int32_t)mapped - (int32_t)DAC_MID;   /* 相对中点的偏移 */
    diff = (diff * (int32_t)g_volume) >> 8;              /* 音量收缩 */
    return (uint32_t)((int32_t)DAC_MID + diff);
}

void audio_set_volume(uint32_t vol)
{
    if (vol > 256U) {
        vol = 256U;
    }
    g_volume = vol;
}

static void dac_mute(void)
{
    DAC->DHR12R1 = DAC_MID;
    DAC->DHR12R2 = DAC_MID;
}

/*
 * DAC 输出走 DMA: TIM6 更新事件按采样率触发双 DAC, DAC1 的 DMA 请求驱动
 * DMA1 Stream5 Ch7 把预映射的 32-bit DHR12RD 字 (低 16 位=L, 高 16 位=R)
 * 从 SRAM 双缓冲循环搬到 DAC->DHR12RD, 全程无 CPU 单采样中断。
 * 双缓冲由 HT/TC 中断轮流补料: 补料取自 CCM 环形缓冲里的 8-bit 采样,
 * 在此映射到 [300,3000] 安全带并打包成 DHR12RD 字。
 */
#define DAC_DMA_DEPTH 256U   /* 每半缓冲 DHR12RD 字数; 两块共 2KB (SRAM, DMA 可达) */
#define DAC_DMA_WORDS (2U * DAC_DMA_DEPTH)

static uint32_t g_dac_buf[2][DAC_DMA_DEPTH];   /* SRAM .bss, 供 DMA 访问 */

/* 从 CCM 环形缓冲取采样, 打包成 DHR12RD 字写入半缓冲 dst。
 * 环形下溢写静音字但保持 DMA 运行, 避免声音中断。 */
static void dac_dma_fill(uint32_t *dst)
{
    uint16_t mask = (uint16_t)(AUDIO_BUF_SIZE - 1U);
    for (uint32_t i = 0U; i < DAC_DMA_DEPTH; ++i) {
        uint16_t w = g_write;                 /* 主循环写, ISR 只读 */
        if ((uint16_t)(w - g_read) >= 2U) {   /* 成帧采样 (2 字节/帧) */
            uint8_t l = g_buf[g_read & mask];
            g_read = (uint16_t)((g_read + 1U) & mask);
            uint8_t r = g_buf[g_read];
            g_read = (uint16_t)((g_read + 1U) & mask);
            dst[i] = ((uint32_t)dac_map(r) << 16U) | (uint32_t)dac_map(l);
        } else {
            dst[i] = (DAC_MID << 16U) | DAC_MID;   /* 静音占位 */
        }
    }
}

/* 以目标采样率 out_rate 初始化 DMA 输出链路: DAC + TIM6 + DMA1_Stream5。
 * TIM6 更新事件 (Update/TRGO) 按 out_rate 触发双 DAC; DAC CH1 的 DMA 请求
 * 驱动 DMA1_Stream5 Ch7 把 32-bit 数据搬到 DHR12RD 双通道同拍输出。 */
static void audio_dac_init(uint32_t out_rate)
{
    __HAL_RCC_DAC_CLK_ENABLE();
    __HAL_RCC_TIM6_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();   /* DAC1 请求在 DMA1_Stream5 (RM0090) */

    /* PA4 (DAC1_OUT) / PA5 (DAC2_OUT) -> 模拟 */
    GPIO_InitTypeDef gpio = {0};
    gpio.Pin = GPIO_PIN_4 | GPIO_PIN_5;
    gpio.Mode = GPIO_MODE_ANALOG;
    gpio.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &gpio);

    /* 先只使能 DAC 通道 + 触发 (暂不使能 DMAEN), 置中值防爆音。
     * TSEL 默认 000 = TIM6 TRGO (RM0090 Table 58)。 */
    DAC->CR = DAC_CR_EN1 | DAC_CR_EN2 | DAC_CR_TEN1 | DAC_CR_TEN2;
    DAC->DHR12R1 = DAC_MID;
    DAC->DHR12R2 = DAC_MID;

    /* TIM6 触发 DAC。TIM6 时钟 = APB1 定时器时钟 = 84MHz (APB1=42MHz, 分频≠1 时×2)。
     * 用 84MHz 直接计数 (PSC=0) + 四舍五入, 使采样率精确到原值附近,
     * 消除 800kHz 整数截断导致的"播放略快"。
     * 同时 MMS 必须=010(Update→TRGO), 001(Enable) 只在计数器使能瞬间出一次 TRGO。 */
    TIM6->CR2 = TIM_CR2_MMS_1;
    TIM6->PSC = 0;                            /* 84MHz 直接计数 */
    uint32_t arr = (84000000U + out_rate / 2U) / out_rate;
    if (arr < 2U) {
        arr = 2U;
    }
    if (arr > 65536U) {
        arr = 65536U;   /* ARR 16 位上限保护 */
    }
    TIM6->ARR = arr - 1U;
    TIM6->DIER = 0U;                           /* 不再用 TIM6 中断 */
    TIM6->CR1 = 0U;

    /* 预充双缓冲, 使首两段可直接播放 */
    dac_dma_fill(g_dac_buf[0]);
    dac_dma_fill(g_dac_buf[1]);

    /* DMA1 Stream5 Ch7 (DAC1 DMA 请求, RM0090/ST F407 例程): M2P, 循环,
     * 32-bit, 目标 DHR12RD。先配好并确认 DMA 就绪, 再使能 DAC 的 DMAEN。 */
    DMA1_Stream5->CR = 0U;
    while ((DMA1_Stream5->CR & DMA_SxCR_EN) != 0U) {
    }
    DMA1_Stream5->PAR  = (uint32_t)(&DAC->DHR12RD);
    DMA1_Stream5->M0AR = (uint32_t)g_dac_buf[0];
    DMA1_Stream5->NDTR = DAC_DMA_WORDS;
    DMA1_Stream5->FCR  = 0U;
    DMA1_Stream5->CR = (7U << DMA_SxCR_CHSEL_Pos) |   /* Ch7 = DAC1 */
                       DMA_SxCR_MSIZE_1 | DMA_SxCR_PSIZE_1 |
                       DMA_SxCR_MINC | DMA_SxCR_CIRC | DMA_SxCR_DIR_0 |   /* M2P */
                       DMA_SxCR_TCIE | DMA_SxCR_HTIE |
                       DMA_SxCR_TEIE | DMA_SxCR_DMEIE;
    DMA1->HIFCR = DMA_HIFCR_CFEIF5 | DMA_HIFCR_CDMEIF5 | DMA_HIFCR_CTEIF5 |
                  DMA_HIFCR_CHTIF5 | DMA_HIFCR_CTCIF5;

    NVIC_SetPriority(DMA1_Stream5_IRQn, 3);
    NVIC_EnableIRQ(DMA1_Stream5_IRQn);

    DMA1_Stream5->CR |= DMA_SxCR_EN;   /* 先使能 DMA 流 */

    /* 清掉 DAC 的 DMA underrun 残留标志 (写 1 清 0), 避免阻断 DMA 请求 */
    DAC->SR = DAC_SR_DMAUDR1 | DAC_SR_DMAUDR2;

    /* 最后才使能 DAC 双通道 DMA 请求, 保证硬件握手时 DMA 已就绪。
     * 双通道同拍写 DHR12RD, 两个 DMAEN 都开 (RM0090 双通道同拍需要)。 */
    DAC->CR = DAC_CR_EN1 | DAC_CR_EN2 | DAC_CR_TEN1 | DAC_CR_TEN2 |
              DAC_CR_DMAEN1 | DAC_CR_DMAEN2;

    TIM6->CR1 = TIM_CR1_CEN;           /* 启动触发 */
}

/* DMA 补料中断: 半缓冲 (HT) 补 [0], 整缓冲 (TC) 补 [1] */
void DMA1_Stream5_IRQHandler(void)
{
    if ((DMA1->HISR & DMA_HISR_HTIF5) != 0U) {
        DMA1->HIFCR = DMA_HIFCR_CHTIF5;
        dac_dma_fill(g_dac_buf[0]);
    }
    if ((DMA1->HISR & DMA_HISR_TCIF5) != 0U) {
        DMA1->HIFCR = DMA_HIFCR_CTCIF5;
        dac_dma_fill(g_dac_buf[1]);
    }
    if ((DMA1->HISR & DMA_HISR_TEIF5) != 0U) {
        DMA1->HIFCR = DMA_HIFCR_CTEIF5;
    }
    if ((DMA1->HISR & DMA_HISR_DMEIF5) != 0U) {
        DMA1->HIFCR = DMA_HIFCR_CDMEIF5;
    }
}

/* TIM6 现在只是 DAC 触发源, 不再产中断。保留处理函数以免向量表落到 weak 死循环 */
void TIM6_DAC_IRQHandler(void)
{
    if ((TIM6->SR & TIM_SR_UIF) != 0U) {
        TIM6->SR = 0U;
    }
}

void audio_deinit(void)
{
    g_playing = false;

    /* 停输出 DMA */
    DMA1_Stream5->CR &= ~DMA_SxCR_EN;
    DMA1->HIFCR = DMA_HIFCR_CFEIF5 | DMA_HIFCR_CDMEIF5 | DMA_HIFCR_CTEIF5 |
                  DMA_HIFCR_CHTIF5 | DMA_HIFCR_CTCIF5;
    NVIC_DisableIRQ(DMA1_Stream5_IRQn);

    /* 停触发源 */
    TIM6->CR1 &= ~TIM_CR1_CEN;
    NVIC_DisableIRQ(TIM6_DAC_IRQn);

    /* 关 DAC 双通道 */
    DAC->DHR12R1 = 0U;
    DAC->DHR12R2 = 0U;
    DAC->CR &= ~(DAC_CR_EN1 | DAC_CR_EN2 | DAC_CR_TEN1 | DAC_CR_TEN2 | DAC_CR_DMAEN1);
}

bool audio_is_playing(void)
{
    return g_playing;
}

/* 诊断 getter: 读取 DAC-DMA 输出链运行状态 (用于定位"进界面不播放") */
const audio_diag_t *audio_get_diag(void)
{
    static audio_diag_t d;
    d.ring_rd  = g_read;
    d.ring_wr  = g_write;
    d.rb_len   = g_rb_last;
    d.fill_total = g_fill_total;
    d.fill_calls = g_fill_calls;
    d.dma_cr   = DMA1_Stream5->CR;
    d.dma_ndtr = DMA1_Stream5->NDTR;
    d.dma_isr  = DMA1->HISR;
    d.dac_cr   = DAC->CR;
    return &d;
}

audio_ctrl audio_stream_play(audio_fill_fn fill, void *ctx, audio_stop_fn stop,
                             uint32_t out_rate)
{
    if (out_rate == 0U) {
        out_rate = 8000U;
    }
    g_read = 0;
    g_write = 0;
    g_playing = true;
    g_fill_total = 0;
    g_fill_calls = 0;
    audio_ctrl result = AUDIO_CTRL_NONE;

    /* 预填充约 3/4 缓冲区, 加大播放起手与大文件突发读取时的抗抖动余量 */
    bool eof = false;
    for (int filled = 0; filled < AUDIO_BUF_SIZE * 3 / 4 && !eof; ) {
        int n = fill(ctx, g_tmp, AUDIO_CHUNK, &eof);
        g_fill_total += (uint32_t)n;
        ++g_fill_calls;
        for (int i = 0; i < n; ++i) {
            g_buf[g_write] = g_tmp[i];
            g_write = (uint16_t)((g_write + 1U) % AUDIO_BUF_SIZE);
            ++filled;
        }
    }

    audio_dac_init(out_rate);

    uint32_t ui_tick = HAL_GetTick();

    /* 主循环: 补充数据 + 处理控制命令 */
    while (g_playing) {
        uint16_t r = g_read;
        uint16_t space = (uint16_t)((r - g_write - 1U) % AUDIO_BUF_SIZE);

        if (space >= AUDIO_CHUNK) {
            bool e = false;
            int n = fill(ctx, g_tmp, AUDIO_CHUNK, &e);
            g_fill_total += (uint32_t)n;
            ++g_fill_calls;
            for (int i = 0; i < n; ++i) {
                g_buf[g_write] = g_tmp[i];
                g_write = (uint16_t)((g_write + 1U) % AUDIO_BUF_SIZE);
            }
            if (g_level_cb != NULL) {
                g_level_cb(audio_peak(g_tmp, n));   /* 氛围灯随音乐 */
            }
            if (e && n == 0) {
                /* 数据读完, 等缓冲播完 (期间可暂停/切歌/退出) */
                while (g_read != g_write) {
                    if (stop) {
                        audio_ctrl c = stop();
                        if (c == AUDIO_CTRL_STOP) { result = c; break; }
                        if (c == AUDIO_CTRL_NEXT || c == AUDIO_CTRL_PREV) { result = c; break; }
                        if (c == AUDIO_CTRL_PAUSE) {
                            if ((TIM6->CR1 & TIM_CR1_CEN) != 0U) {
                                TIM6->CR1 &= ~TIM_CR1_CEN;
                                dac_mute();
                            } else {
                                TIM6->CR1 |= TIM_CR1_CEN;
                            }
                        }
                    }
                }
                break;
            }
        }

        /* 播放 UI 回调 (歌名滚动等), 每 ~250ms */
        if (g_ui_cb != NULL) {
            uint32_t now = HAL_GetTick();
            if ((now - ui_tick) >= 250U) {
                ui_tick = now;
                g_ui_cb();
            }
        }

        /* 控制命令 */
        if (stop) {
            audio_ctrl c = stop();
            if (c == AUDIO_CTRL_STOP) { result = c; break; }
            if (c == AUDIO_CTRL_NEXT || c == AUDIO_CTRL_PREV) { result = c; break; }
            if (c == AUDIO_CTRL_PAUSE) {
                if ((TIM6->CR1 & TIM_CR1_CEN) != 0U) {
                    TIM6->CR1 &= ~TIM_CR1_CEN;
                    dac_mute();
                } else {
                    TIM6->CR1 |= TIM_CR1_CEN;
                }
            }
        }
    }

    if (g_level_cb != NULL) {
        g_level_cb(0);   /* 播放结束熄灭氛围灯 */
    }

    audio_deinit();
    return result;
}

/* ------------------------------------------------------------------ */
/* WAV 解析与填充                                                      */
/* ------------------------------------------------------------------ */
static uint16_t le16(const uint8_t *p)
{
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static uint32_t le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static int wav_read_n(FAT_FILE *f, uint8_t *buf, uint32_t n)
{
    for (uint32_t i = 0; i < n; ++i) {
        uint8_t b;
        if (fat_read_byte(f, &b) != 0) {
            return -1;
        }
        buf[i] = b;
    }
    return 0;
}

static int wav_skip_n(FAT_FILE *f, uint32_t n)
{
    uint8_t b;
    for (uint32_t i = 0; i < n; ++i) {
        if (fat_read_byte(f, &b) != 0) {
            return -1;
        }
    }
    return 0;
}

int wav_parse(FAT_FILE *f, WAV_INFO *info)
{
    uint8_t h[12];
    if (wav_read_n(f, h, 12) != 0) {
        return -1;
    }
    if (memcmp(h, "RIFF", 4) != 0 || memcmp(h + 8, "WAVE", 4) != 0) {
        return -1;
    }

    for (;;) {
        if (wav_read_n(f, h, 8) != 0) {
            return -1;
        }
        uint32_t csize = le32(h + 4);

        if (memcmp(h, "fmt ", 4) == 0) {
            uint8_t fmt[16];
            if (wav_read_n(f, fmt, 16) != 0) {
                return -1;
            }
            uint16_t af = le16(fmt + 0);
            info->channels = le16(fmt + 2);
            info->sample_rate = le32(fmt + 4);
            info->bits_per_sample = le16(fmt + 14);
            if (af != 1) {
                return -2;   /* 非 PCM */
            }
            if (csize > 16 && wav_skip_n(f, csize - 16) != 0) {
                return -1;
            }
        } else if (memcmp(h, "data", 4) == 0) {
            return 0;   /* PCM 数据紧随其后 */
        } else {
            if (wav_skip_n(f, csize) != 0) {
                return -1;
            }
        }
    }
}

typedef struct {
    FAT_FILE *f;
    WAV_INFO  info;
} WAV_CTX;

/* WAV 数据读取缓冲: 批量读 8192 字节 (16 扇区), 让卡口用 CMD18 一次读多块,
   降低 SD 命令往返开销。放在普通 SRAM (非 CCM) 使 SDIO-DMA 可直接搬入该缓冲,
   卸载 CPU; CCM 区 DMA 不可达。 */
static uint8_t wav_rb[8192];
static int     wav_rb_off = 0;
static int     wav_rb_len = 0;

/* WAV 数据读取: 用 wav_rb 批量读 8192 字节 (CMD18 多块) 再逐字节取,
   大幅减少 SD 命令往返与逐字节 fat_read_byte 的调用开销 (抗大文件卡顿)。 */
static int wav_read_one(FAT_FILE *f, uint8_t *b)
{
    if (wav_rb_off >= wav_rb_len) {
        wav_rb_len = (int)fat_read_bytes(f, wav_rb, sizeof(wav_rb));
        g_rb_last = wav_rb_len;
        wav_rb_off = 0;
        if (wav_rb_len == 0) {
            return -1;
        }
    }
    *b = wav_rb[wav_rb_off++];
    return 0;
}

/* 读取一个原生采样帧并拆成左右声道 (8-bit 无符号/16-bit 有符号 -> 0..255, 128=静音)。
 * 单声道时左右同值。EOF 返回 -1。
 * 注: 每帧完整读取所有声道以保持后续帧对齐 (仅取 ch0->L, ch1->R)。 */
static int wav_next_frame(FAT_FILE *f, const WAV_INFO *info, int *left, int *right)
{
    int l = 0, r = 0;
    for (int c = 0; c < (int)info->channels; ++c) {
        uint8_t b0, b1;
        if (wav_read_one(f, &b0) != 0) {
            return -1;
        }
        int v;
        if (info->bits_per_sample == 8) {
            v = (int)b0 - 128;   /* 8-bit 无符号 */
        } else {
            if (wav_read_one(f, &b1) != 0) {
                return -1;
            }
            int16_t s = (int16_t)((uint16_t)b0 | ((uint16_t)b1 << 8));
            v = (int)(s >> 8);   /* 16-bit 有符号, 取高字节 */
        }
        if (c == 0) {
            l = v;
        } else if (c == 1) {
            r = v;
        }
    }
    *left = l + 128;
    *right = (info->channels == 1U) ? *left : (r + 128);
    return 0;
}

/* 填充交织立体声采样 (L,R,L,R...), 字节数必为偶数。
 * 以 WAV 原生采样率输出 (不复采样), 采样率由引擎 TIM6 与采样率对齐。 */
static int wav_fill_cb(void *ctx, uint8_t *buf, int max, bool *eof)
{
    WAV_CTX *w = (WAV_CTX *)ctx;
    int n = 0;
    while ((n + 2) <= max) {
        int l, r;
        if (wav_next_frame(w->f, &w->info, &l, &r) != 0) {
            *eof = true;
            break;
        }
        buf[n++] = (uint8_t)l;
        buf[n++] = (uint8_t)r;
    }
    return n;
}

audio_ctrl wav_play(FAT_FILE *f, const WAV_INFO *info, audio_stop_fn stop)
{
    if (info->sample_rate == 0 || info->bits_per_sample == 0 ||
        info->channels == 0) {
        return AUDIO_CTRL_STOP;
    }

    WAV_CTX w;
    w.f = f;
    w.info = *info;

    return audio_stream_play(wav_fill_cb, &w, stop, info->sample_rate);
}
