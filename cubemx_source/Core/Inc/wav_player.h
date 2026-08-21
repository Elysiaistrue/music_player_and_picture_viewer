#pragma once

#include <stdint.h>
#include <stdbool.h>

#include "fatfs.h"

/* ---- WAV/MP3 响度增益 ----
 * dr_flac 输出满幅、效果好; WAV/MP3 源通常较安静。给这二者的 8-bit 输出
 * 一个可调静态增益, 使音量接近 FLAC (FLAC 不经过这里, 保持原样)。
 * AUDIO_8BIT_GAIN_NUM/AUDIO_8BIT_GAIN_DEN 组成分数增益 (默认 ≈1.31)。
 * 注意: 若某首曲子本身已接近满幅, 过大的增益会削波破音, 请适当调小。 */
#ifndef AUDIO_8BIT_GAIN_NUM
#define AUDIO_8BIT_GAIN_NUM 336
#define AUDIO_8BIT_GAIN_DEN 256
#endif

static inline uint8_t audio_8bit_gain(uint8_t b)
{
    int v = (int)b - 128;                       /* 8-bit 无符号: 128=静音 */
    v = (v * AUDIO_8BIT_GAIN_NUM) / AUDIO_8BIT_GAIN_DEN;
    v += 128;
    if (v < 0)   v = 0;
    if (v > 255) v = 255;
    return (uint8_t)v;
}

/* 音频播放 (板载双 DAC, PA4=DAC1_OUT 左声道, PA5=DAC2_OUT 右声道,
 * TIM6 中断按目标采样率写入 DAC)
 * - 通用引擎 audio_stream_play(): 从"交织立体声填充回调"取数据流式播放
 * - WAV: wav_parse/wav_play 支持 8/16-bit 单/双声道 PCM, 以原生采样率播放
 * - MP3: mp3_parse/mp3_play 用 minimp3 解码, 降采样到 8kHz (见 mp3_player.h)
 */

/* 播放控制命令 */
typedef enum {
    AUDIO_CTRL_NONE = 0,   /* 无操作, 继续播放 */
    AUDIO_CTRL_STOP,       /* 停止并退出播放 */
    AUDIO_CTRL_NEXT,       /* 停止, 播下一首 */
    AUDIO_CTRL_PREV,       /* 停止, 播上一首 */
    AUDIO_CTRL_PAUSE       /* 暂停/继续切换 (引擎内部处理, 不退出) */
} audio_ctrl;

/* 控制回调: 每次主循环调用, 返回想执行的控制命令 */
typedef audio_ctrl (*audio_stop_fn)(void);

/* 填充回调: 向 buf 写入最多 max 字节的 8-bit 交织立体声采样
 * (L,R,L,R...), 采样率须与 audio_stream_play 的 out_rate 一致;
 * 返回写入字节数 (必为偶数); 无更多数据时置 *eof=true 并返回 0。 */
typedef int (*audio_fill_fn)(void *ctx, uint8_t *buf, int max, bool *eof);

/* 电平回调: peak 0-255 (播放期间周期调用, 用于氛围灯等)。 */
typedef void (*audio_level_fn)(int peak);

/* 播放 UI 回调: 播放期间每 ~250ms 调用 (用于歌名滚动等)。 */
typedef void (*audio_ui_fn)(void);

/* 通用播放引擎: 流式播放交织立体声数据 (采样率 out_rate, 0 视为 8kHz),
 * 直到 eof 或 stop 返回 STOP/NEXT/PREV。TIM6 按 out_rate 配置 DAC 输出。
 * 返回 AUDIO_CTRL_NONE(正常播完)/STOP/NEXT/PREV。 */
audio_ctrl audio_stream_play(audio_fill_fn fill, void *ctx, audio_stop_fn stop,
                             uint32_t out_rate);

/* 注册电平回调 (播放期间每次填充后调用, 结束时回调 peak=0)。可传 NULL。 */
void audio_set_level_cb(audio_level_fn cb);

/* 注册 UI 回调 (播放期间每 ~250ms 调用一次)。可传 NULL。 */
void audio_set_ui_cb(audio_ui_fn cb);

/* 停止播放并关闭 DAC 双通道 (不影响 PB7 蜂鸣器, 蜂鸣器为独立 GPIO 输出)。 */
void audio_deinit(void);

/* 设置音量 0..256 (256=全量, 0=静音)。播放期间也可动态调整。 */
void audio_set_volume(uint32_t vol);

/* ---- 诊断 (调试用): 暴露 DAC-DMA 输出链运行状态 ---- */
typedef struct {
    uint16_t ring_rd;      /* 环形缓冲读指针 (被 DMA 补料消耗) */
    uint16_t ring_wr;      /* 环形缓冲写指针 (主循环填充) */
    int      rb_len;       /* 最近一次批量读实际回读字节数 (wav_rb_len) */
    uint32_t fill_total;   /* 预填充+主循环累计写入环形的总字节 (是否持续增长) */
    uint32_t fill_calls;   /* 主循环 fill 调用次数 (每次应 +1) */
    uint32_t dma_cr;       /* DMA1_Stream5->CR, 查看 EN/CIRC 是否被置位 */
    uint32_t dma_ndtr;     /* DMA 剩余传输计数, 未跑时恒为初值 */
    uint32_t dma_isr;      /* DMA1->HISR 中断状态位 (HT/TC/TE) */
    uint32_t dac_cr;       /* DAC->CR, 查看 EN1/EN2/TEN/DMAEN */
} audio_diag_t;
const audio_diag_t *audio_get_diag(void);

/* 当前是否正在播放 */
bool audio_is_playing(void);

/* 当前是否处于暂停状态 (播放期间由 AUDIO_CTRL_PAUSE 切换)。
 * DAC 与 I2S 两种输出后端均可查询。 */
bool audio_is_paused(void);

/* ---- 播放时长 (进度条用) ----
 * 总时长由 wav_play/mp3_play 在开播前估算设置; 已播时长按输出采样计数换算。
 * elapsed/total 单位毫秒; total 未知时 audio_total_ms() 返回 0。 */
void     audio_set_total_ms(uint32_t ms);
uint32_t audio_elapsed_ms(void);
uint32_t audio_total_ms(void);

/* ---------------- WAV ---------------- */
typedef struct {
    uint32_t sample_rate;
    uint16_t bits_per_sample;
    uint16_t channels;
} WAV_INFO;

/* 解析 WAV 头, 成功后文件指针停在 PCM 数据处。0=成功, -1=格式错误, -2=非PCM。 */
int wav_parse(FAT_FILE *f, WAV_INFO *info);

/* 阻塞播放直到数据结束或 stop 返回控制命令。返回 AUDIO_CTRL_NONE(播完)/STOP/NEXT/PREV。 */
audio_ctrl wav_play(FAT_FILE *f, const WAV_INFO *info, audio_stop_fn stop);
