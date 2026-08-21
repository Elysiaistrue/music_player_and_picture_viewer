/*
 * mp3_player.c - MP3 音源 (minimp3 解码)
 *
 * 解码出 16-bit PCM, 按声道拆分后以"原生采样率"输出交织立体声 8-bit 采样
 * (L,R), 交给 wav_player.c 中的通用播放引擎 (与 WAV 一致, 不做有损降采样,
 * 避免 step=hz/8000 整数截断导致的速率偏差)。
 *
 * RAM: mp3dec_t ~6.8KB + 输入缓冲 4KB + PCM 4.6KB ~= 15.5KB
 */

#define MINIMP3_ONLY_MP3        /* 只保留 layer 3, 减小代码/提高缓存效率 */
#define MINIMP3_IMPLEMENTATION
#include "minimp3.h"

#include "mp3_player.h"

#include <string.h>

#define MP3_IN_BUF_SIZE 4096

typedef struct {
    FAT_FILE *f;
    mp3dec_t  dec;
    mp3dec_frame_info_t info;

    uint8_t in_buf[MP3_IN_BUF_SIZE];
    int     in_len;

    int16_t pcm[MINIMP3_MAX_SAMPLES_PER_FRAME];
    int     pcm_pos;
    int     pcm_count;
    int     channels;
} MP3_CTX;

static int mp3_read_more(MP3_CTX *c)
{
    int space = (int)sizeof(c->in_buf) - c->in_len;
    if (space <= 0) {
        return 0;   /* 缓冲已满, 不是 EOF */
    }
    /* 批量读, 走 fat_read_bytes 的 CMD18 多块路径, 避免逐字节读卡开销 */
    int got = (int)fat_read_bytes(c->f, &c->in_buf[c->in_len], (uint32_t)space);
    if (got == 0) {
        return -1;  /* 真 EOF (读到 0 字节) */
    }
    c->in_len += got;
    return got;
}

/* 若文件开头是 ID3v2 标签则跳过它 (返回跳过的字节数, 无标签返回 0)。 */
static uint32_t mp3_skip_id3(FAT_FILE *f)
{
    uint8_t h[10];
    for (int i = 0; i < 10; ++i) {
        if (fat_read_byte(f, &h[i]) != 0) {
            return 0;
        }
    }
    if (h[0] == 'I' && h[1] == 'D' && h[2] == '3') {
        /* syncsafe 大端 28-bit 长度, 不含 10 字节头 */
        uint32_t sz = ((uint32_t)h[6] << 21) | ((uint32_t)h[7] << 14) |
                      ((uint32_t)h[8] << 7) | (uint32_t)h[9];
        uint8_t b;
        for (uint32_t i = 0; i < sz; ++i) {
            if (fat_read_byte(f, &b) != 0) {
                return 0;
            }
        }
        return 10U + sz;
    }
    fat_rewind(f);
    return 0;
}

/* 解码前在缓冲里至少保留一完整帧的余量。若缓冲只剩"半个帧", minimp3 会在
 * 内部 memset 重置 bit reservoir, 导致下一帧 (main_data_begin>0) 因拿不到
 * 上一帧的位池数据而解码失败, 被本层当成坏帧跳过 —— 这正是"掠过一小段"。
 * 预留 >= 最大帧(约1440B)+下帧头(4B) 的空间, 保证解码时总有一完整帧。 */
#define MP3_MIN_FRAME_BYTES 2048

/* 解码下一帧到 pcm, 成功返回 1, EOF/错误返回 0。 */
static int mp3_decode_next(MP3_CTX *c)
{
    for (;;) {
        /* 预读: 缓冲不足一帧时先补数据, 避免 minimp3 对半帧做 reservoir 重置 */
        if (c->in_len < MP3_MIN_FRAME_BYTES) {
            if (mp3_read_more(c) < 0) {
                if (c->in_len == 0) {
                    return 0;   /* 真 EOF 且无残留数据 */
                }
                /* 文件末尾的残帧: 继续解码, 可能不完整 (交 minimp3 判定) */
            } else {
                continue;   /* 读到更多数据, 回到顶部重新判断 */
            }
        }

        int samples = mp3dec_decode_frame(&c->dec, c->in_buf, c->in_len,
                                          c->pcm, &c->info);
        if (samples > 0) {
            c->channels = (c->info.channels > 0) ? c->info.channels : 1;
            /* samples 为每声道采样数; 交织缓冲总量 = samples * 声道数 */
            c->pcm_count = samples * c->channels;
            c->pcm_pos = 0;
            /* 消费该帧占用的字节 (frame_bytes 已含前置同步偏移) */
            int fb = c->info.frame_bytes;
            if (fb > 0 && fb <= c->in_len) {
                memmove(c->in_buf, c->in_buf + fb, (size_t)(c->in_len - fb));
                c->in_len -= fb;
            } else if (fb > c->in_len) {
                c->in_len = 0;
            }
            return 1;
        }

        /* 解码未成功。minimp3 用 info.frame_bytes 告知"推进量":
         *   == 0        帧头在缓冲首部但整帧未读齐 -> 保留缓冲继续读
         *   < in_len    帧头在偏移 frame_bytes 处(前面是垃圾) -> 跳过垃圾
         *   >= in_len   缓冲内无有效帧头 -> 整块丢弃
         * 据此一次性跳过垃圾/损坏帧, 再补数据, 保证始终前进,
         * 避免"缓冲满时按字节慢速重扫"导致的播放卡死。 */
        int adv = c->info.frame_bytes;
        if (adv < c->in_len) {
            if (adv > 0) {
                memmove(c->in_buf, c->in_buf + adv, (size_t)(c->in_len - adv));
                c->in_len -= adv;
            }
            if (mp3_read_more(c) < 0) {
                return 0;   /* 真 EOF */
            }
            if (adv == 0 && c->in_len == (int)sizeof(c->in_buf)) {
                /* 缓冲已满仍凑不齐一帧(罕见): 强制丢 1 字节推进以退出僵持 */
                memmove(c->in_buf, c->in_buf + 1, (size_t)(c->in_len - 1));
                c->in_len -= 1;
            }
            continue;
        }

        /* 无有效帧头: 整块丢弃重新读 */
        c->in_len = 0;
        if (mp3_read_more(c) < 0) {
            return 0;
        }
    }
}

/* 填充交织立体声采样 (L,R,L,R...), 字节数必为偶数 */
static int mp3_fill_cb(void *ctx, uint8_t *buf, int max, bool *eof)
{
    MP3_CTX *c = (MP3_CTX *)ctx;
    int n = 0;
    while ((n + 2) <= max) {
        if (c->pcm_pos >= c->pcm_count) {
            if (!mp3_decode_next(c)) {
                *eof = true;
                break;
            }
        }
        /* 左=第 1 声道, 右=第 2 声道; 单声道时左右同值 */
        int l = c->pcm[c->pcm_pos];
        int r = (c->channels > 1) ? c->pcm[c->pcm_pos + 1] : l;
        c->pcm_pos += c->channels;
        buf[n++] = audio_8bit_gain((uint8_t)((l >> 8) + 128));
        buf[n++] = audio_8bit_gain((uint8_t)((r >> 8) + 128));
    }
    return n;
}

audio_ctrl mp3_play(FAT_FILE *f, audio_stop_fn stop)
{
    static MP3_CTX c;   /* 静态分配, 避免占用栈 (~15.5KB) */
    memset(&c, 0, sizeof(c));
    c.f = f;
    mp3dec_init(&c.dec);
    (void)mp3_skip_id3(f);

    /* 预解码第一帧确定原生采样率 (与声道数), 随后以原生采样率输出,
     * 与 WAV 播放路径完全一致。并用首帧码率估算总时长 (CBR 精确, VBR 近似)。 */
    uint32_t out_rate = 8000U;
    uint64_t total_ms = 0;
    if (mp3_read_more(&c) > 0 && mp3_decode_next(&c)) {
        if (c.info.hz > 0U) {
            out_rate = (uint32_t)c.info.hz;
        }
        if (c.info.bitrate_kbps > 0) {
            /* total_ms = 数据字节 * 8 / (kbps * 1000) * 1000 = 字节*8/码率 */
            total_ms = ((uint64_t)f->size * 8ULL) / (uint32_t)c.info.bitrate_kbps;
        }
    }
    audio_set_total_ms((uint32_t)total_ms);

    return audio_stream_play(mp3_fill_cb, &c, stop, out_rate);
}
