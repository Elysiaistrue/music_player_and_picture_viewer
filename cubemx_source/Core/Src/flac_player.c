/*
 * flac_player.c - 精简 FLAC 播放 (dr_flac v0.13.4)
 *
 * 用 dr_flac 做流式解码, 输出与 WAV/MP3 一致的 8-bit 交织立体声 (L,R) 给
 * 共用播放引擎 (wav_player.c 的 audio_stream_play)。支持原生 FLAC。
 *
 * 内存策略:
 *   - dr_flac 的所有分配重定向到一个 CCMRAM 静态池 flac_pool (g_flac_pool),
 *     避免依赖微堆 (heap 仅 0x200, 且主 RAM 已 92% 占用)。
 *   - 音频环形缓冲 (wav_player.c) 已从 32KB 降到 16KB 以给本池腾空间。
 * dr_flac 官方 公开域/MIT-0 (见 dr_flac.h 末尾许可)。
 */

#include <string.h>

/* 注: DRFLAC_FORCE_32BIT_PREDICTION 曾尝试用 32 位 LPC 预测加速 24bit,
 * 实测对 24bit 流反而更卡(32 位预测在需 64 位精度处溢出引发错误级联, 解码
 * 变慢且失真), 故保持默认关闭, 交 dr_flac 按位深自动选择预测精度。 */
/* #define DRFLAC_FORCE_32BIT_PREDICTION */

/* 先把池分配器原型与宏定义在 include 之前, 让 dr_flac 实现采用我们的池,
 * 避免库内默认 malloc/realloc/free 被优先定义。 */
static void *flac_pool_alloc(size_t sz, void *pUserData);
static void *flac_pool_realloc(void *ptr, size_t sz, void *pUserData);
static void   flac_pool_free(void *ptr, void *pUserData);

#define DRFLAC_MALLOC(sz)       flac_pool_alloc((sz), NULL)
#define DRFLAC_REALLOC(p, sz)   flac_pool_realloc((p), (sz), NULL)
#define DRFLAC_FREE(p)          flac_pool_free((p), NULL)
#define DRFLAC_ZERO_MEMORY(p, s)  memset((p), 0, (s))
#define DRFLAC_COPY_MEMORY(d, s, n) memcpy((d), (s), (n))
#define DRFLAC_MOVE_MEMORY(d, s, n) memmove((d), (s), (n))

#define DR_FLAC_IMPLEMENTATION
#include "dr_flac.h"

#include "flac_player.h"
#include "fatfs.h"

/* ------------------------------------------------------------------ */
/* 静态池分配器: 单调分配, close/重开时整体复位                        */
/* ------------------------------------------------------------------ */
/* FLAC 解码池: 容纳 dr_flac 结构 + 内部 PCM 缓冲( = maxBlockSize × 声道 × 4)。
 * CCMRAM 共 64KB, 环形缓冲(16KB)占 0x4000, 本池最多约 0xbc00(48KB)。
 * 常见 4096 块 × 立体声 PCM = 32KB + 结构/seektable, 需 ~40KB; 更大块
 * (如 8192 = 64KB PCM) 会超出本池, drflac_open 返回 NULL 并被优雅拒绝。
 * 缓冲池不足时表现为"无法播放"而非崩溃, 属已知限制。 */
#define FLAC_POOL_SIZE 48000   /* CCMRAM, 容纳 dr_flac 结构+内部 PCM 缓冲 */
static uint8_t g_flac_pool[FLAC_POOL_SIZE] __attribute__((section(".ccmram")));
static uint32_t g_pool_top = 0;

bool flac_open_failed = false;   /* flac_play 打开失败标志, 供 UI 提示 */

static void flac_pool_reset(void)
{
    g_pool_top = 0;
}

static void *flac_pool_alloc(size_t sz, void *pUserData)
{
    (void)pUserData;
    size_t a = (sz + 7U) & ~((size_t)7U);
    if (a == 0U) {
        a = 8U;
    }
    if (g_pool_top + (uint32_t)a + 8U > FLAC_POOL_SIZE) {
        return NULL;
    }
    uint8_t *p = &g_flac_pool[g_pool_top];
    /* 头部 8 字节存对齐后的长度, 供 realloc 使用 */
    memcpy(p, &a, sizeof(a));
    g_pool_top += (uint32_t)a + 8U;
    return p + 8;
}

static void *flac_pool_realloc(void *ptr, size_t sz, void *pUserData)
{
    (void)pUserData;
    if (ptr == NULL) {
        return flac_pool_alloc(sz, NULL);
    }
    uint8_t *b = (uint8_t *)ptr - 8;
    size_t old = 0;
    memcpy(&old, b, sizeof(old));
    size_t need = (sz + 7U) & ~((size_t)7U);
    if (need <= old) {
        memcpy(b, &need, sizeof(need));
        return ptr;
    }
    void *np = flac_pool_alloc(sz, NULL);
    if (np == NULL) {
        return NULL;
    }
    memcpy(np, ptr, old);
    return np;
}

static void flac_pool_free(void *ptr, void *pUserData)
{
    (void)ptr;
    (void)pUserData;   /* bump 池, 块不复用; close 时整体复位 */
}

/* ------------------------------------------------------------------ */
/* 文件 IO 适配: 把 fatfs 的顺序/随机读写接到 dr_flac 回调            */
/* ------------------------------------------------------------------ */
typedef struct {
    FAT_FILE *f;
} FLAC_FILE;

static size_t flac_io_read(void *pUserData, void *pBufferOut, size_t bytesToRead)
{
    FLAC_FILE *io = (FLAC_FILE *)pUserData;
    uint8_t *dst = (uint8_t *)pBufferOut;
    size_t got = 0;
    /* 循环尽量填满请求量; 只有真正读到 0 字节才视为流结束,
     * 避免 fat_read_bytes 单次短读被 dr_flac 误判为 EOF 导致错位。 */
    while (got < bytesToRead) {
        size_t r = (size_t)fat_read_bytes(io->f, dst + got, (uint32_t)(bytesToRead - got));
        if (r == 0U) {
            break;
        }
        got += r;
    }
    return got;
}

static drflac_bool32 flac_io_seek(void *pUserData, int offset, drflac_seek_origin origin)
{
    FLAC_FILE *io = (FLAC_FILE *)pUserData;
    if (origin == DRFLAC_SEEK_SET) {
        if (offset < 0 || (uint32_t)offset > io->f->size) {
            return DRFLAC_FALSE;
        }
        return (fat_seek(io->f, (uint32_t)offset) == 0) ? DRFLAC_TRUE : DRFLAC_FALSE;
    }
    if (origin == DRFLAC_SEEK_CUR) {
        uint64_t target = (uint64_t)io->f->pos + (uint64_t)offset;
        if (target > (uint64_t)io->f->size) {
            return DRFLAC_FALSE;
        }
        return (fat_seek(io->f, (uint32_t)target) == 0) ? DRFLAC_TRUE : DRFLAC_FALSE;
    }
    return DRFLAC_FALSE;   /* 不支持从文件尾 seek */
}

static drflac_bool32 flac_io_tell(void *pUserData, drflac_int64 *pCursor)
{
    FLAC_FILE *io = (FLAC_FILE *)pUserData;
    *pCursor = (drflac_int64)io->f->pos;
    return DRFLAC_TRUE;
}

/* ------------------------------------------------------------------ */
/* 播放填充回调                                                        */
/* ------------------------------------------------------------------ */
#define FLAC_CHUNK_FRAMES 240
static drflac_int32 g_flac_s32[FLAC_CHUNK_FRAMES * 8];   /* 最多 8 声道 */

/* 采样率高于此值时对 FLAC 输出做 2:1 抗混叠降采样: 44.1k/48k -> 22.05k/24k,
 * 数据率减半, 使 16KB 环形缓冲的有效深度翻倍, 吸收大文件跨簇读取尖峰,
 * 消除卡顿。FLAC 无损解码本身不因降采样减少(先解出全部 PCM 再降), 但降采样
 * 只增加极小的平均运算, 几乎不加重 CPU。改成 48000 可只对 96k 降半, 或改 0
 * 完全不降(保持 44.1kHz, 但大文件可能仍卡)。 */
#ifndef FLAC_DECIM_ABOVE_HZ
#define FLAC_DECIM_ABOVE_HZ 32000U
#endif

typedef struct {
    drflac *p;
    int     channels;
    int     decim;   /* 输出降采样因子: 1=原采样率, 2=半采样率 */
} FLAC_CTX;

/* s32 采样 -> 8-bit 无符号 (128=静音)。
 * dr_flac 的 s32 输出是左对齐(高位有效), 最高 8 位必含符号+最高有效位,
 * 因此取 v>>24 得到与位深无关的最高 8 bit, 避免全幅顶格造成破音。 */
static uint8_t flac_to_u8(drflac_int32 v)
{
    drflac_int32 s = v >> 24;
    if (s < -128) s = -128;
    if (s >  127) s =  127;
    return (uint8_t)(s + 128);
}

static int flac_fill_cb(void *ctx, uint8_t *buf, int max, bool *eof)
{
    FLAC_CTX *c = (FLAC_CTX *)ctx;
    int ch = c->channels;
    if (ch < 1) ch = 1;
    if (ch > 8) ch = 8;
    int decim = c->decim;
    if (decim < 1) decim = 1;

    /* 输出帧数上限; 单次读 in_frames 帧并全部消费, 绝不跨批循环,
     * 避免"读满 240 帧却只装得下部分"时丢弃剩余帧造成跳音。 */
    int frames_out = max / 2;
    int cap = FLAC_CHUNK_FRAMES / decim;
    if (frames_out > cap) {
        frames_out = cap;
    }
    if (frames_out <= 0) {
        *eof = true;
        return 0;
    }

    drflac_uint64 in_frames = (drflac_uint64)frames_out * (drflac_uint64)decim;
    drflac_uint64 got = drflac_read_pcm_frames_s32(c->p, in_frames, g_flac_s32);

    int n = 0;
    drflac_uint64 i;
    for (i = 0U; (i + (drflac_uint64)decim) <= got; i += (drflac_uint64)decim) {
        /* dr_flac 把每帧多声道连续交错存放, 帧 i 左声道在 i*ch 处 */
        drflac_int32 *s0 = &g_flac_s32[(size_t)i * (size_t)ch];
        int l, r;
        if (decim == 1) {
            l = s0[0];
            r = (ch >= 2) ? s0[1] : s0[0];
        } else {
            /* 2:1 抗混叠: 相邻两帧平均。
             * 各先 >>1 再相加, 避免两个接近满幅(24bit 左对齐)的采样直接
             * 相加溢出 int32 造成破音。 */
            drflac_int32 *s1 = &g_flac_s32[(size_t)(i + 1U) * (size_t)ch];
            l = (s0[0] >> 1) + (s1[0] >> 1);
            r = (ch >= 2) ? ((s0[1] >> 1) + (s1[1] >> 1)) : l;
        }
        buf[n++] = flac_to_u8(l);
        buf[n++] = flac_to_u8(r);
    }

    if (got < in_frames) {
        *eof = true;   /* 已到流末尾 */
    }
    return n;
}

/* ------------------------------------------------------------------ */
/* 播放入口                                                            */
/* ------------------------------------------------------------------ */
audio_ctrl flac_play(FAT_FILE *f, audio_stop_fn stop)
{
    static FLAC_CTX c;
    static FLAC_FILE io;
    static drflac_allocation_callbacks alloc;

    flac_pool_reset();   /* 池复位, 保证两次播放间无残留分配 */

    io.f = f;

    alloc.pUserData = NULL;
    alloc.onMalloc  = flac_pool_alloc;
    alloc.onRealloc = flac_pool_realloc;
    alloc.onFree    = flac_pool_free;

    c.channels = 0;
    flac_open_failed = false;
    c.p = drflac_open(flac_io_read, flac_io_seek, flac_io_tell, &io, &alloc);
    if (c.p == NULL) {
        flac_open_failed = true;
        flac_pool_reset();
        return AUDIO_CTRL_STOP;   /* 头解析失败/内存不足(如块过大) */
    }

    c.channels = c.p->channels;

    uint32_t rate = (c.p->sampleRate > 0) ? (uint32_t)c.p->sampleRate : 44100U;
    c.decim = (rate > FLAC_DECIM_ABOVE_HZ) ? 2 : 1;
    uint32_t out_rate = rate / (uint32_t)c.decim;

    /* 总时长 (ms): 原始采样帧数 / 原始采样率 (与输出降采样无关) */
    {
        uint64_t total = 0;
        if (c.p->totalPCMFrameCount > 0 && c.p->sampleRate > 0) {
            total = (uint64_t)(c.p->totalPCMFrameCount * 1000ULL / c.p->sampleRate);
        }
        audio_set_total_ms((uint32_t)total);
    }

    audio_ctrl result = audio_stream_play(flac_fill_cb, &c, stop, out_rate);

    drflac_close(c.p);
    c.p = NULL;
    flac_pool_reset();
    return result;
}