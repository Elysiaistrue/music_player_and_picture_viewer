/*
 * jpeg.c - JPEG 解码器 (基于 TJpgDec R0.03 纯整数解码器, 无浮点依赖)
 *
 * TJpgDec (C)ChaN, 2021. 见 tjpgd.c 头部许可 (可自由用于个人/商业项目)。
 * 这里保留原有 jpeg_decode/get_byte 接口, 内部改用 TJpgDec:
 *   - 纯整数 Arai 算法 IDCT, 避免 STM32 单精度浮点与宿主机差异
 *   - 内置 1/2, 1/4, 1/8 缩放并做块平均, 大图降采样无马赛克/混叠
 *   - 输出 RGB565
 */

#include "jpeg.h"
#include "tjpgd.h"

#include <string.h>

static const char *g_jpeg_error = NULL;

const char *jpeg_get_last_error(void)
{
    return g_jpeg_error;
}

/* TJpgDec 工作区 (JDEC 对象 + 内存池)。JD_FASTDECODE=2 需要约 8KB。 */
#define TJ_POOL_SIZE 16384

static JDEC  g_jd;
static uint8_t g_pool[TJ_POOL_SIZE];

/* 解码上下文 */
static void         *g_user;
static jpeg_read_fn g_read;
static uint16_t     *g_out;
static int           g_out_w, g_out_h;
static int           g_src_w, g_src_h;   /* TJpgDec 缩放后的源图尺寸 */
static int           g_scaled_w, g_scaled_h;  /* 最终缩放尺寸 */
static int           g_off_x, g_off_y;   /* 居中偏移 */

/* 输入函数: TJpgDec 每次请求最多 JD_SZBUF 字节, 直接一次批量读入,
 * 避免逐字节回调的调用开销 (与 fatfs 的 CMD18 多扇区读配合最有效)。 */
static size_t tj_infunc(JDEC *jd, uint8_t *buff, size_t ndata)
{
    (void)jd;
    if (buff == NULL) {
        /* 丢弃数据: 读入暂存后丢弃 (R0.03 正常不会走这里, 防御) */
        static uint8_t discard[512];
        size_t n = 0;
        while (n < ndata) {
            int req = (int)sizeof(discard);
            if ((ndata - n) < (size_t)req) {
                req = (int)(ndata - n);
            }
            int r = g_read(g_user, discard, req);
            if (r <= 0) {
                break;
            }
            n += (size_t)r;
        }
        return n;
    }
    int r = g_read(g_user, buff, (int)ndata);
    return (r > 0) ? (size_t)r : 0U;
}

/* 输出函数: 把 TJpgDec 输出的一个 RGB565 矩形区域映射到目标帧缓冲 */
static int tj_outfunc(JDEC *jd, void *bitmap, JRECT *rect)
{
    (void)jd;
    const uint16_t *src = (const uint16_t *)bitmap;
    int w = (int)(rect->right - rect->left) + 1;
    int h = (int)(rect->bottom - rect->top) + 1;

    for (int ry = 0; ry < h; ++ry) {
        int fy = (int)rect->top + ry;
        int oy = g_off_y + (int)(((long)fy * (long)g_scaled_h) / (long)g_src_h);
        if (oy < 0 || oy >= g_out_h) {
            src += w;
            continue;
        }
        for (int rx = 0; rx < w; ++rx) {
            int fx = (int)rect->left + rx;
            int ox = g_off_x + (int)(((long)fx * (long)g_scaled_w) / (long)g_src_w);
            if (ox >= 0 && ox < g_out_w) {
                g_out[oy * g_out_w + ox] = src[rx];
            }
        }
        src += w;
    }
    return 1;   /* 继续解码 */
}

static void jpeg_set_err(JRESULT rc)
{
    switch (rc) {
    case JDR_INP:  g_jpeg_error = "INPUT ERROR"; break;
    case JDR_MEM1:
    case JDR_MEM2: g_jpeg_error = "WORK MEM SHORT"; break;
    case JDR_PAR:  g_jpeg_error = "PARAM ERROR"; break;
    case JDR_FMT1: g_jpeg_error = "DATA FORMAT ERR"; break;
    case JDR_FMT2: g_jpeg_error = "NOT SUPPORTED"; break;
    case JDR_FMT3: g_jpeg_error = "PROGRESSIVE JPEG"; break;
    default:       g_jpeg_error = "DECODE ERROR"; break;
    }
}

int jpeg_decode(void *user, jpeg_read_fn read,
                uint16_t *out, int out_w, int out_h)
{
    g_jpeg_error = "DECODE ERROR";
    g_user = user;
    g_read = read;
    g_out = out;
    g_out_w = out_w;
    g_out_h = out_h;

    /* 分析 JPEG 头 */
    JRESULT rc = jd_prepare(&g_jd, tj_infunc, g_pool, TJ_POOL_SIZE, NULL);
    if (rc != JDR_OK) {
        jpeg_set_err(rc);
        return -1;
    }

    /* 尺寸限制: 超大图在 MCU 上解码需数十秒, 直接拒绝并提示 */
    if ((uint32_t)g_jd.width * (uint32_t)g_jd.height > JPEG_MAX_PIXELS) {
        g_jpeg_error = "IMAGE TOO LARGE";
        return -1;
    }

    /* 选择缩放: 在仍能覆盖目标尺寸的前提下, 用最大的 1/2^n 缩放,
     * 使最终最近邻缩放比尽可能小 (大图不马赛克)。 */
    uint8_t scale = 0;
    while (scale < 3) {
        int sw = (int)(g_jd.width >> (scale + 1));
        int sh = (int)(g_jd.height >> (scale + 1));
        if (sw < out_w || sh < out_h) {
            break;
        }
        scale++;
    }

    g_src_w = (int)(g_jd.width >> scale);
    g_src_h = (int)(g_jd.height >> scale);

    /* 最终缩放 (保持宽高比, 居中) */
    g_scaled_w = out_w;
    g_scaled_h = (int)(((long)out_w * (long)g_src_h) / (long)g_src_w);
    if (g_scaled_h > out_h) {
        g_scaled_h = out_h;
        g_scaled_w = (int)(((long)out_h * (long)g_src_w) / (long)g_src_h);
    }
    if (g_scaled_w < 1) g_scaled_w = 1;
    if (g_scaled_h < 1) g_scaled_h = 1;
    g_off_x = (out_w - g_scaled_w) / 2;
    g_off_y = (out_h - g_scaled_h) / 2;

    rc = jd_decomp(&g_jd, tj_outfunc, scale);
    if (rc != JDR_OK) {
        jpeg_set_err(rc);
        return -1;
    }

    g_jpeg_error = NULL;
    return 0;
}
