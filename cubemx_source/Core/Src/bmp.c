/*
 * bmp.c - 最小 BMP 解码器 (RGB565 输出)
 *
 * 支持无压缩 (BI_RGB) 的 24-bit (BGR)、32-bit (BGRA)、16-bit (RGB555) 位图。
 * 逐行流式解码, 不需要整幅缓冲, 自动缩放到目标尺寸并保持宽高比。
 *
 * 输入采用批量 read 回调: 内部用 512 字节缓冲逐字节供解析,
 * 底层 SD/FAT 按扇区对齐后可用 CMD18 一次读多个扇区, 减少 I/O 开销。
 */

#include "bmp.h"

#include <string.h>

static const char *g_bmp_error = NULL;

const char *bmp_get_last_error(void)
{
    return g_bmp_error;
}

/* ---- 字节源: 把批量 read 回调包成逐字节读取 ---- */
typedef struct {
    bmp_read_fn read;
    void       *user;
    uint8_t     buf[512];
    int         off;
    int         len;
} BMP_SRC;

static BMP_SRC g_bmp_src;   /* 单线程使用 */

static int bmp_getc(BMP_SRC *s)
{
    if (s->off >= s->len) {
        int r = s->read(s->user, s->buf, (int)sizeof(s->buf));
        if (r <= 0) {
            return -1;
        }
        s->len = r;
        s->off = 0;
    }
    return s->buf[s->off++];
}

static int bmp_read_u16(BMP_SRC *s, uint16_t *v)
{
    int b0 = bmp_getc(s);
    int b1 = bmp_getc(s);
    if (b0 < 0 || b1 < 0) {
        g_bmp_error = "FILE TOO SHORT";
        return -1;
    }
    *v = (uint16_t)((uint16_t)b0 | ((uint16_t)b1 << 8U));
    return 0;
}

static int bmp_read_u32(BMP_SRC *s, uint32_t *v)
{
    uint16_t lo, hi;
    if (bmp_read_u16(s, &lo) != 0 || bmp_read_u16(s, &hi) != 0) {
        return -1;
    }
    *v = (uint32_t)lo | ((uint32_t)hi << 16U);
    return 0;
}

static uint16_t bmp_rgb565(int r, int g, int b)
{
    if (r < 0) r = 0; else if (r > 255) r = 255;
    if (g < 0) g = 0; else if (g > 255) g = 255;
    if (b < 0) b = 0; else if (b > 255) b = 255;
    return (uint16_t)(((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3));
}

/* 读取一个像素的 BGR 并转为 r/g/b (8bit)。失败返回 -1。 */
static int bmp_read_pixel(BMP_SRC *s, int bpp, int *r, int *g, int *b)
{
    if (bpp == 24) {
        int bv = bmp_getc(s), gv = bmp_getc(s), rv = bmp_getc(s);
        if (bv < 0 || gv < 0 || rv < 0) {
            g_bmp_error = "FILE TOO SHORT";
            return -1;
        }
        *b = bv; *g = gv; *r = rv;
        return 0;
    }
    if (bpp == 32) {
        int bv = bmp_getc(s), gv = bmp_getc(s), rv = bmp_getc(s), av = bmp_getc(s);
        if (bv < 0 || gv < 0 || rv < 0 || av < 0) {
            g_bmp_error = "FILE TOO SHORT";
            return -1;
        }
        *b = bv; *g = gv; *r = rv;
        return 0;
    }
    if (bpp == 16) {
        uint16_t v;
        if (bmp_read_u16(s, &v) != 0) {
            return -1;
        }
        /* RGB555 (常见) */
        int r5 = (v >> 10) & 0x1F;
        int g5 = (v >> 5) & 0x1F;
        int b5 = v & 0x1F;
        *r = (r5 << 3) | (r5 >> 2);
        *g = (g5 << 3) | (g5 >> 2);
        *b = (b5 << 3) | (b5 >> 2);
        return 0;
    }
    g_bmp_error = "UNSUPPORTED BPP";
    return -1;
}

int bmp_decode(void *user, bmp_read_fn read,
               uint16_t *out, int out_w, int out_h)
{
    g_bmp_error = NULL;
    g_bmp_src.read = read;
    g_bmp_src.user = user;
    g_bmp_src.off = 0;
    g_bmp_src.len = 0;

    /* ---- BITMAPFILEHEADER (14 字节) ---- */
    if (bmp_getc(&g_bmp_src) != 'B' || bmp_getc(&g_bmp_src) != 'M') {
        g_bmp_error = "NOT BMP";
        return -1;
    }
    uint32_t file_size = 0U;
    if (bmp_read_u32(&g_bmp_src, &file_size) != 0) return -1;   /* 文件大小, 忽略 */
    (void)file_size;
    uint16_t rsv = 0U;
    if (bmp_read_u16(&g_bmp_src, &rsv) != 0) return -1;         /* reserved1 */
    if (bmp_read_u16(&g_bmp_src, &rsv) != 0) return -1;         /* reserved2 */
    (void)rsv;
    uint32_t data_offset = 0U;
    if (bmp_read_u32(&g_bmp_src, &data_offset) != 0) return -1; /* 像素数据偏移 */

    /* ---- BITMAPINFOHEADER ---- */
    uint32_t hdr_size = 0U;
    if (bmp_read_u32(&g_bmp_src, &hdr_size) != 0) return -1;
    if (hdr_size < 40U) {
        g_bmp_error = "OS/2 BMP";
        return -1;
    }
    uint32_t width_u = 0U;
    int32_t height = 0;
    if (bmp_read_u32(&g_bmp_src, &width_u) != 0) return -1;     /* 宽 (u32, 负值非法) */
    if (width_u > 0x7FFFFFFFU) {
        g_bmp_error = "BAD WIDTH";
        return -1;
    }
    if (bmp_read_u32(&g_bmp_src, (uint32_t *)&height) != 0) return -1; /* 高 (可负=自顶向下) */
    uint16_t planes = 0U;
    if (bmp_read_u16(&g_bmp_src, &planes) != 0) return -1;
    (void)planes;
    uint16_t bpp = 0U;
    if (bmp_read_u16(&g_bmp_src, &bpp) != 0) return -1;
    uint32_t compression = 0U;
    if (bmp_read_u32(&g_bmp_src, &compression) != 0) return -1;

    int width = (int)width_u;
    if (width <= 0 || height == 0) {
        g_bmp_error = "BAD SIZE";
        return -1;
    }
    if (compression != 0U && compression != 3U) {
        g_bmp_error = "COMPRESSED";
        return -1;
    }

    /* 已读 14 + 20 = 34 字节, 跳过剩余头部/调色板直到像素数据 */
    uint32_t already = 34U;
    if (data_offset < already) {
        g_bmp_error = "BAD HEADER";
        return -1;
    }
    uint32_t skip = data_offset - already;
    for (uint32_t i = 0U; i < skip; ++i) {
        if (bmp_getc(&g_bmp_src) < 0) {
            g_bmp_error = "FILE TOO SHORT";
            return -1;
        }
    }

    int abs_h = (height < 0) ? -height : height;
    int bytes_pp = (bpp == 24) ? 3 : (bpp == 32) ? 4 : 2;
    int stride = (int)(((uint32_t)bpp * (uint32_t)width + 31U) / 32U) * 4;
    int row_pad = stride - bytes_pp * width;

    /* 缩放到目标尺寸 (保持宽高比, 居中) */
    int scaled_w = out_w;
    int scaled_h = (int)(((long)out_w * (long)abs_h) / (long)width);
    if (scaled_h > out_h) {
        scaled_h = out_h;
        scaled_w = (int)(((long)out_h * (long)width) / (long)abs_h);
    }
    if (scaled_w < 1) scaled_w = 1;
    if (scaled_h < 1) scaled_h = 1;
    int off_x = (out_w - scaled_w) / 2;
    int off_y = (out_h - scaled_h) / 2;

    for (int fr = 0; fr < abs_h; ++fr) {
        /* 文件内行序: height>0 自底向上, 否则自顶向下 */
        int row = (height > 0) ? (abs_h - 1 - fr) : fr;
        int oy = off_y + (int)(((long)row * (long)scaled_h) / (long)abs_h);
        int oy_ok = (oy >= 0 && oy < out_h);

        if (oy_ok) {
            /* 行内缩放用增量累加器代替每像素除法 (否则 3 次除法/像素) */
            int ox = off_x;
            long rem = 0L;
            for (int x = 0; x < width; ++x) {
                int r, g, b;
                if (bmp_read_pixel(&g_bmp_src, (int)bpp, &r, &g, &b) != 0) {
                    return -1;
                }
                if (ox >= 0 && ox < out_w) {
                    out[oy * out_w + ox] = bmp_rgb565(r, g, b);
                }
                /* ox = off_x + floor((x+1)*scaled_w/width) 的增量更新 */
                rem += (long)scaled_w;
                if (rem >= (long)width) {
                    rem -= (long)width;
                    ++ox;
                }
            }
        } else {
            /* 该行不落在输出区: 只前进像素字节, 不写内存 */
            for (int x = 0; x < width; ++x) {
                int r, g, b;
                if (bmp_read_pixel(&g_bmp_src, (int)bpp, &r, &g, &b) != 0) {
                    return -1;
                }
                (void)r; (void)g; (void)b;
            }
        }
        for (int p = 0; p < row_pad; ++p) {
            if (bmp_getc(&g_bmp_src) < 0) {
                g_bmp_error = "FILE TOO SHORT";
                return -1;
            }
        }
    }

    return 0;
}
