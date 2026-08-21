#pragma once

#include <stdint.h>

/* 最小基线 JPEG (baseline) 解码器
 * - 支持 8-bit 基线 DCT, 4:4:4 / 4:2:2 / 4:2:0 采样
 * - 输出 RGB565, 缩放到 out_w x out_h (保持宽高比, 居中, 四周黑边)
 *
 * read: 从数据源顺序读取, 最多 len 字节写入 buf, 返回实际读取字节数
 *       (0=数据结束, <0=错误)。按扇区批量读可显著降低 I/O 开销。
 */

/* 像素上限: 超出直接拒绝。内存池固定 16KB (流式+1/8缩放, 与像素无关),
 * 放宽主要影响解码耗时。16M 像素 (=4096x4096) 覆盖绝大多数手机/相机照片。 */
#define JPEG_MAX_PIXELS (4096UL * 4096UL)

typedef int (*jpeg_read_fn)(void *user, uint8_t *buf, int len);

int jpeg_decode(void *user, jpeg_read_fn read,
                uint16_t *out, int out_w, int out_h);

/* 最近一次 jpeg_decode 失败的描述 (成功时返回 NULL) */
const char *jpeg_get_last_error(void);
