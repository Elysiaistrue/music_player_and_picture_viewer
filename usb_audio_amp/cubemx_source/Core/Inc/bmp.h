#pragma once

#include <stdint.h>

/* 最小 BMP 解码器 (24/32/16-bit 无压缩)
 * 输出 RGB565, 缩放到 out_w x out_h (保持宽高比, 居中, 四周黑边)。
 *
 * read: 从数据源顺序读取, 最多 len 字节写入 buf, 返回实际读取字节数
 *       (0=数据结束, <0=错误)。按扇区批量读可显著降低 I/O 开销。
 */

typedef int (*bmp_read_fn)(void *user, uint8_t *buf, int len);

int bmp_decode(void *user, bmp_read_fn read,
               uint16_t *out, int out_w, int out_h);

/* 最近一次 bmp_decode 失败的描述 (成功时返回 NULL) */
const char *bmp_get_last_error(void);
