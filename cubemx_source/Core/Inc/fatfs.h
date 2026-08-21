#pragma once

#include <stdint.h>

/* 最小 FAT32 读取器
 * - fat_init():            初始化 (解析 BPB/分区表)
 * - fat_list_images():     列出根目录下所有图片文件 (.JPG/.JPEG/.BMP)
 * - fat_open():            按起始簇 + 大小打开指定文件
 * - fat_rewind():          回卷到文件开头 (重新读取首扇区)
 * - fat_read_byte():       从已打开文件顺序读一个字节 (0=成功, -1=结束)
 */

#define FAT_NAME_LEN 64   /* 长文件名 (UTF-8, 最多 ~21 汉字) + '\0' */

typedef struct {
    uint32_t size;           /* 文件大小 (字节) */
    uint32_t cluster;        /* 当前簇号 */
    uint32_t cluster_off;    /* 当前簇内字节偏移 */
    uint32_t pos;            /* 文件内字节位置 */
    uint16_t sector_off;     /* 缓存扇区内偏移 */
    uint8_t  cache[512];     /* 扇区缓存 */
    uint32_t start_cluster;  /* 起始簇号 (供 fat_rewind 使用) */
} FAT_FILE;

typedef struct {
    char     name[FAT_NAME_LEN];  /* 文件名 (UTF-8, 优先长文件名) */
    uint32_t size;                /* 文件大小 (字节) */
    uint32_t start_cluster;       /* 起始簇号 */
} FAT_DIRENT;

int fat_init(void);

/* 扫描根目录, 收集图片文件到 ents 数组 (最多 max_ents 个)。
 * 返回找到的文件数; 0=无图片文件; -1=读取失败。 */
int fat_list_images(FAT_DIRENT *ents, int max_ents);

/* 扫描根目录, 收集音频文件 (WAV/MP3) 到 ents 数组 (最多 max_ents 个)。
 * 返回找到的文件数; 0=无音频文件; -1=读取失败。 */
int fat_list_audio(FAT_DIRENT *ents, int max_ents);

/* 按 8.3 短名 (如 "FONT16.BIN") 查找根目录文件。找到返回 0 并填 out, 否则 -1。 */
int fat_find_file(FAT_DIRENT *out, const char *name8dot3);

/* 打开指定起始簇/大小的文件, 并预读首扇区。成功返回 0, 首扇区读失败返回 -1。 */
int fat_open(FAT_FILE *f, uint32_t start_cluster, uint32_t size);

/* 回卷到文件开头, 重新读取首扇区。成功返回 0, 读失败返回 -1。 */
int fat_rewind(FAT_FILE *f);

/* 随机定位到文件内 offset 字节处 (相对文件头)。成功返回 0, 失败 -1。
 * 会利用当前 f->pos 优化: offset >= pos 时顺序前进, 否则回卷重走。 */
int fat_seek(FAT_FILE *f, uint32_t offset);

int fat_read_byte(FAT_FILE *f, uint8_t *b);

/* 从文件顺序批量读最多 len 字节, 返回实际读到的字节数 (文件结束返回更少)。
 * 比逐字节 fat_read_byte 调用开销小得多。 */
uint32_t fat_read_bytes(FAT_FILE *f, uint8_t *buf, uint32_t len);
