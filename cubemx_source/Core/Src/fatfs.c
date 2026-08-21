/*
 * fatfs.c - 最小 FAT32 读取器
 *
 * 仅支持 FAT32、512 字节扇区、8.3 短文件名 (自动跳过 LFN 长文件名条目)。
 * 只读, 不写, 不改目录。
 */

#include "fatfs.h"

#include "sd_card.h"

#include <string.h>

static uint32_t g_first_fat_sector;    /* FAT 表起始扇区 */
static uint32_t g_first_data_sector;   /* 数据区起始扇区 */
static uint32_t g_sectors_per_cluster;
static uint32_t g_root_cluster;

/* FAT 扇区缓存: 连续簇共享同一 FAT 扇区 (128 簇/扇区), 避免重复读 */
static uint32_t g_fat_cached_sector = 0xFFFFFFFFU;
static uint8_t  g_fat_cache[512];

static int fat_read_sector(uint32_t sector, uint8_t *buf)
{
    return SD_ReadBlocks(sector, buf, 1U);
}

/* 读取 FAT 表中 cluster 对应的下一个簇号 */
static uint32_t fat_next_cluster(uint32_t cluster)
{
    uint32_t fat_sector = g_first_fat_sector + (cluster / 128U);
    uint32_t off = (cluster % 128U) * 4U;

    if (fat_sector != g_fat_cached_sector) {
        if (fat_read_sector(fat_sector, g_fat_cache) != 0) {
            return 0x0FFFFFF7U;   /* 坏簇 */
        }
        g_fat_cached_sector = fat_sector;
    }
    return (uint32_t)g_fat_cache[off] | ((uint32_t)g_fat_cache[off + 1U] << 8U) |
           ((uint32_t)g_fat_cache[off + 2U] << 16U) | ((uint32_t)g_fat_cache[off + 3U] << 24U);
}

int fat_init(void)
{
    uint8_t buf[512];
    uint32_t part_start = 0U;

    if (fat_read_sector(0U, buf) != 0) {
        return -1;
    }

    /* 判断扇区 0 是 FAT32 引导扇区还是 MBR */
    if ((buf[510] == 0x55U) && (buf[511] == 0xAAU) &&
        (buf[0] == 0xEBU) && (buf[2] == 0x90U)) {
        /* 直接是 FAT32 引导扇区 */
    } else {
        /* 尝试 MBR 分区表: 找类型 0x0B/0x0C 的分区 */
        int found = 0;
        for (int i = 0; i < 4; ++i) {
            uint8_t type = buf[446 + i * 16 + 4];
            if ((type == 0x0BU) || (type == 0x0CU)) {
                part_start = (uint32_t)buf[446 + i * 16 + 8] |
                             ((uint32_t)buf[446 + i * 16 + 9] << 8U) |
                             ((uint32_t)buf[446 + i * 16 + 10] << 16U) |
                             ((uint32_t)buf[446 + i * 16 + 11] << 24U);
                found = 1;
                break;
            }
        }
        if (!found) {
            return -1;
        }
        if (fat_read_sector(part_start, buf) != 0) {
            return -1;
        }
    }

    uint16_t bytes_per_sector = (uint16_t)buf[11] | ((uint16_t)buf[12] << 8U);
    g_sectors_per_cluster = (uint32_t)buf[13];
    uint32_t reserved = (uint16_t)buf[14] | ((uint16_t)buf[15] << 8U);
    uint32_t num_fats = (uint32_t)buf[16];
    uint32_t fat_size = (uint32_t)buf[36] | ((uint32_t)buf[37] << 8U) |
                        ((uint32_t)buf[38] << 16U) | ((uint32_t)buf[39] << 24U);
    g_root_cluster = (uint32_t)buf[44] | ((uint32_t)buf[45] << 8U) |
                     ((uint32_t)buf[46] << 16U) | ((uint32_t)buf[47] << 24U);

    if (bytes_per_sector != 512U) {
        return -1;   /* 仅支持 512 字节扇区 */
    }

    g_first_fat_sector = part_start + reserved;
    g_first_data_sector = g_first_fat_sector + num_fats * fat_size;

    return 0;
}

/* 判断 8.3 目录项扩展名是否为受支持的图片格式
 * 注意: 8.3 短名扩展名固定 3 字符 (ent[8..10]), ent[11] 是属性字节。
 * ".jpeg" 文件的短名扩展名通常是 "JPG"。 */
static int fat_is_image_ext(const uint8_t *ent)
{
    /* JPG (含 .jpeg 的短名) */
    if ((ent[8] == 'J') && (ent[9] == 'P') && (ent[10] == 'G')) return 1;
    /* BMP */
    if ((ent[8] == 'B') && (ent[9] == 'M') && (ent[10] == 'P')) return 1;
    return 0;
}

/* 判断 8.3 目录项扩展名是否为音频 (WAV 或 MP3) */
static int fat_is_audio_ext(const uint8_t *ent)
{
    if ((ent[8] == 'W') && (ent[9] == 'A') && (ent[10] == 'V')) return 1;
    if ((ent[8] == 'M') && (ent[9] == 'P') && (ent[10] == '3')) return 1;
    if ((ent[8] == 'F') && (ent[9] == 'L') && (ent[10] == 'A')) return 1;  /* FLAC (8.3 扩展=FLA) */
    return 0;
}

/* 将 8.3 短名 (8 字节名 + 3 字节扩展名, 空格填充) 格式化为 "NAME.EXT" */
static void fat_format_name(char *out, const uint8_t *ent)
{
    int n = 0;
    int i;
    for (i = 0; i < 8; ++i) {
        char c = (char)ent[i];
        if (c == ' ') break;
        out[n++] = c;
    }
    out[n++] = '.';
    for (i = 8; i < 11; ++i) {
        char c = (char)ent[i];
        if (c == ' ') break;
        out[n++] = c;
    }
    out[n] = '\0';
}

/* UTF-16 (BMP) 转 UTF-8, 遇 0 或 0xFFFF 结束 */
static void fat_utf16_to_utf8(const uint16_t *src, int len, char *dst, int cap)
{
    int n = 0;
    for (int i = 0; i < len && n < cap - 4; ++i) {
        uint16_t ch = src[i];
        if (ch == 0U || ch == 0xFFFFU) {
            break;
        }
        if (ch < 0x80U) {
            dst[n++] = (char)ch;
        } else if (ch < 0x800U) {
            dst[n++] = (char)(0xC0U | (ch >> 6U));
            dst[n++] = (char)(0x80U | (ch & 0x3FU));
        } else {
            dst[n++] = (char)(0xE0U | (ch >> 12U));
            dst[n++] = (char)(0x80U | ((ch >> 6U) & 0x3FU));
            dst[n++] = (char)(0x80U | (ch & 0x3FU));
        }
    }
    dst[n] = '\0';
}

/* 字符串比较 (返回 1 相等) */
static int fat_str_eq(const char *a, const char *b)
{
    while (*a != '\0' && *b != '\0') {
        if (*a != *b) {
            return 0;
        }
        ++a;
        ++b;
    }
    return (*a == *b);
}

/* LFN 条目内 13 个 UTF-16 字符的字节偏移 */
static const uint8_t LFN_CHAR_OFF[13] = {1, 3, 5, 7, 9, 14, 16, 18, 20, 22, 24, 28, 30};

/* 扫描根目录, 收集符合条件的文件 (由 is_target 过滤) */
static int fat_scan_dir(FAT_DIRENT *ents, int max_ents, int (*is_target)(const uint8_t *))
{
    uint32_t cluster = g_root_cluster;
    int found = 0;
    uint16_t lfn[256];
    int lfn_len = 0;

    for (;;) {
        uint32_t sec = g_first_data_sector + (cluster - 2U) * g_sectors_per_cluster;

        for (uint32_t s = 0U; s < g_sectors_per_cluster; ++s) {
            uint8_t buf[512];
            if (fat_read_sector(sec + s, buf) != 0) {
                return -1;
            }
            for (int e = 0; e < 16; ++e) {
                const uint8_t *ent = &buf[e * 32U];
                if (ent[0] == 0x00U) {
                    return found;   /* 目录结束 */
                }
                if (ent[0] == 0xE5U) {
                    lfn_len = 0;    /* 已删除, 丢弃之前的 LFN */
                    continue;
                }
                if (ent[11] == 0x0FU) {
                    /* 长文件名条目: 按序号把 13 个 UTF-16 字符放入缓冲 */
                    int seq = (int)(ent[0] & 0x1FU);
                    int base = (seq - 1) * 13;
                    for (int k = 0; k < 13; ++k) {
                        int pos = base + k;
                        if (pos >= 0 && pos < 256) {
                            uint8_t o = LFN_CHAR_OFF[k];
                            lfn[pos] = (uint16_t)ent[o] | ((uint16_t)ent[o + 1U] << 8U);
                        }
                    }
                    if ((ent[0] & 0x40U) != 0U) {
                        lfn_len = base + 13;   /* 最后一个条目 */
                    }
                    continue;
                }
                if ((ent[11] & 0x08U) != 0U) {
                    lfn_len = 0;    /* 卷标 */
                    continue;
                }
                if ((ent[11] & 0x10U) != 0U) {
                    lfn_len = 0;    /* 目录 */
                    continue;
                }
                if (!is_target(ent)) {
                    lfn_len = 0;
                    continue;
                }

                uint32_t start_cluster =
                    ((uint32_t)ent[26] | ((uint32_t)ent[27] << 8U)) |
                    ((((uint32_t)ent[20] | ((uint32_t)ent[21] << 8U))) << 16U);
                uint32_t size = (uint32_t)ent[28] | ((uint32_t)ent[29] << 8U) |
                                ((uint32_t)ent[30] << 16U) | ((uint32_t)ent[31] << 24U);

                if (found < max_ents) {
                    if (lfn_len > 0) {
                        fat_utf16_to_utf8(lfn, lfn_len, ents[found].name, FAT_NAME_LEN);
                    } else {
                        fat_format_name(ents[found].name, ent);
                    }
                    ents[found].size = size;
                    ents[found].start_cluster = start_cluster;
                }
                ++found;
                lfn_len = 0;
            }
        }

        uint32_t next = fat_next_cluster(cluster);
        if (next >= 0x0FFFFFF8U) {
            return found;   /* 簇链结束 */
        }
        cluster = next;
    }
}

int fat_list_images(FAT_DIRENT *ents, int max_ents)
{
    return fat_scan_dir(ents, max_ents, fat_is_image_ext);
}

int fat_list_audio(FAT_DIRENT *ents, int max_ents)
{
    return fat_scan_dir(ents, max_ents, fat_is_audio_ext);
}

/* 按 8.3 短名查找根目录文件 */
int fat_find_file(FAT_DIRENT *out, const char *name8dot3)
{
    uint32_t cluster = g_root_cluster;

    for (;;) {
        uint32_t sec = g_first_data_sector + (cluster - 2U) * g_sectors_per_cluster;

        for (uint32_t s = 0U; s < g_sectors_per_cluster; ++s) {
            uint8_t buf[512];
            if (fat_read_sector(sec + s, buf) != 0) {
                return -1;
            }
            for (int e = 0; e < 16; ++e) {
                const uint8_t *ent = &buf[e * 32U];
                if (ent[0] == 0x00U) {
                    return -1;
                }
                if (ent[0] == 0xE5U) {
                    continue;
                }
                if (ent[11] == 0x0FU) {
                    continue;    /* LFN */
                }
                if ((ent[11] & 0x18U) != 0U) {
                    continue;    /* 卷标/目录 */
                }
                char short_name[13];
                fat_format_name(short_name, ent);
                if (fat_str_eq(short_name, name8dot3)) {
                    out->size = (uint32_t)ent[28] | ((uint32_t)ent[29] << 8U) |
                                ((uint32_t)ent[30] << 16U) | ((uint32_t)ent[31] << 24U);
                    out->start_cluster =
                        ((uint32_t)ent[26] | ((uint32_t)ent[27] << 8U)) |
                        ((((uint32_t)ent[20] | ((uint32_t)ent[21] << 8U))) << 16U);
                    fat_format_name(out->name, ent);
                    return 0;
                }
            }
        }

        uint32_t next = fat_next_cluster(cluster);
        if (next >= 0x0FFFFFF8U) {
            return -1;
        }
        cluster = next;
    }
}

int fat_open(FAT_FILE *f, uint32_t start_cluster, uint32_t size)
{
    f->size = size;
    f->start_cluster = start_cluster;
    return fat_rewind(f);
}

int fat_rewind(FAT_FILE *f)
{
    f->cluster = f->start_cluster;
    f->cluster_off = 0U;
    f->pos = 0U;
    f->sector_off = 0U;
    uint32_t sec0 = g_first_data_sector +
                    (f->start_cluster - 2U) * g_sectors_per_cluster;
    return fat_read_sector(sec0, f->cache);
}

int fat_seek(FAT_FILE *f, uint32_t offset)
{
    if (offset >= f->size) {
        return -1;
    }

    uint32_t bpc = g_sectors_per_cluster * 512U;
    uint32_t cluster;
    uint32_t cluster_start;   /* 当前簇对应的文件起始偏移 */

    /* 当前簇起始偏移 = 绝对位置 - 簇内偏移 */
    uint32_t cur_start = f->pos - f->cluster_off;

    if (offset >= f->pos) {
        /* 目标在后: 从当前簇继续 */
        cluster = f->cluster;
        cluster_start = cur_start;
    } else {
        /* 目标在前: 回卷重走 */
        cluster = f->start_cluster;
        cluster_start = 0U;
    }

    while (cluster_start + bpc <= offset) {
        uint32_t next = fat_next_cluster(cluster);
        if (next >= 0x0FFFFFF8U) {
            return -1;
        }
        cluster = next;
        cluster_start += bpc;
    }

    uint32_t off_in_cluster = offset - cluster_start;
    f->cluster = cluster;
    f->cluster_off = off_in_cluster;
    f->pos = offset;
    f->sector_off = (uint16_t)(off_in_cluster % 512U);

    uint32_t sec = g_first_data_sector +
                   (cluster - 2U) * g_sectors_per_cluster +
                   (off_in_cluster / 512U);
    return fat_read_sector(sec, f->cache);
}

int fat_read_byte(FAT_FILE *f, uint8_t *b)
{
    if (f->pos >= f->size) {
        return -1;   /* 文件结束 */
    }

    *b = f->cache[f->sector_off];
    ++f->pos;
    ++f->sector_off;
    ++f->cluster_off;

    if (f->sector_off >= 512U) {
        f->sector_off = 0U;
        /* 跨簇? */
        if (f->cluster_off >= g_sectors_per_cluster * 512U) {
            f->cluster_off = 0U;
            f->cluster = fat_next_cluster(f->cluster);
            if (f->cluster >= 0x0FFFFFF8U) {
                return -1;
            }
        }
        uint32_t sec = g_first_data_sector +
                       (f->cluster - 2U) * g_sectors_per_cluster +
                       (f->cluster_off / 512U);
        if (fat_read_sector(sec, f->cache) != 0) {
            return -1;
        }
    }
    return 0;
}

/* 批量读: 一次读最多 len 字节。已对齐扇区边界且请求 >= 2 个扇区时,
 * 用 SD 的 CMD18 一次读多个连续扇区。关键优化: 允许沿簇链跨越“连续簇”
 * (next == cur+1), 使大而连续的文件用一条 CMD18 读完整段连续区, 而非每
 * 跨一个簇就停一次做 FAT 读取 + 重发命令, 显著减少命令与 FAT 往返开销
 * (这是大文件读取卡顿的最主要软件侧原因之一)。
 * 多扇区读失败自动退回单块读, 不影响正确性。 */
uint32_t fat_read_bytes(FAT_FILE *f, uint8_t *buf, uint32_t len)
{
    uint32_t got = 0U;
    while ((got < len) && (f->pos < f->size)) {
        /* 1) 先消费当前扇区缓存 (可能不足一个扇区) */
        uint32_t avail = 512U - (uint32_t)f->sector_off;
        uint32_t want = len - got;
        if (want > avail) {
            want = avail;
        }
        if (want > (f->size - f->pos)) {
            want = f->size - f->pos;
        }
        memcpy(&buf[got], &f->cache[f->sector_off], want);
        got += want;
        f->pos += want;
        f->cluster_off += want;
        f->sector_off = (uint16_t)((uint32_t)f->sector_off + want);
        if (f->sector_off < 512U) {
            break;   /* 请求已满足且未到扇区边界 */
        }
        f->sector_off = 0U;
        /* 消费完当前扇区可能正好跨入下一簇 (读尽本簇最后一个扇区) */
        if (f->cluster_off >= g_sectors_per_cluster * 512U) {
            f->cluster_off = 0U;
            f->cluster = fat_next_cluster(f->cluster);
            if (f->cluster >= 0x0FFFFFF8U) {
                break;
            }
        }

        /* 2) 拟读的整扇区数, 上限为请求余量与文件剩余 */
        uint32_t want_sectors = (len - got) / 512U;
        uint32_t remain = (f->size - f->pos) / 512U;
        if (want_sectors > remain) {
            want_sectors = remain;
        }
        if (want_sectors == 0U) {
            /* 剩余不足一个整扇区: 预读下一扇区到 cache, 再消费剩余字节,
             * 维持 "cache 始终指向 f->pos" 的不变量, 否则下次调用会读到过期数据 */
            uint32_t s0 = g_first_data_sector +
                          (f->cluster - 2U) * g_sectors_per_cluster +
                          (f->cluster_off / 512U);
            if (fat_read_sector(s0, f->cache) != 0) {
                break;
            }
            uint32_t remain2 = len - got;
            if (remain2 > (f->size - f->pos)) {
                remain2 = f->size - f->pos;
            }
            memcpy(&buf[got], &f->cache[0], remain2);
            got += remain2;
            f->pos += remain2;
            f->cluster_off += remain2;
            f->sector_off = (uint16_t)remain2;
            break;
        }

        /* 汇总一条 CMD18 可覆盖的最大连续扇区数:
           —— 若需跨簇, 仅当前后簇连续 (next==cur+1) 才跨。 */
        uint32_t cluster = f->cluster;
        uint32_t coff = f->cluster_off;
        uint32_t todo = want_sectors;
        uint32_t batch = 0U;
        for (;;) {
            uint32_t take = g_sectors_per_cluster - (coff / 512U);
            if (take > todo) {
                take = todo;
            }
            batch += take;
            todo -= take;
            if (todo == 0U) {
                break;
            }
            uint32_t next = fat_next_cluster(cluster);
            if ((next >= 0x0FFFFFF8U) || (next != cluster + 1U)) {
                break;   /* 链尾或非连续, 停止跨簇 */
            }
            cluster = next;
            coff = 0U;
        }
        if (batch == 0U) {
            break;
        }

        /* 一条 CMD18 一次读 batch 个连续扇区, 大幅降低读卡命令往返开销。
     * 失败时退回逐扇区单块(CMD17)兜底保证正确性, 不影响正确性。 */
        uint32_t sec = g_first_data_sector +
                       (f->cluster - 2U) * g_sectors_per_cluster +
                       (f->cluster_off / 512U);
        if (SD_ReadBlocks(sec, &buf[got], batch) != 0) {
            if (SD_ReadBlocks(sec, &buf[got], 1U) != 0) {
                break;
            }
            batch = 1U;
        }
        got += batch * 512U;
        f->pos += batch * 512U;

        /* 按实际读出的 batch 推进簇状态 (跨越的连续簇逐个前进) */
        uint32_t rem = batch;
        while (rem > 0U) {
            uint32_t in_c = g_sectors_per_cluster - (f->cluster_off / 512U);
            if (in_c > rem) {
                in_c = rem;
            }
            rem -= in_c;
            f->cluster_off += in_c * 512U;
            if (f->cluster_off >= g_sectors_per_cluster * 512U) {
                f->cluster_off = 0U;
                f->cluster = fat_next_cluster(f->cluster);
                if (f->cluster >= 0x0FFFFFF8U) {
                    break;
                }
            }
        }
        if (f->pos >= f->size) {
            break;
        }

        /* 3) 预读新位置所在扇区到缓存, 保证 f->cache 始终指向 f->pos
              (供下一次批量读的步骤 1 / fat_read_byte 使用) */
        uint32_t s2 = g_first_data_sector +
                      (f->cluster - 2U) * g_sectors_per_cluster +
                      (f->cluster_off / 512U);
        if (fat_read_sector(s2, f->cache) != 0) {
            break;
        }
    }
    return got;
}
