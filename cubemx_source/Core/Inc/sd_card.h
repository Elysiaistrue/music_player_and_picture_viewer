#pragma once

#include <stdbool.h>
#include <stdint.h>

/* ---------------------------------------------------------------------------
 * SD 卡驱动 (STM32F407 SDIO 4-bit 模式)
 *
 * 依据板卡原理图 (TF/SD卡-存储卡座) 的引脚定义:
 *
 *   SDIO_D0  -> PC8
 *   SDIO_D1  -> PC9
 *   SDIO_D2  -> PC10
 *   SDIO_D3  -> PC11
 *   SDIO_SCK -> PC12
 *   SDIO_CMD -> PD2
 *
 * 本驱动直接操作 SDIO 外设寄存器 (轮询方式, 无需 DMA/中断),
 * 不依赖 HAL SD 模块, 不修改 ST 官方 HAL 驱动源码。
 *
 * 使用方法:
 *   1. SD_Init(&info)            初始化 SD 卡 (自动 1bit -> 4bit)
 *   2. SD_WriteBlocks(blk, buf, n)  写入 n 个 512 字节块
 *   3. SD_ReadBlocks(blk, buf, n)   读取 n 个 512 字节块
 * ------------------------------------------------------------------------ */

#define SD_BLOCK_SIZE 512U

/* 卡类型 */
#define SD_TYPE_UNKNOWN 0U
#define SD_TYPE_MMC     1U
#define SD_TYPE_SDSC    2U
#define SD_TYPE_SDHC    3U   /* SDHC/SDXC */

typedef struct {
    uint32_t type;        /* SD_TYPE_* */
    uint32_t blocks;      /* 总扇区数 (每个 512 字节) */
    uint32_t capacity_mb; /* 容量 (MiB) */
    uint32_t cid[4];      /* 卡片标识 CID (原始 128-bit) */
    uint32_t csd[4];      /* 卡片特定数据 CSD (原始 128-bit) */
} SD_CardInfo;

/* 返回 0 表示成功, 负值为错误码 */
int  SD_Init(SD_CardInfo *info);
int  SD_ReadBlocks(uint32_t block, uint8_t *buf, uint32_t count);
int  SD_WriteBlocks(uint32_t block, const uint8_t *buf, uint32_t count);

/* SD 卡是否已成功初始化 */
bool SD_IsCardReady(void);

/* 最近一次 SD_Init 失败的描述 (成功时返回 NULL)。
 * 用于在 LCD 上定位初始化卡在哪一步, 便于排查硬件/软件问题。 */
const char *SD_GetLastInitError(void);

/* 最近一次 ACMD41 读到的 OCR 原始值 (诊断用, 十六进制显示) */
uint32_t SD_GetLastOCR(void);

/* 最近一次读/写失败的细分错误码 (诊断用):
 * 0=无, 1=命令/地址, 2=CRC, 3=数据超时, 4=读溢出, 5=写欠载, 6=起始位, 7=卡忙 */
int SD_GetLastRWError(void);
