/*
 * sd_card.c
 *
 * STM32F407 SDIO 4-bit SD 卡驱动 (轮询模式)
 *
 * 原理图引脚: D0=PC8 D1=PC9 D2=PC10 D3=PC11 SCK=PC12 CMD=PD2
 *
 * 直接操作 SDIO 外设寄存器, 不依赖 HAL SD 模块。
 * 读卡用 DMA2 Stream6 Ch4 (SDIO RX, 数据缓冲须在 SRAM 且 4 字节对齐);
 * 缓冲位于 CCMRAM/未对齐时自动退回轮询读 FIFO, 保证正确性。
 * SDIO 时钟: F407 的 SDIO 输入 SDIOCLK 默认取 PLL48CK (RCC_DCKCFGR.SDIOSEL=0)
 *   PLL48CK = VCO/PLLQ = 336/4 = 84 MHz (HSE=8MHz, PLLM=4, PLLN=168, PLLQ=4)
 *   SDIO_CK = SDIOCLK / (CLKDIV + 2)
 *   初始化: CLKDIV = 255 -> ~327 kHz (卡识别 ≤400 kHz)
 *   数据:   CLKDIV = 255 -> ~327 kHz (卡座无外部上拉, 与初始化同速最稳)
 */

#include "sd_card.h"

#include "main.h"

/* ------------------------------------------------------------------ */
/* 错误码                                                              */
/* ------------------------------------------------------------------ */
#define SD_ERR_GENERIC  (-1)
#define SD_ERR_CTIMEOUT (-2)
#define SD_ERR_CMD      (-3)
#define SD_ERR_DTIMEOUT (-4)
#define SD_ERR_DCRC     (-5)
#define SD_ERR_BUSY     (-6)

/* 读写错误细分 (SD_GetLastRWError 返回, 诊断用) */
#define SD_RW_ERR_NONE      0
#define SD_RW_ERR_CMD       1   /* 命令失败/地址错误 */
#define SD_RW_ERR_CRC       2   /* 数据 CRC 校验失败 */
#define SD_RW_ERR_DTIMEOUT  3   /* 数据超时 */
#define SD_RW_ERR_RXOVER    4   /* 接收 FIFO 溢出 */
#define SD_RW_ERR_TXUNDER   5   /* 发送 FIFO 欠载 */
#define SD_RW_ERR_STARTBIT  6   /* 起始位错误(4bit 总线) */
#define SD_RW_ERR_BUSY      7   /* 卡忙超时 */

/* ------------------------------------------------------------------ */
/* SD 命令字                                                           */
/* ------------------------------------------------------------------ */
#define SD_CMD_GO_IDLE        0U
#define SD_CMD_ALL_SEND_CID   2U
#define SD_CMD_SEND_REL_ADDR  3U
#define SD_CMD_SEL_DESEL      7U
#define SD_CMD_SEND_IF_COND   8U
#define SD_CMD_SEND_CSD       9U
#define SD_CMD_SEND_STATUS    13U
#define SD_CMD_SET_BLOCKLEN   16U
#define SD_CMD_READ_SINGLE    17U
#define SD_CMD_READ_MULTIPLE  18U   /* CMD18: 多块读 */
#define SD_CMD_STOP_TRANSM    12U   /* CMD12: 停止多块传输 */
#define SD_CMD_WRITE_SINGLE   24U
#define SD_CMD_APP_CMD        55U
#define SD_CMD_APP_OP_COND    41U   /* ACMD41 */
#define SD_CMD_APP_BUS_WIDTH  6U    /* ACMD6  */

/* 响应类型 */
#define SD_RESP_NONE 0U
#define SD_RESP_R1   1U   /* 短响应: R1/R6/R7 通用 */
#define SD_RESP_R2   2U   /* 长响应: CID/CSD (136-bit) */
#define SD_RESP_R3   3U   /* OCR 响应 (无 CRC, 忽略 CRC 错误) */

/* R1 状态相关位 */
#define SD_R1_READY_FOR_DATA (1UL << 8U)
#define SD_R1_STATE_MASK     (0xFU << 9U)
#define SD_R1_STATE_TRAN     (4U << 9U)
/* R1 常见错误位 (bit31..20) */
#define SD_R1_ERR_MASK       (0xFFF00000UL)

/* 时钟分频 (SDIOCLK = 84 MHz) */
#define SD_CLK_INIT_DIV  255U   /* 84/(255+2) ≈ 327 kHz, 满足卡识别 ≤400 kHz */
#define SD_CLK_DATA_DIV  31U    /* 84/(31+2) ≈ 2.5 MHz。已加 4.7kΩ 外部上拉;
                                 * 若读数偶发 CRC 错误, 可退回 47(1.7MHz);
                                 * 若确认稳定, 可尝试上提 23(3.36MHz)。 */

#define SD_FIFO_WORDS    32U    /* 硬件发送/接收 FIFO 32 个字 */

/* 数据超时 (DTIMER, 基于 SDIO_CK 计数, 给满值再配合软件超时) */
#define SD_DATA_TIMEOUT_REG 0xFFFFFFFFUL

static SD_CardInfo g_sd;
static uint16_t    g_rca = 0U;     /* 相对卡地址 */
static bool        g_init = false; /* 初始化完成标志 */
static bool        g_sdhc = false; /* 块寻址 (SDHC/SDXC, CCS=1) */
static const char *g_last_error = NULL;   /* 最近一次初始化失败描述 */
static uint32_t    g_last_ocr = 0U;       /* 最近一次 ACMD41 读到的 OCR */
static int         g_last_rw_error = SD_RW_ERR_NONE;  /* 最近一次读写错误细分 */

/* 各初始化步骤失败描述 (定位用) */
static const char *const SD_ERR_STR_CMD0   = "CMD0 NO RESP";
static const char *const SD_ERR_STR_CMD8   = "CMD8 FAIL";
static const char *const SD_ERR_STR_NOCARD = "NO CARD DETECTED";
static const char *const SD_ERR_STR_ACMD41 = "ACMD41 TIMEOUT";
static const char *const SD_ERR_STR_CMD2   = "CMD2 (CID) FAIL";
static const char *const SD_ERR_STR_CMD3   = "CMD3 (RCA) FAIL";
static const char *const SD_ERR_STR_CMD7   = "CMD7 (SEL) FAIL";
static const char *const SD_ERR_STR_CMD9   = "CMD9 (CSD) FAIL";
static const char *const SD_ERR_STR_ACMD6  = "ACMD6 (4BIT) FAIL";
static const char *const SD_ERR_STR_CMD16  = "CMD16 FAIL";

/* ------------------------------------------------------------------ */
/* 底层命令收发                                                        */
/* ------------------------------------------------------------------ */
static int sd_send_cmd(uint8_t index, uint32_t arg, uint32_t resp_type,
                       uint32_t *resp)
{
    uint32_t tick = HAL_GetTick();

    /* 等待上一条命令结束 */
    while ((SDIO->STA & SDIO_STA_CMDACT) != 0U) {
        if ((HAL_GetTick() - tick) > 1000U) {
            return SD_ERR_CTIMEOUT;
        }
    }

    /* 清除命令相关状态标志 */
    SDIO->ICR = SDIO_ICR_CCRCFAILC | SDIO_ICR_CTIMEOUTC |
                SDIO_ICR_CMDRENDC | SDIO_ICR_CMDSENTC;

    SDIO->ARG = arg;

    /* 配置等待响应模式: 00=无 01=短 11=长 */
    uint32_t waitresp;
    if (resp_type == SD_RESP_R2) {
        waitresp = SDIO_CMD_WAITRESP_0 | SDIO_CMD_WAITRESP_1;
    } else if (resp_type == SD_RESP_NONE) {
        waitresp = 0U;
    } else {
        waitresp = SDIO_CMD_WAITRESP_0;
    }

    SDIO->CMD = ((uint32_t)index & SDIO_CMD_CMDINDEX) | waitresp | SDIO_CMD_CPSMEN;

    tick = HAL_GetTick();

    /* 无响应的命令: 等待命令发出 */
    if (resp_type == SD_RESP_NONE) {
        while ((SDIO->STA & SDIO_STA_CMDSENT) == 0U) {
            if ((HAL_GetTick() - tick) > 1000U) {
                return SD_ERR_CTIMEOUT;
            }
        }
        SDIO->ICR = SDIO_ICR_CMDSENTC;
        return 0;
    }

    /* 有响应的命令: 等待 CMDREND (或 R3 的 CCRCFAIL, OCR 无 CRC) */
    for (;;) {
        uint32_t sta = SDIO->STA;
        if ((sta & SDIO_STA_CTIMEOUT) != 0U) {
            SDIO->ICR = SDIO_ICR_CTIMEOUTC | SDIO_ICR_CMDRENDC | SDIO_ICR_CCRCFAILC;
            return SD_ERR_CTIMEOUT;
        }
        if ((sta & SDIO_STA_CMDREND) != 0U) {
            break;
        }
        if ((resp_type == SD_RESP_R3) && ((sta & SDIO_STA_CCRCFAIL) != 0U)) {
            SDIO->ICR = SDIO_ICR_CCRCFAILC;
            break;
        }
        if ((HAL_GetTick() - tick) > 1000U) {
            SDIO->ICR = SDIO_ICR_CTIMEOUTC | SDIO_ICR_CMDRENDC | SDIO_ICR_CCRCFAILC;
            return SD_ERR_CTIMEOUT;
        }
    }

    SDIO->ICR = SDIO_ICR_CMDRENDC | SDIO_ICR_CCRCFAILC | SDIO_ICR_CTIMEOUTC;

    if (resp != NULL) {
        if (resp_type == SD_RESP_R2) {
            resp[0] = SDIO->RESP1;
            resp[1] = SDIO->RESP2;
            resp[2] = SDIO->RESP3;
            resp[3] = SDIO->RESP4;
        } else {
            resp[0] = SDIO->RESP1;
        }
    }
    return 0;
}

/* ------------------------------------------------------------------ */
/* 数据收发                                                            */
/* ------------------------------------------------------------------ */

/* 配置数据路径状态机 (DPSM)。必须在发送 CMD17/CMD24 之前调用:
 * 先清 DCTRL 使 DTEN 产生 0->1 跳变启动 DPSM (与 ST HAL 一致)。 */
static void sd_data_prepare(uint32_t len, bool is_read)
{
    SDIO->ICR = SDIO_ICR_DCRCFAILC | SDIO_ICR_DTIMEOUTC | SDIO_ICR_RXOVERRC |
                SDIO_ICR_TXUNDERRC | SDIO_ICR_DATAENDC | SDIO_ICR_DBCKENDC |
                SDIO_ICR_STBITERRC;

    SDIO->DCTRL = 0U;
    SDIO->DTIMER = SD_DATA_TIMEOUT_REG;
    SDIO->DLEN = len;

    /* DTMODE 必须保持 0 = 块传输 (SD 卡仅支持块模式; 1 是 SDIO 卡的流模式,
     * 置 1 会导致数据 CRC 错/读出的数据错乱, 表现为读卡失败)。 */
    uint32_t dctrl = SDIO_DCTRL_DTEN |
                     (9U << SDIO_DCTRL_DBLOCKSIZE_Pos);
    if (is_read) {
        dctrl |= SDIO_DCTRL_DTDIR;
    }
    SDIO->DCTRL = dctrl;
}

/* 与 sd_data_prepare 相同, 但当 use_dma=1 时额外置位 DCTRL.DMAEN,
 * 让 SDIO 数据走 DMA2 S6 (RX) 完成搬移, 而不是 CPU 读 FIFO。 */
static void sd_data_prepare_opt(uint32_t len, bool is_read, bool use_dma)
{
    sd_data_prepare(len, is_read);
    if (use_dma) {
        SDIO->DCTRL |= SDIO_DCTRL_DMAEN;
    }
}

/* 检查数据错误标志, 有错误则清除并返回错误码 (同时写入 g_last_rw_error) */
static int sd_data_error(uint32_t sta, bool is_write)
{
    if ((sta & SDIO_STA_DCRCFAIL) != 0U) {
        SDIO->ICR = SDIO_ICR_DCRCFAILC;
        g_last_rw_error = SD_RW_ERR_CRC;
        return SD_ERR_DCRC;
    }
    if ((sta & SDIO_STA_DTIMEOUT) != 0U) {
        SDIO->ICR = SDIO_ICR_DTIMEOUTC;
        g_last_rw_error = SD_RW_ERR_DTIMEOUT;
        return SD_ERR_DTIMEOUT;
    }
    if (is_write) {
        if ((sta & SDIO_STA_TXUNDERR) != 0U) {
            SDIO->ICR = SDIO_ICR_TXUNDERRC;
            g_last_rw_error = SD_RW_ERR_TXUNDER;
            return SD_ERR_DCRC;
        }
    } else {
        if ((sta & SDIO_STA_RXOVERR) != 0U) {
            SDIO->ICR = SDIO_ICR_RXOVERRC;
            g_last_rw_error = SD_RW_ERR_RXOVER;
            return SD_ERR_DCRC;
        }
    }
    if ((sta & SDIO_STA_STBITERR) != 0U) {
        SDIO->ICR = SDIO_ICR_STBITERRC;
        g_last_rw_error = SD_RW_ERR_STARTBIT;
        return SD_ERR_DCRC;
    }
    return 0;
}

/* 等待数据计数器归零 (DATAEND) 并检查 CRC 结果 */
static int sd_wait_data_end(uint32_t tick, uint32_t timeout_ms, bool is_write)
{
    while ((SDIO->STA & SDIO_STA_DATAEND) == 0U) {
        int err = sd_data_error(SDIO->STA, is_write);
        if (err != 0) {
            return err;
        }
        if ((HAL_GetTick() - tick) > timeout_ms) {
            g_last_rw_error = SD_RW_ERR_DTIMEOUT;
            return SD_ERR_DTIMEOUT;
        }
    }
    /* 短暂等待 CRC 校验结果 (DCRCFAIL=失败) */
    uint32_t crc_tick = HAL_GetTick();
    while ((HAL_GetTick() - crc_tick) < 20U) {
        if ((SDIO->STA & SDIO_STA_DCRCFAIL) != 0U) {
            SDIO->ICR = SDIO_ICR_DCRCFAILC;
            g_last_rw_error = SD_RW_ERR_CRC;
            return SD_ERR_DCRC;
        }
    }
    SDIO->ICR = SDIO_ICR_DATAENDC | SDIO_ICR_DBCKENDC | SDIO_ICR_DCRCFAILC |
                SDIO_ICR_DTIMEOUTC;
    return 0;
}

/* 从接收 FIFO 读数据 (DPSM 已由 sd_data_prepare 配置并启动, 不等 DATAEND) */
static int sd_read_fifo_data(uint8_t *buf, uint32_t len, uint32_t timeout_ms)
{
    uint32_t words = len / 4U;
    uint32_t tick = HAL_GetTick();
    uint8_t *p = buf;

    while (words > 0U) {
        uint32_t sta = SDIO->STA;
        int err = sd_data_error(sta, false);
        if (err != 0) {
            return err;
        }
        if ((sta & SDIO_STA_RXFIFOHF) != 0U) {
            uint32_t n = (words >= 8U) ? 8U : words;
            for (uint32_t i = 0U; i < n; ++i) {
                uint32_t data = SDIO->FIFO;
                *p++ = (uint8_t)(data & 0xFFU);
                *p++ = (uint8_t)((data >> 8U) & 0xFFU);
                *p++ = (uint8_t)((data >> 16U) & 0xFFU);
                *p++ = (uint8_t)((data >> 24U) & 0xFFU);
            }
            words -= n;
        } else if ((sta & SDIO_STA_RXDAVL) != 0U) {
            uint32_t data = SDIO->FIFO;
            *p++ = (uint8_t)(data & 0xFFU);
            *p++ = (uint8_t)((data >> 8U) & 0xFFU);
            *p++ = (uint8_t)((data >> 16U) & 0xFFU);
            *p++ = (uint8_t)((data >> 24U) & 0xFFU);
            --words;
        }
        if ((HAL_GetTick() - tick) > timeout_ms) {
            g_last_rw_error = SD_RW_ERR_DTIMEOUT;
            return SD_ERR_DTIMEOUT;
        }
    }
    return 0;
}

/* 单块读: 读数据 + 等 DATAEND + 检查 CRC */
static int sd_read_fifo(uint8_t *buf, uint32_t len, uint32_t timeout_ms)
{
    uint32_t tick = HAL_GetTick();
    int err = sd_read_fifo_data(buf, len, timeout_ms);
    if (err != 0) {
        return err;
    }
    return sd_wait_data_end(tick, timeout_ms, false);
}

/* 向发送 FIFO 填数据 (DPSM 已由 sd_data_prepare 配置并启动) */
static int sd_write_fifo(const uint8_t *buf, uint32_t len, uint32_t timeout_ms)
{
    uint32_t words = len / 4U;
    uint32_t tick = HAL_GetTick();
    const uint8_t *p = buf;

    while (words > 0U) {
        uint32_t sta = SDIO->STA;
        int err = sd_data_error(sta, true);
        if (err != 0) {
            return err;
        }
        if ((sta & SDIO_STA_TXFIFOHE) != 0U) {
            uint32_t n = (words >= 8U) ? 8U : words;
            for (uint32_t i = 0U; i < n; ++i) {
                uint32_t data = (uint32_t)(*p++);
                data |= ((uint32_t)(*p++) << 8U);
                data |= ((uint32_t)(*p++) << 16U);
                data |= ((uint32_t)(*p++) << 24U);
                SDIO->FIFO = data;
            }
            words -= n;
        }
        if ((HAL_GetTick() - tick) > timeout_ms) {
            g_last_rw_error = SD_RW_ERR_DTIMEOUT;
            return SD_ERR_DTIMEOUT;
        }
    }
    return sd_wait_data_end(tick, timeout_ms, true);
}

/* 等待卡片完成内部编程 (写入后 DAT0 忙检测, 通过 CMD13 查询状态) */
static int sd_wait_card_ready(uint32_t timeout_ms)
{
    uint32_t tick = HAL_GetTick();
    uint32_t resp = 0U;

    do {
        if (sd_send_cmd(SD_CMD_SEND_STATUS, ((uint32_t)g_rca) << 16U,
                        SD_RESP_R1, &resp) != 0) {
            return SD_ERR_CMD;
        }
        if (((resp & SD_R1_READY_FOR_DATA) != 0U) &&
            ((resp & SD_R1_STATE_MASK) == SD_R1_STATE_TRAN)) {
            return 0;
        }
    } while ((HAL_GetTick() - tick) < timeout_ms);

    return SD_ERR_BUSY;
}

/* ------------------------------------------------------------------ */
/* 引脚与时钟初始化                                                    */
/* ------------------------------------------------------------------ */
static void sd_pins_init(void)
{
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();

    GPIO_InitTypeDef gpio = {0};

    /* SDIO_SCK = PC12, 推挽, 无上拉 */
    gpio.Pin = GPIO_PIN_12;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF12_SDIO;
    HAL_GPIO_Init(GPIOC, &gpio);

    /* SDIO_CMD = PD2, 推挽, 上拉 */
    gpio.Pin = GPIO_PIN_2;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOD, &gpio);

    /* SDIO_D0..D3 = PC8..PC11, 推挽, 上拉 */
    gpio.Pin = GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10 | GPIO_PIN_11;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOC, &gpio);
}

static void sd_power_on(void)
{
    /* 上电时序 (RM0090): POWERUP -> POWERON */
    SDIO->POWER = SDIO_POWER_PWRCTRL_1;                    /* POWERUP  */
    HAL_Delay(2U);
    SDIO->POWER = SDIO_POWER_PWRCTRL_0 | SDIO_POWER_PWRCTRL_1;  /* POWERON */
    HAL_Delay(2U);

    /* 使能卡片时钟: 1-bit 模式, 低速 (~654kHz) */
    SDIO->CLKCR = (SD_CLK_INIT_DIV & SDIO_CLKCR_CLKDIV) | SDIO_CLKCR_CLKEN;
}

/* ------------------------------------------------------------------ */
/* 容量解析 (从 CSD)                                                  */
/* ------------------------------------------------------------------ */
static void sd_parse_csd(void)
{
    uint8_t csd[16];
    for (uint32_t i = 0U; i < 4U; ++i) {
        uint32_t w = g_sd.csd[i];
        csd[i * 4U + 0U] = (uint8_t)(w >> 24U);
        csd[i * 4U + 1U] = (uint8_t)(w >> 16U);
        csd[i * 4U + 2U] = (uint8_t)(w >> 8U);
        csd[i * 4U + 3U] = (uint8_t)(w);
    }

    uint8_t struct_v = (uint8_t)(csd[0] >> 6U);  /* CSD_STRUCTURE [127:126] */
    uint32_t blocks = 0U;

    if (struct_v >= 1U) {
        /* CSD v2.0 (SDHC/SDXC): C_SIZE = bits[69:48] */
        uint32_t c_size = ((uint32_t)(csd[7] & 0x3FU) << 16U) |
                          ((uint32_t)csd[8] << 8U) |
                          (uint32_t)csd[9];
        blocks = (c_size + 1U) * 1024U;
    } else {
        /* CSD v1.0 (SDSC) */
        uint32_t read_bl_len = (uint32_t)(csd[5] >> 6U);
        uint32_t c_size = ((uint32_t)(csd[6] & 0x03U) << 10U) |
                          ((uint32_t)csd[7] << 2U) |
                          ((uint32_t)csd[8] >> 6U);
        uint32_t c_size_mult = (((uint32_t)(csd[9] & 0x03U)) << 1U) |
                               ((uint32_t)csd[10] >> 7U);
        uint32_t mult = 1UL << (c_size_mult + 2U);
        uint32_t block_len = 1UL << read_bl_len;
        blocks = (c_size + 1U) * mult * (block_len / 512U);
    }

    g_sd.blocks = blocks;
    g_sd.capacity_mb = blocks >> 11U;   /* blocks*512 / 1MiB */
    g_sd.type = g_sdhc ? SD_TYPE_SDHC : SD_TYPE_SDSC;
}

/* ------------------------------------------------------------------ */
/* SDIO 读卡 DMA (DMA2 Stream6 Ch4 = SDIO RX)                           */
/* ------------------------------------------------------------------ */
#define SD_DMA_STREAM  DMA2_Stream6
#define SD_DMA_ERR     (DMA_HISR_TEIF6 | DMA_HISR_DMEIF6 | DMA_HISR_FEIF6)
#define SD_DMA_CLR_ALL (DMA_HIFCR_CFEIF6 | DMA_HIFCR_CDMEIF6 | DMA_HIFCR_CTEIF6 | \
                        DMA_HIFCR_CHTIF6 | DMA_HIFCR_CTCIF6)

static bool g_sd_dma_init = false;

/* 数据缓冲必须非 CCM (DMA 无法访问 0x10000000)、4 字节对齐、长度 4 的倍数,
 * 否则退回轮询 FIFO (sd_read_fifo_data)。 */
static bool sd_dma_capable(const uint8_t *buf, uint32_t len)
{
    uint32_t a = (uint32_t)buf;
    return ((a & 0x10000000U) == 0U) && ((a & 3U) == 0U) && ((len & 3U) == 0U);
}

static void sd_dma_init(void)
{
    if (g_sd_dma_init) {
        return;
    }
    __HAL_RCC_DMA2_CLK_ENABLE();
    SD_DMA_STREAM->CR = 0U;
    while ((SD_DMA_STREAM->CR & DMA_SxCR_EN) != 0U) {
    }
    SD_DMA_STREAM->PAR  = (uint32_t)(&SDIO->FIFO);
    SD_DMA_STREAM->M0AR = 0U;
    SD_DMA_STREAM->NDTR = 0U;
    SD_DMA_STREAM->FCR  = 0U;
    /* Ch4 = SDIO DR; 外设->内存 (DIR=00); 32 位; 内存地址自增 */
    SD_DMA_STREAM->CR = (4U << DMA_SxCR_CHSEL_Pos) | DMA_SxCR_MSIZE_1 |
                        DMA_SxCR_PSIZE_1 | DMA_SxCR_MINC;
    g_sd_dma_init = true;
}

/* DMA 尝试的硬性上限: 读 8KB 在 3.36MHz 下仅约几 ms, 远超正常所需时间。
 * DMA 若在此期限内未完成 (通道/时序问题) 立即放弃回退轮询, 避免卡 SD 数秒。 */
#define SD_DMA_TRY_MS 60U

/* 应答进一个误区: SDIO-DMA 必须在发 CMD 之前就把 DMA 配置好并使能,
 * 因为卡响应命令后立即开始推数据到 FIFO, DMA 若未就绪会 RXOVERR/丢数。
 * 故拆成 sd_dma_start (发命令前调用, 置 DMAEN 并 enable 流)
 *   与 sd_dma_wait  (发命令后调用, 等转移完成/DMA 错误)。
 * 调用者 (sd_read_blocks) 保证:
 *   1) 已先调 sd_data_prepare_opt(/.../len, true, use_dma) 置好 DMAEN;
 *   2) 正确编排这两个调用的先后。 */

/* 幂等初始化并返回是否适合 DMA (缓冲须 SRAM+4 对齐+长度 4 倍数) */
static int sd_dma_start(uint8_t *buf, uint32_t len)
{
    if (!sd_dma_capable(buf, len)) {
        return -1;
    }
    sd_dma_init();

    while ((SD_DMA_STREAM->CR & DMA_SxCR_EN) != 0U) {
    }
    DMA2->HIFCR = SD_DMA_CLR_ALL;

    SD_DMA_STREAM->NDTR = len >> 2U;
    SD_DMA_STREAM->M0AR = (uint32_t)buf;
    SD_DMA_STREAM->CR |= DMA_SxCR_EN;   /* 在 CMD 之前已就绪, 数据一到即搬移 */
    return 0;
}

/* 等待 DMA 转移完成 (DMA 错误/CRC/超时则返回 -1)。成功返回 0。 */
static int sd_dma_wait(uint32_t timeout_ms)
{
    if (timeout_ms > SD_DMA_TRY_MS) {
        timeout_ms = SD_DMA_TRY_MS;
    }

    uint32_t tick = HAL_GetTick();
    for (;;) {
        uint32_t d = DMA2->HISR;
        uint32_t sta = SDIO->STA;

        if ((d & SD_DMA_ERR) != 0U) {
            SD_DMA_STREAM->CR &= ~DMA_SxCR_EN;
            DMA2->HIFCR = SD_DMA_CLR_ALL;
            return -1;
        }
        if ((sta & SDIO_STA_DCRCFAIL) != 0U) {
            SDIO->ICR = SDIO_ICR_DCRCFAILC;
            SD_DMA_STREAM->CR &= ~DMA_SxCR_EN;
            DMA2->HIFCR = SD_DMA_CLR_ALL;
            g_last_rw_error = SD_RW_ERR_CRC;
            return -1;
        }
        if (((sta & SDIO_STA_DTIMEOUT) != 0U) || ((sta & SDIO_STA_RXOVERR) != 0U)) {
            SDIO->ICR = SDIO_ICR_DTIMEOUTC | SDIO_ICR_RXOVERRC;
            SD_DMA_STREAM->CR &= ~DMA_SxCR_EN;
            DMA2->HIFCR = SD_DMA_CLR_ALL;
            g_last_rw_error = SD_RW_ERR_DTIMEOUT;
            return -1;
        }
        if (((d & DMA_HISR_TCIF6) != 0U) && ((sta & SDIO_STA_DATAEND) != 0U)) {
            /* 传输完成: 再短暂等待 CRC 结果 */
            int crc_err = 0;
            uint32_t crc_tick = HAL_GetTick();
            while ((HAL_GetTick() - crc_tick) < 20U) {
                if ((SDIO->STA & SDIO_STA_DCRCFAIL) != 0U) {
                    crc_err = 1;
                    SDIO->ICR = SDIO_ICR_DCRCFAILC;
                    break;
                }
            }
            SD_DMA_STREAM->CR &= ~DMA_SxCR_EN;
            SDIO->ICR = SDIO_ICR_DATAENDC | SDIO_ICR_DBCKENDC | SDIO_ICR_DCRCFAILC |
                        SDIO_ICR_DTIMEOUTC | SDIO_ICR_RXOVERRC;
            DMA2->HIFCR = SD_DMA_CLR_ALL;
            if (crc_err) {
                g_last_rw_error = SD_RW_ERR_CRC;
                return -1;
            }
            return 0;
        }
        if ((HAL_GetTick() - tick) > timeout_ms) {
            SD_DMA_STREAM->CR &= ~DMA_SxCR_EN;
            DMA2->HIFCR = SD_DMA_CLR_ALL;
            g_last_rw_error = SD_RW_ERR_DTIMEOUT;
            return -1;
        }
    }
}

/* ------------------------------------------------------------------ */
/* 对外 API                                                            */
/* ------------------------------------------------------------------ */
int SD_Init(SD_CardInfo *info)
{
    uint32_t resp[4] = {0, 0, 0, 0};
    uint32_t ocr = 0U;
    uint32_t tick;
    bool cmd8_ok = false;

    g_init = false;
    g_sdhc = false;
    g_rca = 0U;
    g_last_error = NULL;

    /* 复位 SDIO 外设, 避免上一次失败留下的脏状态 */
    __HAL_RCC_SDIO_FORCE_RESET();
    __HAL_RCC_SDIO_RELEASE_RESET();

    /* 引脚 + 外设 + 上电 + 低速时钟 */
    sd_pins_init();
    __HAL_RCC_SDIO_CLK_ENABLE();
    sd_power_on();
    HAL_Delay(5U);   /* 让卡片完成上电并接收 >= 74 个时钟 */

    /* CMD0: GO_IDLE_STATE (硬件自动生成 CRC) */
    if (sd_send_cmd(SD_CMD_GO_IDLE, 0U, SD_RESP_NONE, NULL) != 0) {
        g_last_error = SD_ERR_STR_CMD0;
        return SD_ERR_CMD;
    }
    HAL_Delay(2U);

    /* CMD8: SEND_IF_COND, 只有 SD v2.0+ 才会响应 */
    if (sd_send_cmd(SD_CMD_SEND_IF_COND, 0x1AAU, SD_RESP_R1, resp) == 0) {
        /* 检查电压范围 (2.7-3.6V) 与回送校验模式 */
        if ((resp[0] & 0xFFFU) != 0x1AAU) {
            g_last_error = SD_ERR_STR_CMD8;
            return SD_ERR_CMD;
        }
        g_sdhc = true;   /* 可能是 SDHC/SDXC, 具体看 ACMD41 返回的 CCS */
        cmd8_ok = true;  /* 卡回应了 CMD8 => 卡已在总线上被识别 */
    } else {
        g_sdhc = false;  /* SD v1.x, 或 CMD 线上没有卡 */
    }

    /* ACMD41: SD_SEND_OP_COND, 轮询直到卡片上电完成。
     * 参数必须包含电压窗口 (bits[23:0] = 2.7~3.6V) 与 HCS 位,
     * 只传 HCS 位 (0x40000000) 会让部分卡拒绝完成上电。
     * 对 CMD55 超时做有限重试; 若 CMD8 都没回应, 判定为没插卡/接触不良。 */
    tick = HAL_GetTick();
    uint32_t cmd55_fails = 0U;
    g_last_ocr = 0U;
    do {
        if (sd_send_cmd(SD_CMD_APP_CMD, 0U, SD_RESP_R1, resp) != 0) {
            if (++cmd55_fails > 50U) {
                g_last_error = cmd8_ok ? SD_ERR_STR_ACMD41 : SD_ERR_STR_NOCARD;
                return SD_ERR_CMD;
            }
            HAL_Delay(1U);
            continue;
        }
        cmd55_fails = 0U;

        uint32_t arg = g_sdhc ? 0x40FF8000UL : 0x00FF8000UL;
        if (sd_send_cmd(SD_CMD_APP_OP_COND, arg, SD_RESP_R3, &ocr) != 0) {
            g_last_error = cmd8_ok ? SD_ERR_STR_ACMD41 : SD_ERR_STR_NOCARD;
            return SD_ERR_CMD;
        }
        g_last_ocr = ocr;
        if ((ocr & (1UL << 31U)) != 0U) {
            break;   /* 卡片上电完成 */
        }
        HAL_Delay(2U);
    } while ((HAL_GetTick() - tick) < 3000U);

    if ((ocr & (1UL << 31U)) == 0U) {
        g_last_error = cmd8_ok ? SD_ERR_STR_ACMD41 : SD_ERR_STR_NOCARD;
        return SD_ERR_BUSY;   /* 初始化超时 */
    }

    /* CCS (bit30) 置位 => SDHC/SDXC (块寻址) */
    g_sdhc = ((ocr & (1UL << 30U)) != 0U);

    /* CMD2: ALL_SEND_CID, 读取 CID */
    if (sd_send_cmd(SD_CMD_ALL_SEND_CID, 0U, SD_RESP_R2, resp) != 0) {
        g_last_error = SD_ERR_STR_CMD2;
        return SD_ERR_CMD;
    }
    g_sd.cid[0] = resp[0];
    g_sd.cid[1] = resp[1];
    g_sd.cid[2] = resp[2];
    g_sd.cid[3] = resp[3];

    /* CMD3: SEND_RELATIVE_ADDR, 获取 RCA */
    if (sd_send_cmd(SD_CMD_SEND_REL_ADDR, 0U, SD_RESP_R1, resp) != 0) {
        g_last_error = SD_ERR_STR_CMD3;
        return SD_ERR_CMD;
    }
    g_rca = (uint16_t)(resp[0] >> 16U);

    /* CMD9: SEND_CSD, 读取 CSD 计算容量。
     * 按标准流程应在选卡(CMD7)之前、卡处于 standby 状态时发送,
     * 严格卡不接受在 transfer 状态下读 CSD。 */
    if (sd_send_cmd(SD_CMD_SEND_CSD, ((uint32_t)g_rca) << 16U,
                    SD_RESP_R2, resp) != 0) {
        g_last_error = SD_ERR_STR_CMD9;
        return SD_ERR_CMD;
    }
    g_sd.csd[0] = resp[0];
    g_sd.csd[1] = resp[1];
    g_sd.csd[2] = resp[2];
    g_sd.csd[3] = resp[3];
    sd_parse_csd();

    /* CMD7: SELECT_CARD, 选中该卡 */
    if (sd_send_cmd(SD_CMD_SEL_DESEL, ((uint32_t)g_rca) << 16U,
                    SD_RESP_R1, resp) != 0) {
        g_last_error = SD_ERR_STR_CMD7;
        return SD_ERR_CMD;
    }

    /* ACMD6: 切 4-bit 总线 (开启全部 DAT0~DAT3)。
     * 注意: 卡已分配 RCA 并被选中, CMD55 必须携带 RCA<<16。 */
    if (sd_send_cmd(SD_CMD_APP_CMD, ((uint32_t)g_rca) << 16U,
                    SD_RESP_R1, resp) != 0) {
        g_last_error = SD_ERR_STR_ACMD6;
        return SD_ERR_CMD;
    }
    if (sd_send_cmd(SD_CMD_APP_BUS_WIDTH, 2U, SD_RESP_R1, resp) != 0) {
        g_last_error = SD_ERR_STR_ACMD6;
        return SD_ERR_CMD;
    }
    /* SDIO 外设切换到 4-bit 总线。
     * 注意: WIDBUS 为 2bit 字段, WIDBUS_0(0x0800)=4bit, WIDBUS_1(0x1000)=8bit,
     * 命名是位位置而非模式编号, SD 卡最多 4bit 必须用 WIDBUS_0。 */
    SDIO->CLKCR = (SDIO->CLKCR & ~SDIO_CLKCR_WIDBUS) | SDIO_CLKCR_WIDBUS_0;

    /* CMD16: SET_BLOCKLEN = 512 */
    if (sd_send_cmd(SD_CMD_SET_BLOCKLEN, SD_BLOCK_SIZE, SD_RESP_R1, resp) != 0) {
        g_last_error = SD_ERR_STR_CMD16;
        return SD_ERR_CMD;
    }

    /* 数据时钟: 无外部上拉时保持与初始化同速 (~654 kHz) 最可靠 */
    SDIO->CLKCR = (SDIO->CLKCR & ~SDIO_CLKCR_CLKDIV) | SD_CLK_DATA_DIV;

    g_init = true;
    g_last_error = NULL;
    if (info != NULL) {
        *info = g_sd;
    }
    return 0;
}

static int sd_read_blocks(uint32_t block, uint8_t *buf, uint32_t count, bool use_dma)
{
    uint32_t resp = 0U;

    if ((!g_init) || (buf == NULL) || (count == 0U)) {
        g_last_rw_error = SD_RW_ERR_CMD;
        return SD_ERR_GENERIC;
    }

    g_last_rw_error = SD_RW_ERR_NONE;

    /* 多块读 (CMD18): 顺序读取, 显著减少命令开销 */
    if (count > 1U) {
        uint32_t addr = g_sdhc ? block : (block * SD_BLOCK_SIZE);
        uint32_t total = SD_BLOCK_SIZE * count;

        sd_data_prepare_opt(total, true, use_dma);
        if (use_dma && (sd_dma_start(buf, total) != 0)) {
            use_dma = false;   /* 缓冲不适合 DMA, 改轮询 */
        }
        if (sd_send_cmd(SD_CMD_READ_MULTIPLE, addr, SD_RESP_R1, &resp) != 0) {
            g_last_rw_error = SD_RW_ERR_CMD;
            return SD_ERR_CMD;
        }
        if ((resp & SD_R1_ERR_MASK) != 0U) {
            g_last_rw_error = SD_RW_ERR_CMD;
            return SD_ERR_CMD;
        }
        if (use_dma) {
            if (sd_dma_wait(5000U) != 0) {
                /* DMA 失败: 中止多块传输, 由调用层回退轮询重读 */
                SDIO->ICR = SDIO_ICR_DCRCFAILC | SDIO_ICR_DTIMEOUTC | SDIO_ICR_RXOVERRC |
                            SDIO_ICR_TXUNDERRC | SDIO_ICR_DATAENDC | SDIO_ICR_DBCKENDC |
                            SDIO_ICR_STBITERRC;
                (void)sd_send_cmd(SD_CMD_STOP_TRANSM, 0U, SD_RESP_R1, &resp);
                return SD_ERR_DCRC;
            }
        } else {
            /* 轮询读取 (DMA 不可用或回退) */
            if (sd_read_fifo_data(buf, total, 5000U) != 0) {
                return SD_ERR_DCRC;
            }
        }
        /* 多块读时卡可能仍在发数据, 会触发 RXOVERR, 忽略它 */
        SDIO->ICR = SDIO_ICR_RXOVERRC;
        /* 停止多块传输 */
        if (sd_send_cmd(SD_CMD_STOP_TRANSM, 0U, SD_RESP_R1, &resp) != 0) {
            g_last_rw_error = SD_RW_ERR_CMD;
            return SD_ERR_CMD;
        }
        /* 等待数据传输结束 (忽略 RXOVERR) */
        uint32_t tick = HAL_GetTick();
        while ((SDIO->STA & SDIO_STA_DATAEND) == 0U) {
            uint32_t sta = SDIO->STA;
            if ((sta & SDIO_STA_DCRCFAIL) != 0U) {
                SDIO->ICR = SDIO_ICR_DCRCFAILC;
                g_last_rw_error = SD_RW_ERR_CRC;
                return SD_ERR_DCRC;
            }
            if ((sta & SDIO_STA_DTIMEOUT) != 0U) {
                SDIO->ICR = SDIO_ICR_DTIMEOUTC;
                g_last_rw_error = SD_RW_ERR_DTIMEOUT;
                return SD_ERR_DTIMEOUT;
            }
            if ((sta & SDIO_STA_STBITERR) != 0U) {
                SDIO->ICR = SDIO_ICR_STBITERRC;
                g_last_rw_error = SD_RW_ERR_STARTBIT;
                return SD_ERR_DCRC;
            }
            if ((HAL_GetTick() - tick) > 5000U) {
                g_last_rw_error = SD_RW_ERR_DTIMEOUT;
                return SD_ERR_DTIMEOUT;
            }
        }
        SDIO->ICR = SDIO_ICR_DATAENDC | SDIO_ICR_DCRCFAILC | SDIO_ICR_DTIMEOUTC |
                    SDIO_ICR_RXOVERRC;
        return 0;
    }

    /* 单块读 (CMD17) */
    {
        uint32_t addr = g_sdhc ? block : (block * SD_BLOCK_SIZE);
        sd_data_prepare_opt(SD_BLOCK_SIZE, true, use_dma);
        if (use_dma && (sd_dma_start(buf, SD_BLOCK_SIZE) != 0)) {
            use_dma = false;   /* 缓冲不适合 DMA, 改轮询 */
        }
        if (sd_send_cmd(SD_CMD_READ_SINGLE, addr, SD_RESP_R1, &resp) != 0) {
            g_last_rw_error = SD_RW_ERR_CMD;
            return SD_ERR_CMD;
        }
        if ((resp & SD_R1_ERR_MASK) != 0U) {
            g_last_rw_error = SD_RW_ERR_CMD;
            return SD_ERR_CMD;
        }
        if (use_dma) {
            if (sd_dma_wait(3000U) != 0) {
                return SD_ERR_DCRC;
            }
        } else {
            if (sd_read_fifo(buf, SD_BLOCK_SIZE, 3000U) != 0) {
                return SD_ERR_DCRC;
            }
        }
    }
    return 0;
}

int SD_ReadBlocks(uint32_t block, uint8_t *buf, uint32_t count)
{
    /* SDIO 读卡统一走轮询: 大块 (多块/长距离) DMA 读取不稳定 (超时/CRC 失败),
     * 会拖慢开机并导致大文件批量读取失败 (图片打不开、音频不播放)。
     * 真正需要 DMA 卸载 CPU 的是 DAC 输出 (TIM6+DMA1), 与本路径无关。
     * 轮询在 3.36MHz 下读 8KB 约 4.8ms, 配合 32KB CCM 环形缓冲完全够用。
     * 故这里强制 use_dma=false, DMA 通路代码保留仅供后续调试。 */
    int r = sd_read_blocks(block, buf, count, false);
    return r;
}

int SD_WriteBlocks(uint32_t block, const uint8_t *buf, uint32_t count)
{
    uint32_t resp = 0U;

    if ((!g_init) || (buf == NULL) || (count == 0U)) {
        g_last_rw_error = SD_RW_ERR_CMD;
        return SD_ERR_GENERIC;
    }

    g_last_rw_error = SD_RW_ERR_NONE;
    for (uint32_t i = 0U; i < count; ++i) {
        /* SDHC/SDXC 用块地址(块号), SDSC 用字节地址(块号*512) */
        uint32_t addr = g_sdhc ? (block + i) : ((block + i) * SD_BLOCK_SIZE);

        /* 先配置 DPSM (写方向), 再发 CMD24 (与 ST HAL 一致) */
        sd_data_prepare(SD_BLOCK_SIZE, false);
        if (sd_send_cmd(SD_CMD_WRITE_SINGLE, addr, SD_RESP_R1, &resp) != 0) {
            g_last_rw_error = SD_RW_ERR_CMD;
            return SD_ERR_CMD;
        }
        if ((resp & SD_R1_ERR_MASK) != 0U) {
            g_last_rw_error = SD_RW_ERR_CMD;
            return SD_ERR_CMD;
        }
        if (sd_write_fifo(buf, SD_BLOCK_SIZE, 3000U) != 0) {
            return SD_ERR_DCRC;   /* 具体错误已由 sd_write_fifo 写入 g_last_rw_error */
        }
        /* 等待卡片完成擦写 (DAT0 忙检测) */
        if (sd_wait_card_ready(5000U) != 0) {
            g_last_rw_error = SD_RW_ERR_BUSY;
            return SD_ERR_BUSY;
        }
        buf += SD_BLOCK_SIZE;
    }
    return 0;
}

bool SD_IsCardReady(void)
{
    return g_init;
}

const char *SD_GetLastInitError(void)
{
    return g_last_error;
}

uint32_t SD_GetLastOCR(void)
{
    return g_last_ocr;
}

int SD_GetLastRWError(void)
{
    return g_last_rw_error;
}
