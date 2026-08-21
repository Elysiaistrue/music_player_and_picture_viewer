#pragma once

#include <stdbool.h>

#include "fatfs.h"
#include "wav_player.h"   /* audio_stop_fn / audio_ctrl / audio_stream_play */

/* FLAC 播放 (dr_flac 流式解码 -> 8-bit 交织立体声 -> 共用播放引擎)。
 * 支持原生 FLAC (非 Ogg)。f 须已由 fat_open 打开并定位到文件头。 */
audio_ctrl flac_play(FAT_FILE *f, audio_stop_fn stop);

/* flac_play 返回后置位: 打开/头解析失败(典型为 FLAC 块过大超出内存池) */
extern bool flac_open_failed;