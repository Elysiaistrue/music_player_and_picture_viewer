#pragma once

#include <stdbool.h>

#include "fatfs.h"
#include "wav_player.h"   /* audio_stop_fn / audio_stream_play */

/* MP3 播放 (minimp3 解码 -> 8kHz 交织立体声 -> 共用播放引擎)。 */
audio_ctrl mp3_play(FAT_FILE *f, audio_stop_fn stop);
