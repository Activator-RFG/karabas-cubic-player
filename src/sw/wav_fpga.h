// Uncompressed PCM WAV player (8/16-bit, mono/stereo, up to 32 MB in SDRAM)
#pragma once
#include <stdint.h>
#include "fmt.h"

int wav_fpga_start(const play_src_t *src, uint32_t size, play_progress_t progress);
void wav_fpga_service(void);
int wav_fpga_active(void);
int wav_fpga_finished(void);
void wav_fpga_stop(void);
const char *wav_fpga_error(void);
const char *wav_fpga_title(void);
int wav_fpga_position(uint32_t *cur, uint32_t *total);
void wav_fpga_info(fmt_info_t *o);
void wav_fpga_audio(fmt_audio_t *o);
int wav_fpga_get_volume(void);
int wav_fpga_set_volume(int v);
int wav_fpga_pause(int on);
int wav_fpga_seek(int32_t delta_s);
