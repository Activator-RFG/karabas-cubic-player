// Lossless FLAC audio player (8/16/24-bit, mono/stereo, 8..96 kHz) via pure-integer dr_flac.
#pragma once
#include <stdint.h>
#include "fmt.h"

int flac_fpga_start(const play_src_t *src, uint32_t size, play_progress_t progress);
void flac_fpga_service(void);
int flac_fpga_active(void);
int flac_fpga_finished(void);
void flac_fpga_stop(void);
const char *flac_fpga_error(void);
const char *flac_fpga_title(void);
int flac_fpga_position(uint32_t *cur, uint32_t *total);
void flac_fpga_info(fmt_info_t *o);
void flac_fpga_audio(fmt_audio_t *o);
int flac_fpga_get_volume(void);
int flac_fpga_set_volume(int v);
int flac_fpga_pause(int on);
int flac_fpga_chan_state(fmt_chan_state_t *out, int max_ch);
int flac_fpga_chan_scope(int ch, int16_t *dst, int n);
