// Atari ST / Amstrad CPC / ZX Spectrum YM2149 (.ym) player on FPGA hardware YM2149
// Supports YM2!, YM3!, YM3b, YM4!, YM5!, YM6! (uncompressed & LHA -lh0/-lh4/-lh5/-lh6)
#pragma once
#include <stdint.h>
#include "fmt.h"

int ym_fpga_start(const play_src_t *src, uint32_t size, play_progress_t progress);
void ym_fpga_service(void);
int ym_fpga_active(void);
int ym_fpga_finished(void);
void ym_fpga_stop(void);
const char *ym_fpga_error(void);
const char *ym_fpga_title(void);
int ym_fpga_position(uint32_t *cur, uint32_t *total);
void ym_fpga_info(fmt_info_t *o);
void ym_fpga_audio(fmt_audio_t *o);
int ym_fpga_get_volume(void);
int ym_fpga_set_volume(int v);
int ym_fpga_pause(int on);
int ym_fpga_inst_name(int idx1, char *dst, int cap);
int ym_fpga_chan_state(fmt_chan_state_t *out, int max_ch);
int ym_fpga_chan_scope(int ch, int16_t *dst, int n);
