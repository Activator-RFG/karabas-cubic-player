// TurboSound FM (2x YM2203) player for Cubic Player (Karabas Edition)
// Supports: .tfc (TurboFM Compiled), .tfd (TurboFM Dump), .tf0/.tfe (TFM Music Maker v0.1-v1.3+), .tfm (auto)
#pragma once
#include <stdint.h>
#include "fmt.h"

int  tfm_fpga_start(const play_src_t *src, uint32_t size, play_progress_t progress);
int  tfm_fpga_start_mtc(const uint8_t *fm_buf, uint32_t fm_len,
                        int ay_fmt0, const uint8_t *ay_d0, uint32_t ay_sz0,
                        int ay_fmt1, const uint8_t *ay_d1, uint32_t ay_sz1,
                        uint32_t file_size, const char *title_ovr);
void tfm_fpga_service(void);
void tfm_fpga_stop(void);
int  tfm_fpga_active(void);
int  tfm_fpga_finished(void);
const char *tfm_fpga_error(void);
const char *tfm_fpga_title(void);
int  tfm_fpga_position(uint32_t *cur, uint32_t *total);
void tfm_fpga_info(fmt_info_t *o);
void tfm_fpga_audio(fmt_audio_t *o);
int  tfm_fpga_get_volume(void);
int  tfm_fpga_set_volume(int v);
int  tfm_fpga_pause(int on);
int  tfm_fpga_pattern_dump(fmt_pat_cell_t *dst, int max_rows, int ch_off, int max_ch);
int  tfm_fpga_inst_name(int idx1, char *dst, int cap);
int  tfm_fpga_chan_state(fmt_chan_state_t *out, int max_ch);
int  tfm_fpga_chan_scope(int ch, int16_t *dst, int n);
