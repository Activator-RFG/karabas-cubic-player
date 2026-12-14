// Generic multi-format tracker engine powered by libxmp (MTM, 669, ULT, FAR, OKT, PTM, MDL, MED, etc.)
#pragma once
#include <stdint.h>
#include "fmt.h"

int xmp_fpga_start(const play_src_t *src, uint32_t size, play_progress_t progress);
void xmp_fpga_service(void);
int xmp_fpga_active(void);
int xmp_fpga_hw_active(void);
int xmp_fpga_finished(void);
void xmp_fpga_stop(void);
const char *xmp_fpga_error(void);
const char *xmp_fpga_title(void);
int xmp_fpga_position(uint32_t *cur, uint32_t *total);
void xmp_fpga_info(fmt_info_t *o);
void xmp_fpga_audio(fmt_audio_t *o);
int xmp_fpga_get_volume(void);
int xmp_fpga_set_volume(int v);
int xmp_fpga_pause(int on);
int xmp_fpga_seek(int32_t delta_s);
int xmp_fpga_pattern_dump(fmt_pat_cell_t *dst, int max_rows, int ch_off, int max_ch);
int xmp_fpga_inst_name(int idx1, char *dst, int cap);
int xmp_fpga_chan_state(fmt_chan_state_t *out, int max_ch);
int xmp_fpga_chan_scope(int ch, int16_t *dst, int n);
