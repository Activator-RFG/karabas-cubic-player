// E-Tracker (.cop) SAA1099 native player for Cubic Player (Karabas Edition)
#pragma once
#include <stdint.h>
#include "fmt.h"

int  cop_fpga_start(const play_src_t *src, uint32_t size, play_progress_t progress);
void cop_fpga_service(void);
void cop_fpga_stop(void);
int  cop_fpga_active(void);
int  cop_fpga_finished(void);
const char *cop_fpga_error(void);
const char *cop_fpga_title(void);
int  cop_fpga_position(uint32_t *cur, uint32_t *total);
void cop_fpga_info(fmt_info_t *o);
void cop_fpga_audio(fmt_audio_t *o);
int  cop_fpga_get_volume(void);
int  cop_fpga_set_volume(int v);
int  cop_fpga_pause(int on);
int  cop_fpga_pattern_dump(fmt_pat_cell_t *dst, int max_rows, int ch_off, int max_ch);
int  cop_fpga_inst_name(int idx1, char *dst, int cap);
int  cop_fpga_chan_state(fmt_chan_state_t *out, int max_ch);
int  cop_fpga_chan_scope(int ch, int16_t *dst, int n);
