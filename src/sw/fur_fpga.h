// Furnace (.fur) multi-chip tracker engine for Cubic Player (Karabas Edition).
// Supports INF2/SNG2 (>=v240) and INFO/SONG (<v240), INS2/INST, PATN/PATR, WAVE, SMP2/SMPL.
// Drives AY/YM2149 (incl. TurboSound), HW/SW OPL/OPL2/OPL3, YM2612/YM2203/YM2608/YM2610,
// SAA1099 (SAASound), SN76489, OPLL/VRC7, Game Boy, NES, SCC/SCC+, HuC6280, and PCM DAC.
#pragma once
#include <stdint.h>
#include "fmt.h"

int         fur_fpga_start(const play_src_t *src, uint32_t size, play_progress_t progress);
void        fur_fpga_service(void);
int         fur_fpga_active(void);
int         fur_fpga_finished(void);
void        fur_fpga_stop(void);
const char *fur_fpga_error(void);
const char *fur_fpga_title(void);
int         fur_fpga_position(uint32_t *cur, uint32_t *total);
void        fur_fpga_info(fmt_info_t *o);
void        fur_fpga_audio(fmt_audio_t *o);
int         fur_fpga_get_volume(void);
int         fur_fpga_set_volume(int v);
int         fur_fpga_pause(int on);
int         fur_fpga_pattern_dump(fmt_pat_cell_t *dst, int max_rows, int ch_off, int max_ch);
int         fur_fpga_inst_name(int idx1, char *dst, int cap);
int         fur_fpga_chan_state(fmt_chan_state_t *out, int max_ch);
int         fur_fpga_chan_scope(int ch, int16_t *dst, int n);
