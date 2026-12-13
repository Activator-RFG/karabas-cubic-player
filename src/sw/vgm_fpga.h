// Multi-chip VGM / VGZ player (SN76489, AY8910/YM2149, OPL/OPL2/OPL3, OPLL, YM2612+DAC, GB, NES)
#pragma once
#include <stdint.h>
#include "fmt.h"

int vgm_fpga_start(const play_src_t *src, uint32_t size, play_progress_t progress);
void vgm_fpga_service(void);
int vgm_fpga_active(void);
int vgm_fpga_finished(void);
void vgm_fpga_stop(void);
const char *vgm_fpga_error(void);
const char *vgm_fpga_title(void);
int vgm_fpga_position(uint32_t *cur, uint32_t *total);
void vgm_fpga_info(fmt_info_t *o);
void vgm_fpga_audio(fmt_audio_t *o);
int vgm_fpga_get_volume(void);
int vgm_fpga_set_volume(int v);
int vgm_fpga_pause(int on);
int vgm_fpga_inst_name(int idx1, char *dst, int cap);
int vgm_fpga_chan_state(fmt_chan_state_t *out, int max_ch);
int vgm_fpga_chan_scope(int ch, int16_t *dst, int n);

// OPL4 YRW801 ROM management (2 MB cache @ OPL4_ROM_CACHE)
void vgm_fpga_set_opl4_rom_path(const char *path);
int  vgm_fpga_load_opl4_rom_file(const char *path, play_progress_t progress);
int  vgm_fpga_opl4_rom_loaded(void);
const char *vgm_fpga_opl4_rom_path(void);
