// Multi-format AdLib / OPL2 / OPL3 music engine for Karabas Go (Hardware OPL3 in FPGA + SW fallback)
// Supports: DRO (v1/v2), RAW (Rdos), IMF/WLF (id Software), CMF (Creative), HSC, RAD (v1/v1.1),
//           AMD (AMUSIC), SA2/SAT (Surprise! AdLib Tracker v1..v9), LDS (Tyrian),
//           D00 (EdLib / JCH v0..v4 + subsongs), A2M (AdLib Tracker II v1..v14).
#pragma once
#include <stdint.h>
#include "fmt.h"

enum {
  ADLIB_AUTO = 0,
  ADLIB_DRO,
  ADLIB_RAW,
  ADLIB_IMF,
  ADLIB_WLF,
  ADLIB_CMF,
  ADLIB_HSC,
  ADLIB_RAD,
  ADLIB_AMD,
  ADLIB_SA2,
  ADLIB_SAT,
  ADLIB_LDS,
  ADLIB_D00,
  ADLIB_A2M
};

int  adlib_fpga_start(const play_src_t *src, uint32_t size, int hint, play_progress_t progress);
void adlib_fpga_service(void);
void adlib_fpga_stop(void);
int  adlib_fpga_active(void);
int  adlib_fpga_finished(void);
int  adlib_fpga_subsong(int delta, int *cur1, int *total);
const char *adlib_fpga_error(void);
const char *adlib_fpga_title(void);
int  adlib_fpga_position(uint32_t *cur, uint32_t *total);
void adlib_fpga_info(fmt_info_t *o);
void adlib_fpga_audio(fmt_audio_t *o);
int  adlib_fpga_get_volume(void);
int  adlib_fpga_set_volume(int v);
int  adlib_fpga_pause(int on);
int  adlib_fpga_inst_name(int idx1, char *dst, int cap);
int  adlib_fpga_chan_state(fmt_chan_state_t *out, int max_ch);
int  adlib_fpga_chan_scope(int ch, int16_t *dst, int n);
int  adlib_fpga_pattern_dump(fmt_pat_cell_t *dst, int max_rows, int ch_off, int max_ch);
