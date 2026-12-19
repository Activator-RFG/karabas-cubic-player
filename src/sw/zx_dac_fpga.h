#pragma once
#include <stdint.h>
#include "fmt.h"

enum {
  ZXDAC_FMT_CHI = 0,
  ZXDAC_FMT_DMM = 1,
  ZXDAC_FMT_DST = 2,
  ZXDAC_FMT_PDT = 3,
  ZXDAC_FMT_SQD = 4,
  ZXDAC_FMT_STR = 5,
  ZXDAC_FMT_ET1 = 6
};

int         zx_dac_start(int fmt_kind, const play_src_t *src, uint32_t size, play_progress_t progress);
void        zx_dac_service(void);
void        zx_dac_stop(void);
int         zx_dac_active(void);
int         zx_dac_finished(void);
int         zx_dac_pause(int on);
int         zx_dac_volume(void);
int         zx_dac_set_volume(int v);
const char *zx_dac_title(void);
const char *zx_dac_error(void);
int         zx_dac_position(uint32_t *cur, uint32_t *total);
void        zx_dac_info(fmt_info_t *o);
void        zx_dac_audio(fmt_audio_t *o);
int         zx_dac_pattern_dump(fmt_pat_cell_t *dst, int max_rows, int ch_off, int max_ch);
int         zx_dac_chan_scope(int ch, int16_t *out, int n);
