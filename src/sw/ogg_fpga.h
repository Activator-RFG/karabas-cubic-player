// Fixed-point Ogg Vorbis audio player (.ogg) via Xiph.Org Tremor (libvorbisidec).
#pragma once
#include <stdint.h>
#include "fmt.h"

int ogg_fpga_start(const play_src_t *src, uint32_t size, play_progress_t progress);
void ogg_fpga_service(void);
int ogg_fpga_active(void);
int ogg_fpga_finished(void);
void ogg_fpga_stop(void);
const char *ogg_fpga_error(void);
const char *ogg_fpga_title(void);
int ogg_fpga_position(uint32_t *cur, uint32_t *total);
void ogg_fpga_info(fmt_info_t *o);
void ogg_fpga_audio(fmt_audio_t *o);
int ogg_fpga_get_volume(void);
int ogg_fpga_set_volume(int v);
int ogg_fpga_pause(int on);
int ogg_fpga_chan_state(fmt_chan_state_t *out, int max_ch);
int ogg_fpga_chan_scope(int ch, int16_t *dst, int n);
