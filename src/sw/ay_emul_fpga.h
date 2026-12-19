#pragma once
#include <stdint.h>
#include "fmt.h"

int         ay_emul_start(const play_src_t *src, uint32_t size, play_progress_t progress);
void        ay_emul_service(void);
void        ay_emul_stop(void);
int         ay_emul_active(void);
int         ay_emul_finished(void);
int         ay_emul_pause(int on);
int         ay_emul_volume(void);
int         ay_emul_set_volume(int v);
const char *ay_emul_title(void);
const char *ay_emul_error(void);
int         ay_emul_position(uint32_t *cur, uint32_t *total);
void        ay_emul_info(fmt_info_t *o);
void        ay_emul_audio(fmt_audio_t *o);
int         ay_emul_chan_scope(int ch, int16_t *out, int n);
int         ay_emul_subsong(int delta, int *cur1, int *total);
