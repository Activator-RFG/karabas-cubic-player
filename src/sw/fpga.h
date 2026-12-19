// The FPGA playback engine: the MOD (ProTracker) and XM (FastTracker II) players on the VexRiscv.
// The format modules call fpga_mod_start() / fpga_xm_start(); the unified fpga_* dispatches to
// the active player, so the player core and the skins see one engine.
#pragma once
#include <stdint.h>
#include "fmt.h"

// MOD
int fpga_mod_start(const play_src_t *src, uint32_t size, play_progress_t progress);
void fpga_mod_service(void);
int fpga_mod_active(void);
int fpga_mod_finished(void);
const char *s3m_fpga_debug(void);
void fpga_mod_stop(void);
const char *fpga_mod_error(void);
const char *fpga_mod_title(void);
int fpga_mod_position(uint32_t *cur, uint32_t *total);
void fpga_mod_info(fmt_info_t *o);
void fpga_mod_audio(fmt_audio_t *o);
int fpga_mod_get_volume(void);
int fpga_mod_set_volume(int v);
int fpga_mod_pause(int on);
int fpga_mod_pattern_dump(fmt_pat_cell_t *dst, int max_rows, int ch_off, int max_ch);
int fpga_mod_inst_name(int idx1, char *dst, int cap);
int fpga_mod_chan_state(fmt_chan_state_t *out, int max_ch);
int fpga_mod_chan_scope(int ch, int16_t *dst, int n);

// XM
int fpga_xm_start(const play_src_t *src, uint32_t size, play_progress_t progress);
void fpga_xm_service(void);
int fpga_xm_active(void);
int fpga_xm_hw_active(void);
int fpga_xm_finished(void);
int fpga_xm_completed(void);
void fpga_xm_stop(void);
const char *fpga_xm_error(void);
const char *fpga_xm_title(void);
const char *fpga_xm_debug(void);
int fpga_xm_position(uint32_t *cur, uint32_t *total);
void fpga_xm_info(fmt_info_t *o);
void fpga_xm_audio(fmt_audio_t *o);
int fpga_xm_get_volume(void);
int fpga_xm_set_volume(int v);
int fpga_xm_pause(int on);
int fpga_xm_pattern_dump(fmt_pat_cell_t *dst, int max_rows, int ch_off, int max_ch);
int fpga_xm_inst_name(int idx1, char *dst, int cap);
int fpga_xm_chan_state(fmt_chan_state_t *out, int max_ch);
int fpga_xm_chan_scope(int ch, int16_t *dst, int n);

// PT3
int pt3_start(const play_src_t *src, uint32_t size, play_progress_t progress);
int pt2_start(const play_src_t *src, uint32_t size, play_progress_t progress);
int stc_start(const play_src_t *src, uint32_t size, play_progress_t progress);
int pt1_start(const play_src_t *src, uint32_t size, play_progress_t progress);
int asc_start(const play_src_t *src, uint32_t size, play_progress_t progress);
int psc_start(const play_src_t *src, uint32_t size, play_progress_t progress);
int sqt_start(const play_src_t *src, uint32_t size, play_progress_t progress);
int stp_start(const play_src_t *src, uint32_t size, play_progress_t progress);
int vtx_start(const play_src_t *src, uint32_t size, play_progress_t progress);
int psg_start(const play_src_t *src, uint32_t size, play_progress_t progress);
int vt2_start(const play_src_t *src, uint32_t size, play_progress_t progress);
int ftc_start(const play_src_t *src, uint32_t size, play_progress_t progress);
int gtr_start(const play_src_t *src, uint32_t size, play_progress_t progress);
int st3_start(const play_src_t *src, uint32_t size, play_progress_t progress);
int fym_start(const play_src_t *src, uint32_t size, play_progress_t progress);
int st1_start(const play_src_t *src, uint32_t size, play_progress_t progress);
int ayc_start(const play_src_t *src, uint32_t size, play_progress_t progress);
int ay_start_pair(int fmt0, const uint8_t *d0, uint32_t sz0,
                  int fmt1, const uint8_t *d1, uint32_t sz1,
                  uint32_t file_size, const char *title_ovr);
void pt3_service(void);
int pt3_active(void);
void pt3_stop(void);
const char *pt3_error(void);
const char *pt3_title(void);
int pt3_position(uint32_t *cur, uint32_t *total);
void pt3_info(fmt_info_t *o);
void pt3_audio(fmt_audio_t *o);
int pt3_get_volume(void);
int pt3_set_volume(int v);
int pt3_pause(int on);
int pt3_finished(void);

// the unified engine
void fpga_service(void);
int fpga_active(void);
int fpga_finished(void);
int fpga_completed(void);
void fpga_stop(void);
const char *fpga_error(void);
const char *fpga_title(void);
int fpga_position(uint32_t *cur, uint32_t *total);
void fpga_info(fmt_info_t *o);
void fpga_audio(fmt_audio_t *o);
int fpga_get_volume(void);
int fpga_set_volume(int v);
int fpga_pause(int on);
int fpga_seek(int32_t delta_s);
int fpga_pattern_dump(fmt_pat_cell_t *dst, int max_rows, int ch_off, int max_ch);
int fpga_inst_name(int idx1, char *dst, int cap);
int fpga_chan_state(fmt_chan_state_t *out, int max_ch);
int fpga_chan_scope(int ch, int16_t *dst, int n);
int fpga_tracker_mixer_kind(void);
int fpga_subsong(int delta, int *cur1, int *total); // 0=N/A, 1=SW CPU, 2=HW FPGA

extern const play_engine_t fpga_engine;
