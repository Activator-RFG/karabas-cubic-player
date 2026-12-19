#include <stddef.h>
#include "fpga.h"
#include "mp3_fpga.h"
#include "it_fpga.h"
#include "s3m_fpga.h"
#include "stm_fpga.h"
#include "sid_fpga.h"
#include "xmp_fpga.h"
#include "midi_fpga.h"
#include "wav_fpga.h"
#include "ym_fpga.h"
#include "vgm_fpga.h"
#include "adlib_fpga.h"
#include "flac_fpga.h"
#include "ogg_fpga.h"
#include "cop_fpga.h"
#include "tfm_fpga.h"
#include "fur_fpga.h"
#include "ay_emul_fpga.h"
#include "zx_dac_fpga.h"
#include "con_fpga.h"

// The active player. Only one of MOD/XM is started at a time (the player stops the previous one).
int fpga_active(void) {
  return fpga_mod_active() || fpga_xm_active() || pt3_active() || it_fpga_active() || s3m_fpga_active() || stm_fpga_active() || sid_fpga_active() || mp3_active() || xmp_fpga_active() || midi_fpga_active() || wav_fpga_active() || ym_fpga_active() || vgm_fpga_active() || adlib_fpga_active() || flac_fpga_active() || ogg_fpga_active() || cop_fpga_active() || tfm_fpga_active() || fur_fpga_active() || ay_emul_active() || zx_dac_active() || con_active();
}

/* The song played its order list once: the player moves on (the engine may keep
   looping for the reference comparison, repeat != 0). */
int fpga_completed(void) { return fpga_xm_completed(); }

int fpga_finished(void) {
  return fpga_xm_finished() || fpga_mod_finished() || pt3_finished() || it_fpga_finished() || s3m_fpga_finished() || stm_fpga_finished() || sid_fpga_finished() || mp3_finished() || xmp_fpga_finished() || midi_fpga_finished() || wav_fpga_finished() || ym_fpga_finished() || vgm_fpga_finished() || adlib_fpga_finished() || flac_fpga_finished() || ogg_fpga_finished() || cop_fpga_finished() || tfm_fpga_finished() || fur_fpga_finished() || ay_emul_finished() || zx_dac_finished() || con_finished();
}

void fpga_service(void) {
  if (fpga_mod_active()) fpga_mod_service();
  else if (fpga_xm_active()) fpga_xm_service();
  else if (pt3_active()) pt3_service();
  else if (it_fpga_active()) it_fpga_service();
  else if (s3m_fpga_active()) s3m_fpga_service();
  else if (stm_fpga_active()) stm_fpga_service();
  else if (sid_fpga_active()) sid_fpga_service();
  else if (mp3_active()) mp3_service();
  else if (xmp_fpga_active()) xmp_fpga_service();
  else if (midi_fpga_active()) midi_fpga_service();
  else if (wav_fpga_active()) wav_fpga_service();
  else if (ym_fpga_active()) ym_fpga_service();
  else if (vgm_fpga_active()) vgm_fpga_service();
  else if (adlib_fpga_active()) adlib_fpga_service();
  else if (flac_fpga_active()) flac_fpga_service();
  else if (ogg_fpga_active()) ogg_fpga_service();
  else if (cop_fpga_active()) cop_fpga_service();
  else if (tfm_fpga_active()) tfm_fpga_service();
  else if (fur_fpga_active()) fur_fpga_service();
  else if (ay_emul_active()) ay_emul_service();
  else if (zx_dac_active()) zx_dac_service();
  else if (con_active()) con_service();
}

void fpga_stop(void) {
  fpga_mod_stop();
  fpga_xm_stop();
  pt3_stop();
  it_fpga_stop();
  s3m_fpga_stop();
  stm_fpga_stop();
  sid_fpga_stop();
  mp3_stop();
  xmp_fpga_stop();
  midi_fpga_stop();
  wav_fpga_stop();
  ym_fpga_stop();
  vgm_fpga_stop();
  adlib_fpga_stop();
  flac_fpga_stop();
  ogg_fpga_stop();
  cop_fpga_stop();
  tfm_fpga_stop();
  fur_fpga_stop();
  ay_emul_stop();
  zx_dac_stop();
  con_stop();
}

const char *fpga_error(void) {
  if (fpga_xm_active()) return fpga_xm_error();
  if (fpga_mod_active()) return fpga_mod_error();
  if (pt3_active()) return pt3_error();
  if (it_fpga_active()) return it_fpga_error();
  if (s3m_fpga_active()) return s3m_fpga_error();
  if (stm_fpga_active()) return stm_fpga_error();
  if (sid_fpga_active()) return sid_fpga_error();
  if (mp3_active()) return mp3_error();
  if (xmp_fpga_active()) return xmp_fpga_error();
  if (midi_fpga_active()) return midi_fpga_error();
  if (wav_fpga_active()) return wav_fpga_error();
  if (ym_fpga_active()) return ym_fpga_error();
  if (vgm_fpga_active()) return vgm_fpga_error();
  if (adlib_fpga_active()) return adlib_fpga_error();
  if (flac_fpga_active()) return flac_fpga_error();
  if (ogg_fpga_active()) return ogg_fpga_error();
  if (cop_fpga_active()) return cop_fpga_error();
  if (tfm_fpga_active()) return tfm_fpga_error();
  if (fur_fpga_active()) return fur_fpga_error();
  if (ay_emul_active()) return ay_emul_error();
  if (zx_dac_active()) return zx_dac_error();
  if (con_active()) return con_error();
  return "";
}

const char *fpga_warning(void);

const char *fpga_title(void) {
  if (fpga_xm_active()) return fpga_xm_title();
  if (fpga_mod_active()) return fpga_mod_title();
  if (pt3_active()) return pt3_title();
  if (it_fpga_active()) return it_fpga_title();
  if (s3m_fpga_active()) return s3m_fpga_title();
  if (stm_fpga_active()) return stm_fpga_title();
  if (sid_fpga_active()) return sid_fpga_title();
  if (mp3_active()) return mp3_title();
  if (xmp_fpga_active()) return xmp_fpga_title();
  if (midi_fpga_active()) return midi_fpga_title();
  if (wav_fpga_active()) return wav_fpga_title();
  if (ym_fpga_active()) return ym_fpga_title();
  if (vgm_fpga_active()) return vgm_fpga_title();
  if (adlib_fpga_active()) return adlib_fpga_title();
  if (flac_fpga_active()) return flac_fpga_title();
  if (ogg_fpga_active()) return ogg_fpga_title();
  if (cop_fpga_active()) return cop_fpga_title();
  if (tfm_fpga_active()) return tfm_fpga_title();
  if (fur_fpga_active()) return fur_fpga_title();
  if (ay_emul_active()) return ay_emul_title();
  if (zx_dac_active()) return zx_dac_title();
  if (con_active()) return con_title();
  return "";
}

int fpga_position(uint32_t *cur, uint32_t *total) {
  if (fpga_xm_active()) return fpga_xm_position(cur, total);
  if (fpga_mod_active()) return fpga_mod_position(cur, total);
  if (pt3_active()) return pt3_position(cur, total);
  if (it_fpga_active()) return it_fpga_position(cur, total);
  if (s3m_fpga_active()) return s3m_fpga_position(cur, total);
  if (stm_fpga_active()) return stm_fpga_position(cur, total);
  if (sid_fpga_active()) return sid_fpga_position(cur, total);
  if (mp3_active()) return mp3_position(cur, total);
  if (xmp_fpga_active()) return xmp_fpga_position(cur, total);
  if (midi_fpga_active()) return midi_fpga_position(cur, total);
  if (wav_fpga_active()) return wav_fpga_position(cur, total);
  if (ym_fpga_active()) return ym_fpga_position(cur, total);
  if (vgm_fpga_active()) return vgm_fpga_position(cur, total);
  if (adlib_fpga_active()) return adlib_fpga_position(cur, total);
  if (flac_fpga_active()) return flac_fpga_position(cur, total);
  if (ogg_fpga_active()) return ogg_fpga_position(cur, total);
  if (cop_fpga_active()) return cop_fpga_position(cur, total);
  if (tfm_fpga_active()) return tfm_fpga_position(cur, total);
  if (fur_fpga_active()) return fur_fpga_position(cur, total);
  if (ay_emul_active()) return ay_emul_position(cur, total);
  if (zx_dac_active()) return zx_dac_position(cur, total);
  if (con_active()) return con_position(cur, total);
  return 0;
}

void fpga_info(fmt_info_t *o) {
  if (fpga_xm_active()) fpga_xm_info(o);
  else if (fpga_mod_active()) fpga_mod_info(o);
  else if (pt3_active()) pt3_info(o);
  else if (it_fpga_active()) it_fpga_info(o);
  else if (s3m_fpga_active()) s3m_fpga_info(o);
  else if (stm_fpga_active()) stm_fpga_info(o);
  else if (sid_fpga_active()) sid_fpga_info(o);
  else if (mp3_active()) mp3_info(o);
  else if (xmp_fpga_active()) xmp_fpga_info(o);
  else if (midi_fpga_active()) midi_fpga_info(o);
  else if (wav_fpga_active()) wav_fpga_info(o);
  else if (ym_fpga_active()) ym_fpga_info(o);
  else if (vgm_fpga_active()) vgm_fpga_info(o);
  else if (adlib_fpga_active()) adlib_fpga_info(o);
  else if (flac_fpga_active()) flac_fpga_info(o);
  else if (ogg_fpga_active()) ogg_fpga_info(o);
  else if (cop_fpga_active()) cop_fpga_info(o);
  else if (tfm_fpga_active()) tfm_fpga_info(o);
  else if (fur_fpga_active()) fur_fpga_info(o);
  else if (ay_emul_active()) ay_emul_info(o);
  else if (zx_dac_active()) zx_dac_info(o);
  else if (con_active()) con_info(o);
}

void fpga_audio(fmt_audio_t *o) {
  if (fpga_xm_active()) fpga_xm_audio(o);
  else if (fpga_mod_active()) fpga_mod_audio(o);
  else if (pt3_active()) pt3_audio(o);
  else if (it_fpga_active()) it_fpga_audio(o);
  else if (s3m_fpga_active()) s3m_fpga_audio(o);
  else if (stm_fpga_active()) stm_fpga_audio(o);
  else if (sid_fpga_active()) sid_fpga_audio(o);
  else if (mp3_active()) mp3_audio(o);
  else if (xmp_fpga_active()) xmp_fpga_audio(o);
  else if (midi_fpga_active()) midi_fpga_audio(o);
  else if (wav_fpga_active()) wav_fpga_audio(o);
  else if (ym_fpga_active()) ym_fpga_audio(o);
  else if (vgm_fpga_active()) vgm_fpga_audio(o);
  else if (adlib_fpga_active()) adlib_fpga_audio(o);
  else if (flac_fpga_active()) flac_fpga_audio(o);
  else if (ogg_fpga_active()) ogg_fpga_audio(o);
  else if (cop_fpga_active()) cop_fpga_audio(o);
  else if (tfm_fpga_active()) tfm_fpga_audio(o);
  else if (fur_fpga_active()) fur_fpga_audio(o);
  else if (ay_emul_active()) ay_emul_audio(o);
  else if (zx_dac_active()) zx_dac_audio(o);
  else if (con_active()) con_audio(o);
}

int fpga_get_volume(void) {
  if (fpga_xm_active()) return fpga_xm_get_volume();
  if (fpga_mod_active()) return fpga_mod_get_volume();
  if (pt3_active()) return pt3_get_volume();
  if (it_fpga_active()) return it_fpga_get_volume();
  if (s3m_fpga_active()) return s3m_fpga_get_volume();
  if (stm_fpga_active()) return stm_fpga_get_volume();
  if (sid_fpga_active()) return sid_fpga_get_volume();
  if (mp3_active()) return mp3_get_volume();
  if (xmp_fpga_active()) return xmp_fpga_get_volume();
  if (midi_fpga_active()) return midi_fpga_get_volume();
  if (wav_fpga_active()) return wav_fpga_get_volume();
  if (ym_fpga_active()) return ym_fpga_get_volume();
  if (vgm_fpga_active()) return vgm_fpga_get_volume();
  if (adlib_fpga_active()) return adlib_fpga_get_volume();
  if (flac_fpga_active()) return flac_fpga_get_volume();
  if (ogg_fpga_active()) return ogg_fpga_get_volume();
  if (cop_fpga_active()) return cop_fpga_get_volume();
  if (tfm_fpga_active()) return tfm_fpga_get_volume();
  if (fur_fpga_active()) return fur_fpga_get_volume();
  if (ay_emul_active()) return ay_emul_volume();
  if (zx_dac_active()) return zx_dac_volume();
  if (con_active()) return con_volume();
  return 64;
}

int fpga_set_volume(int v) {
  if (fpga_xm_active()) return fpga_xm_set_volume(v);
  if (fpga_mod_active()) return fpga_mod_set_volume(v);
  if (pt3_active()) return pt3_set_volume(v);
  if (it_fpga_active()) return it_fpga_set_volume(v);
  if (s3m_fpga_active()) return s3m_fpga_set_volume(v);
  if (stm_fpga_active()) return stm_fpga_set_volume(v);
  if (sid_fpga_active()) return sid_fpga_set_volume(v);
  if (mp3_active()) return mp3_set_volume(v);
  if (xmp_fpga_active()) return xmp_fpga_set_volume(v);
  if (midi_fpga_active()) return midi_fpga_set_volume(v);
  if (wav_fpga_active()) return wav_fpga_set_volume(v);
  if (ym_fpga_active()) return ym_fpga_set_volume(v);
  if (vgm_fpga_active()) return vgm_fpga_set_volume(v);
  if (adlib_fpga_active()) return adlib_fpga_set_volume(v);
  if (flac_fpga_active()) return flac_fpga_set_volume(v);
  if (ogg_fpga_active()) return ogg_fpga_set_volume(v);
  if (cop_fpga_active()) return cop_fpga_set_volume(v);
  if (tfm_fpga_active()) return tfm_fpga_set_volume(v);
  if (fur_fpga_active()) return fur_fpga_set_volume(v);
  if (ay_emul_active()) return ay_emul_set_volume(v);
  if (zx_dac_active()) return zx_dac_set_volume(v);
  if (con_active()) return con_set_volume(v);
  return v;
}

int fpga_seek(int32_t delta_s) {
  if (it_fpga_active()) return it_fpga_seek(delta_s);
  if (xmp_fpga_active()) return xmp_fpga_seek(delta_s);
  if (wav_fpga_active()) return wav_fpga_seek(delta_s);
  return -1;
}

int fpga_pause(int on) {
  if (fpga_xm_active()) return fpga_xm_pause(on);
  if (fpga_mod_active()) return fpga_mod_pause(on);
  if (pt3_active()) return pt3_pause(on);
  if (it_fpga_active()) return it_fpga_pause(on);
  if (s3m_fpga_active()) return s3m_fpga_pause(on);
  if (stm_fpga_active()) return stm_fpga_pause(on);
  if (sid_fpga_active()) return sid_fpga_pause(on);
  if (mp3_active()) return mp3_pause(on);
  if (xmp_fpga_active()) return xmp_fpga_pause(on);
  if (midi_fpga_active()) return midi_fpga_pause(on);
  if (wav_fpga_active()) return wav_fpga_pause(on);
  if (ym_fpga_active()) return ym_fpga_pause(on);
  if (vgm_fpga_active()) return vgm_fpga_pause(on);
  if (adlib_fpga_active()) return adlib_fpga_pause(on);
  if (flac_fpga_active()) return flac_fpga_pause(on);
  if (ogg_fpga_active()) return ogg_fpga_pause(on);
  if (cop_fpga_active()) return cop_fpga_pause(on);
  if (tfm_fpga_active()) return tfm_fpga_pause(on);
  if (fur_fpga_active()) return fur_fpga_pause(on);
  if (ay_emul_active()) return ay_emul_pause(on);
  if (zx_dac_active()) return zx_dac_pause(on);
  if (con_active()) return con_pause(on);
  return 0;
}

static int e_init(void) { return 0; }
static int e_stop(void) { fpga_stop(); return 0; }
static const char *e_ver(void) { return "1.1"; }
static const char *e_err(void) { return fpga_error(); }

const char *fpga_warning(void) {
  if (sid_fpga_active()) return sid_fpga_warning();
  return NULL;
}

int fpga_pattern_dump(fmt_pat_cell_t *dst, int max_rows, int ch_off, int max_ch) {
  if (fpga_mod_active()) return fpga_mod_pattern_dump(dst, max_rows, ch_off, max_ch);
  if (s3m_fpga_active()) return s3m_fpga_pattern_dump(dst, max_rows, ch_off, max_ch);
  if (stm_fpga_active()) return stm_fpga_pattern_dump(dst, max_rows, ch_off, max_ch);
  if (fpga_xm_active())  return fpga_xm_pattern_dump(dst, max_rows, ch_off, max_ch);
  if (it_fpga_active())  return it_fpga_pattern_dump(dst, max_rows, ch_off, max_ch);
  if (xmp_fpga_active()) return xmp_fpga_pattern_dump(dst, max_rows, ch_off, max_ch);
  if (midi_fpga_active()) return midi_fpga_pattern_dump(dst, max_rows, ch_off, max_ch);
  if (adlib_fpga_active()) return adlib_fpga_pattern_dump(dst, max_rows, ch_off, max_ch);
  if (cop_fpga_active()) return cop_fpga_pattern_dump(dst, max_rows, ch_off, max_ch);
  if (tfm_fpga_active()) return tfm_fpga_pattern_dump(dst, max_rows, ch_off, max_ch);
  if (fur_fpga_active()) return fur_fpga_pattern_dump(dst, max_rows, ch_off, max_ch);
  if (zx_dac_active())   return zx_dac_pattern_dump(dst, max_rows, ch_off, max_ch);
  return 0;
}

int fpga_inst_name(int idx1, char *dst, int cap) {
  if (!dst || cap <= 0) return 0;
  dst[0] = 0;
  if (fpga_mod_active()) return fpga_mod_inst_name(idx1, dst, cap);
  if (s3m_fpga_active()) return s3m_fpga_inst_name(idx1, dst, cap);
  if (stm_fpga_active()) return stm_fpga_inst_name(idx1, dst, cap);
  if (fpga_xm_active())  return fpga_xm_inst_name(idx1, dst, cap);
  if (it_fpga_active())  return it_fpga_inst_name(idx1, dst, cap);
  if (xmp_fpga_active()) return xmp_fpga_inst_name(idx1, dst, cap);
  if (midi_fpga_active()) return midi_fpga_inst_name(idx1, dst, cap);
  if (ym_fpga_active())   return ym_fpga_inst_name(idx1, dst, cap);
  if (vgm_fpga_active())  return vgm_fpga_inst_name(idx1, dst, cap);
  if (adlib_fpga_active()) return adlib_fpga_inst_name(idx1, dst, cap);
  if (cop_fpga_active())   return cop_fpga_inst_name(idx1, dst, cap);
  if (tfm_fpga_active())   return tfm_fpga_inst_name(idx1, dst, cap);
  if (fur_fpga_active())   return fur_fpga_inst_name(idx1, dst, cap);
  if (con_active())        return con_inst_name(idx1, dst, cap);
  return 0;
}

int fpga_chan_state(fmt_chan_state_t *out, int max_ch) {
  if (!out || max_ch <= 0) return 0;
  if (fpga_mod_active()) return fpga_mod_chan_state(out, max_ch);
  if (s3m_fpga_active()) return s3m_fpga_chan_state(out, max_ch);
  if (stm_fpga_active()) return stm_fpga_chan_state(out, max_ch);
  if (fpga_xm_active())  return fpga_xm_chan_state(out, max_ch);
  if (it_fpga_active())  return it_fpga_chan_state(out, max_ch);
  if (xmp_fpga_active()) return xmp_fpga_chan_state(out, max_ch);
  if (midi_fpga_active()) return midi_fpga_chan_state(out, max_ch);
  if (ym_fpga_active())   return ym_fpga_chan_state(out, max_ch);
  if (vgm_fpga_active())  return vgm_fpga_chan_state(out, max_ch);
  if (adlib_fpga_active()) return adlib_fpga_chan_state(out, max_ch);
  if (mp3_active())       return mp3_chan_state(out, max_ch);
  if (flac_fpga_active()) return flac_fpga_chan_state(out, max_ch);
  if (ogg_fpga_active()) return ogg_fpga_chan_state(out, max_ch);
  if (cop_fpga_active()) return cop_fpga_chan_state(out, max_ch);
  if (tfm_fpga_active()) return tfm_fpga_chan_state(out, max_ch);
  if (fur_fpga_active()) return fur_fpga_chan_state(out, max_ch);
  if (con_active())      return con_chan_state(out, max_ch);
  return 0;
}

int fpga_chan_scope(int ch, int16_t *dst, int n) {
  if (!dst || n <= 0) return 0;
  if (fpga_mod_active()) return fpga_mod_chan_scope(ch, dst, n);
  if (s3m_fpga_active()) return s3m_fpga_chan_scope(ch, dst, n);
  if (stm_fpga_active()) return stm_fpga_chan_scope(ch, dst, n);
  if (fpga_xm_active())  return fpga_xm_chan_scope(ch, dst, n);
  if (it_fpga_active())  return it_fpga_chan_scope(ch, dst, n);
  if (xmp_fpga_active()) return xmp_fpga_chan_scope(ch, dst, n);
  if (midi_fpga_active()) return midi_fpga_chan_scope(ch, dst, n);
  if (ym_fpga_active())   return ym_fpga_chan_scope(ch, dst, n);
  if (vgm_fpga_active())  return vgm_fpga_chan_scope(ch, dst, n);
  if (adlib_fpga_active()) return adlib_fpga_chan_scope(ch, dst, n);
  if (mp3_active())       return mp3_chan_scope(ch, dst, n);
  if (flac_fpga_active()) return flac_fpga_chan_scope(ch, dst, n);
  if (ogg_fpga_active()) return ogg_fpga_chan_scope(ch, dst, n);
  if (cop_fpga_active()) return cop_fpga_chan_scope(ch, dst, n);
  if (tfm_fpga_active()) return tfm_fpga_chan_scope(ch, dst, n);
  if (fur_fpga_active()) return fur_fpga_chan_scope(ch, dst, n);
  if (ay_emul_active())  return ay_emul_chan_scope(ch, dst, n);
  if (zx_dac_active())   return zx_dac_chan_scope(ch, dst, n);
  if (con_active())      return con_chan_scope(ch, dst, n);
  return 0;
}

int fpga_tracker_mixer_kind(void) {
  if (fpga_xm_active())  return fpga_xm_hw_active()  ? 2 : 1;
  if (s3m_fpga_active()) return s3m_fpga_hw_active() ? 2 : 1;
  if (it_fpga_active())  return it_fpga_hw_active()  ? 2 : 1;
  if (xmp_fpga_active()) return xmp_fpga_hw_active() ? 2 : 1;
  return 0;
}

__attribute__((noinline))
int fpga_subsong(int delta, int *cur1, int *total) {
  if (con_active())        return con_subsong(delta, cur1, total);
  if (sid_fpga_active())   return sid_fpga_subsong(delta, cur1, total);
  if (ay_emul_active())    return ay_emul_subsong(delta, cur1, total);
  if (midi_fpga_active())  return midi_fpga_subsong(delta, cur1, total);
  if (adlib_fpga_active()) return adlib_fpga_subsong(delta, cur1, total);
  return 0;
}

const play_engine_t fpga_engine = { "FPGA", e_init, e_stop, e_ver, e_err, fpga_service, fpga_active,
                                    fpga_title, fpga_position, fpga_info, fpga_audio,
                                    fpga_get_volume, fpga_set_volume, fpga_pause, fpga_warning,
                                    fpga_seek };
