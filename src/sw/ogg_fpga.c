// Fixed-point Ogg Vorbis player (.ogg) using Xiph.Org Tremor (libvorbisidec, zero floats!)
// Stages file into 32 MB SDRAM, reads via aligned 32-bit SDRAM->SRAM callback,
// decodes 1 chunk per service call, and emits straight to the 48 kHz DAC FIFO.
#include <string.h>
#include <stdint.h>
#include <stdio.h>
#include "tremor/ivorbisfile.h"
#include "ogg_fpga.h"
#include "mmio.h"
#include "audio.h"
#include "player_info.h"
#include "resample.h"
#include "sdram_fast.h"

#define OGG_CHUNK_FRAMES 512

typedef struct {
  const uint8_t *base;
  uint32_t size;
  uint32_t pos;
} ogg_mem_t;

static OggVorbis_File O_vf;
static int      O_vf_open = 0;
static ogg_mem_t O_mem;
static uint32_t O_rate = 44100;
static uint32_t O_chn = 2;
static uint32_t O_bitrate = 0;
static int64_t  O_total_frames = 0;
static uint64_t O_played_frames = 0;
static uint32_t O_file_size = 0;
static int      O_active = 0;
static int      O_ended = 0;
static int      O_paused = 0;
static int      O_vol = 64;
static char     O_err[48];
static char     O_title[128];
static rs_t     O_rs;
static int32_t  O_last_l = 0, O_last_r = 0, O_peak_l = 0, O_peak_r = 0;
static uint8_t  O_vu[FMT_CHANNELS];

static void ogg_set_err(const char *s) {
  int i = 0;
  for (; s && s[i] && i < (int)sizeof(O_err) - 1; i++) O_err[i] = s[i];
  O_err[i] = 0;
}

static size_t ogg_cb_read(void *ptr, size_t size, size_t nmemb, void *ds) {
  ogg_mem_t *m = (ogg_mem_t *)ds;
  if (!m || !size || !nmemb) return 0;
  uint32_t rem = (m->pos < m->size) ? (m->size - m->pos) : 0u;
  uint32_t req = (uint32_t)(size * nmemb);
  if (req > rem) req = (rem / (uint32_t)size) * (uint32_t)size;
  if (req > 0u) {
    sdram_copy_fast((uint8_t *)ptr, m->base + m->pos, req);
    m->pos += req;
  }
  return (size_t)(req / (uint32_t)size);
}

static int ogg_cb_seek(void *ds, ogg_int64_t off, int whence) {
  ogg_mem_t *m = (ogg_mem_t *)ds;
  if (!m) return -1;
  int64_t np = 0;
  if (whence == SEEK_SET) np = off;
  else if (whence == SEEK_CUR) np = (int64_t)m->pos + off;
  else if (whence == SEEK_END) np = (int64_t)m->size + off;
  else return -1;
  if (np < 0 || np > (int64_t)m->size) return -1;
  m->pos = (uint32_t)np;
  return 0;
}

static long ogg_cb_tell(void *ds) {
  ogg_mem_t *m = (ogg_mem_t *)ds;
  return m ? (long)m->pos : -1L;
}

static const ov_callbacks ogg_mem_cbs = {
  ogg_cb_read,
  ogg_cb_seek,
  NULL,
  ogg_cb_tell
};

static int ogg_ci_starts(const char *s, int len, const char *pfx) {
  int i = 0;
  while (pfx[i]) {
    if (i >= len) return 0;
    char a = s[i], b = pfx[i];
    if (a >= 'a' && a <= 'z') a = (char)(a - 32);
    if (b >= 'a' && b <= 'z') b = (char)(b - 32);
    if (a != b) return 0;
    i++;
  }
  return 1;
}

static void ogg_copy_tag(char *dst, int cap, const char *src, int len) {
  int o = 0;
  for (int i = 0; i < len && o < cap - 1; i++) {
    uint8_t c = (uint8_t)src[i];
    if (c >= 0x20) dst[o++] = (char)c;
  }
  while (o > 0 && dst[o - 1] == ' ') o--;
  dst[o] = 0;
}

void ogg_fpga_stop(void) {
  if (O_vf_open) {
    ov_clear(&O_vf);
    O_vf_open = 0;
  }
  O_active = 0;
  O_ended = 0;
  O_paused = 0;
  O_played_frames = 0;
  O_total_frames = 0;
  O_last_l = O_last_r = O_peak_l = O_peak_r = 0;
  memset(O_vu, 0, sizeof(O_vu));
  memset(&O_rs, 0, sizeof(O_rs));
}

int ogg_fpga_start(const play_src_t *src, uint32_t size, play_progress_t progress) {
  ogg_fpga_stop();
  if (!src || size < 64) { ogg_set_err("OGG: file too small"); return -1; }
  if (size > SDRAM_FILE_MAX) { ogg_set_err("OGG: over 32 MB"); return -1; }

  const uint8_t *buf = NULL;
  if (src->f) {
    uint32_t t0 = R_US;
    while (!(R_SDRAM & 1)) {
      if ((uint32_t)(R_US - t0) > 200000u) { ogg_set_err("OGG: SDRAM not ready"); return -1; }
    }
    uint8_t *dst = (uint8_t *)SDRAM_BASE;
    uint32_t off = 0;
    while (off < size) {
      uint32_t n = size - off;
      if (n > 8192u) n = 8192u;
      UINT got = 0;
      if (src_read((play_src_t *)src, off, dst + off, n, &got) != 0 || got == 0) {
        ogg_set_err("OGG: read error");
        return -1;
      }
      off += got;
      if (progress && ((off >> 16) != ((off - got) >> 16) || off == size)) progress(off, size);
    }
    buf = dst;
  } else {
    buf = src->mem;
  }

  O_mem.base = buf;
  O_mem.size = size;
  O_mem.pos = 0;
  if (ov_open_callbacks(&O_mem, &O_vf, NULL, 0, ogg_mem_cbs) != 0) {
    ogg_set_err("OGG: not Vorbis stream");
    return -1;
  }
  O_vf_open = 1;

  vorbis_info *vi = ov_info(&O_vf, -1);
  if (!vi || vi->channels <= 0 || vi->channels > 8 || vi->rate < 4000 || vi->rate > 96000) {
    ogg_set_err("OGG: unsupported rate/ch");
    ogg_fpga_stop();
    return -1;
  }
  O_rate = (uint32_t)vi->rate;
  O_chn = (uint32_t)vi->channels;
  O_bitrate = (vi->bitrate_nominal > 0) ? (uint32_t)(vi->bitrate_nominal / 1000) : 128u;
  O_total_frames = ov_pcm_total(&O_vf, -1);
  if (O_total_frames < 0) O_total_frames = 0;
  O_played_frames = 0;
  O_file_size = size;

  O_title[0] = 0;
  vorbis_comment *vc = ov_comment(&O_vf, -1);
  if (vc) {
    char artist[64], track[80];
    artist[0] = track[0] = 0;
    for (int i = 0; i < vc->comments; i++) {
      const char *cs = vc->user_comments[i];
      int cl = vc->comment_lengths[i];
      if (!track[0] && ogg_ci_starts(cs, cl, "TITLE="))
        ogg_copy_tag(track, sizeof(track), cs + 6, cl - 6);
      else if (!artist[0] && ogg_ci_starts(cs, cl, "ARTIST="))
        ogg_copy_tag(artist, sizeof(artist), cs + 7, cl - 7);
    }
    if (artist[0] && track[0]) {
      int o = 0;
      for (int i = 0; artist[i] && o < (int)sizeof(O_title) - 5; i++) O_title[o++] = artist[i];
      O_title[o++] = ' '; O_title[o++] = '-'; O_title[o++] = ' ';
      for (int i = 0; track[i] && o < (int)sizeof(O_title) - 1; i++) O_title[o++] = track[i];
      O_title[o] = 0;
    } else if (track[0]) {
      int o = 0;
      for (int i = 0; track[i] && o < (int)sizeof(O_title) - 1; i++) O_title[o++] = track[i];
      O_title[o] = 0;
    }
  }

  rs_init(&O_rs, O_rate);
  info_begin();
  O_active = 1;
  O_ended = 0;
  O_paused = 0;
  O_err[0] = 0;
  return 0;
}

__attribute__((noinline)) void ogg_fpga_service(void) {
  if (!O_active || O_paused || O_ended || !O_vf_open) return;

  // Decode at most ONE chunk per call so keys and 30 FPS UI/analyzers stay fluid.
  uint32_t need = (O_rate < 24000u) ? 3200u : 1200u;
  if ((uint32_t)audio_free() < need) return;

  ogg_int32_t **pcm = NULL;
  long got = 0;
  for (int tries = 0; tries < 2; tries++) {
    int sec = 0;
    got = ov_read_pcm32(&O_vf, &pcm, OGG_CHUNK_FRAMES, &sec);
    if (got >= 0) break;
  }
  if (got == 0) {
    O_ended = 1;
    O_active = 0;
    return;
  }
  if (got < 0 || !pcm) return;

  vorbis_info *vi = ov_info(&O_vf, -1);
  if (vi && ((uint32_t)vi->rate != O_rate || (uint32_t)vi->channels != O_chn)) {
    if (vi->rate >= 4000 && vi->rate <= 96000 && vi->channels >= 1 && vi->channels <= 8) {
      O_rate = (uint32_t)vi->rate;
      O_chn = (uint32_t)vi->channels;
      rs_init(&O_rs, O_rate);
    }
  }

  int frames = (int)got;
  const int32_t *src_l = (const int32_t *)pcm[0];
  const int32_t *src_r = (O_chn >= 2u) ? (const int32_t *)pcm[1] : NULL;
  O_played_frames += (uint64_t)frames;
  pcm32_emit_to_fifo(src_l, src_r, frames, O_rate, O_vol,
                     &O_rs, &O_last_l, &O_last_r, &O_peak_l, &O_peak_r);
  ov_read_pcm32_consume(&O_vf, got);
}

int ogg_fpga_active(void)   { return O_active; }
int ogg_fpga_finished(void) { return O_ended; }
const char *ogg_fpga_error(void) { return O_err; }
const char *ogg_fpga_title(void) { return O_title; }

int ogg_fpga_position(uint32_t *cur, uint32_t *total) {
  if (!O_active || !O_rate) return 0;
  if (cur) *cur = (uint32_t)(O_played_frames / O_rate);
  if (total) *total = (uint32_t)((uint64_t)O_total_frames / O_rate);
  return 2;
}

void ogg_fpga_info(fmt_info_t *o) {
  o->channels = (int)(O_chn <= 2 ? O_chn : 2);
  o->samples = (int)(O_bitrate > 999 ? 999 : O_bitrate);
  o->order = 0;
  o->pattern = 0;
  o->row = (int)((O_played_frames / (O_rate ? O_rate / 8u : 1u)) & 63u);
  o->song_len = 0;
  o->speed = (int)(O_rate / 1000u);
  o->bpm = 120;
  o->size = O_file_size;
  o->sample_rate = O_rate;
  o->bitrate = (uint16_t)(O_bitrate > 9999u ? 9999u : O_bitrate);
  o->bits = 0;
}

void ogg_fpga_audio(fmt_audio_t *o) {
  info_channel_reset();
  uint8_t vl = (uint8_t)(O_peak_l >> 7); if (O_peak_l > 32640) vl = 255;
  uint8_t vr = (uint8_t)(O_peak_r >> 7); if (O_peak_r > 32640) vr = 255;
  memset(O_vu, 0, sizeof(O_vu));
  O_vu[0] = vl; O_vu[1] = vr;
  info_channel(0, vl);
  info_channel(1, vr);
  o->level_l = O_last_l; o->level_r = O_last_r;
  o->peak_l = O_peak_l; o->peak_r = O_peak_r;
  O_peak_l = 0; O_peak_r = 0;
  memcpy(o->vu, O_vu, sizeof(O_vu));
  o->volume = O_vol;
  o->paused = O_paused;
}

int ogg_fpga_get_volume(void) { return O_vol; }
int ogg_fpga_set_volume(int v) {
  if (v < 0) v = 0; else if (v > 64) v = 64;
  O_vol = v;
  return O_vol;
}
int ogg_fpga_pause(int on) {
  O_paused = (on < 0) ? !O_paused : (on ? 1 : 0);
  return O_paused;
}

int ogg_fpga_chan_state(fmt_chan_state_t *out, int max_ch) {
  if (!O_active || max_ch < 2) return 0;
  memset(out, 0, 2 * sizeof(*out));
  out[0].active = 1; out[0].pan = 0;   out[0].vol = (uint8_t)O_vol; out[0].ins = 1;
  out[1].active = 1; out[1].pan = 255; out[1].vol = (uint8_t)O_vol; out[1].ins = 2;
  return 2;
}

int ogg_fpga_chan_scope(int ch, int16_t *dst, int n) {
  if (!O_active) return 0;
  return tap_chan_scope(ch, dst, n);
}
