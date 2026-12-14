// Multi-format tracker engine powered by libxmp (40+ classic DOS/Amiga tracker formats).
// Supports BOTH:
//   1. FPGA 32-voice hardware TDM mixer (48 kHz stereo, zero CPU mixing load, U=0!)
//   2. Automatic software fallback with FIFO prefill (when HW_MIXER=0 or synth instruments)
// Raw module file lives in lower 16 MB of SDRAM (0x10000000..0x10FFFFFF).
// Decoded + 16-bit HW sample PCM buffers live in upper 16 MB of SDRAM (0x11000000..0x11FFFFFF).
#include <string.h>
#include <stdlib.h>
#include <stdint.h>
#include "xmp_fpga.h"
#include "mmio.h"
#include "audio.h"
#include "mixer.h"
#include "player_info.h"
#include "analysis.h"
#include "resample.h"
#include "xmp.h"

#ifndef IT_HW_MIX
#define IT_HW_MIX 0
#endif

// Bare-metal stubs for omitted libxmp components (no OXM Vorbis, no POSIX filesystem stat)
int libxmp_vorbis_decode_memory(const unsigned char *mem, int len, int *channels, int *sample_rate, short **output) {
  (void)mem; (void)len; (void)channels; (void)sample_rate; (void)output;
  return -1;
}
int libxmp_get_filetype(const char *path) { (void)path; return 0; }

// ---- 16 MB SDRAM sample arena (upper half of 32 MB SDRAM) ----
#define XMP_FILE_MAX     (16u * 1024u * 1024u)
#define XMP_SMP_BASE     (SDRAM_BASE + XMP_FILE_MAX)
#define XMP_SMP_END      (SDRAM_BASE + SDRAM_FILE_MAX)

static uint32_t xmp_smp_ptr = XMP_SMP_BASE;

static void xmp_sdram_reset(void) {
  xmp_smp_ptr = XMP_SMP_BASE;
}

void *xmp_sdram_sample_alloc(size_t n) {
  if (n == 0) n = 4;
  uint32_t aligned = (xmp_smp_ptr + 7u) & ~7u;
  if (aligned + (uint32_t)n <= XMP_SMP_END) {
    xmp_smp_ptr = aligned + (uint32_t)n;
    return (void *)(uintptr_t)aligned;
  }
  return malloc(n);
}

void xmp_sdram_sample_free(void *p) {
  uintptr_t a = (uintptr_t)p;
  if (a >= XMP_SMP_BASE && a < XMP_SMP_END) return; // bulk-freed on xmp_sdram_reset()
  free(p);
}

// ---- Engine state ----
static xmp_context xmp_ctx = NULL;
static struct xmp_module_info xmp_mi;
static struct xmp_frame_info xmp_fi;
static int xmp_active = 0;
static int xmp_ended = 0;
static int xmp_paused = 0;
static int xmp_vol = 64;
static uint32_t xmp_file_size = 0;
static uint32_t xmp_mixrate = 24000;
static char xmp_err[48];
static char xmp_title[64];
static rs_t xmp_rs;

static const int16_t *xmp_pcm = NULL;
static int xmp_pcm_len = 0;
static int xmp_pcm_pos = 0;

static int32_t xmp_last_l = 0, xmp_last_r = 0;
static int32_t xmp_peak_l = 0, xmp_peak_r = 0;
static uint8_t xmp_vu[FMT_CHANNELS];
static int xmp_last_ord = -1, xmp_last_row = -1;

// ---- FPGA 32-voice Hardware Mixer bridge for libxmp ----
#define XMP_HW_VOICES 32
#define XMP_HW_RAMP   63
#define XMP_HW_POLL   1024
#define XMP_HW_MAXSMP 256

typedef struct {
  const int16_t *hw_data;   // 16-bit signed mono in SDRAM
  uint32_t hw_len;          // decimated frames (<= 65535)
  uint8_t  hw_shift;        // decimation factor: 1 << hw_shift
} xmp_hw_smp_t;

typedef struct {
  uint8_t  active;
  uint8_t  loop;
  uint8_t  bidir;
  uint8_t  rev;
  uint8_t  seek;
  int      smp;
  double   pos;
  double   step_dir;
  int      start;
  int      end;
  int      vol_l;
  int      vol_r;
} xmp_hw_voice_t;

int xmp_hw_bypass = 0;
unsigned char xmp_hw_seek_mark[XMP_HW_VOICES];

static int xmp_hw = 0;
static int xmp_hw_ready = 0;
static int xmp_hw_paused = 0;
static int xmp_hw_batch = 0;
static int xmp_hw_nsmp = 0;
static xmp_hw_smp_t xmp_hw_smp[XMP_HW_MAXSMP];
static xmp_hw_voice_t xmp_hw_v[XMP_HW_VOICES];
static int xmp_hw_last_ticksize = 960;

static uint32_t xmp_hw_shadow[XMP_HW_VOICES][8];
static uint8_t  xmp_hw_have[XMP_HW_VOICES];
static uint8_t  xmp_hw_act[XMP_HW_VOICES];
static uint16_t xmp_hw_gl[XMP_HW_VOICES], xmp_hw_gr[XMP_HW_VOICES];
static uint32_t xmp_hw_next_us = 0;
static uint64_t xmp_hw_frac_us = 0;
static uint32_t xmp_hw_frames_seen = 0;
static uint32_t xmp_hw_frames = 960;

void xmp_hw_capture_voice(int voc, int active, int smp, double pos, double step_dir,
                          int start, int end, int loop, int bidir, int rev,
                          int vol_l, int vol_r, int seek) {
  if (voc < 0 || voc >= XMP_HW_VOICES) return;
  xmp_hw_voice_t *v = &xmp_hw_v[voc];
  v->active = (uint8_t)(active ? 1 : 0);
  v->smp = smp;
  v->pos = pos;
  v->step_dir = step_dir;
  v->start = start;
  v->end = end;
  v->loop = (uint8_t)(loop ? 1 : 0);
  v->bidir = (uint8_t)(bidir ? 1 : 0);
  v->rev = (uint8_t)(rev ? 1 : 0);
  v->vol_l = vol_l;
  v->vol_r = vol_r;
  v->seek = (uint8_t)(seek ? 1 : 0);
}

void xmp_hw_capture_done(int ticksize) {
  xmp_hw_last_ticksize = ticksize > 0 ? ticksize : 960;
}

#if IT_HW_MIX
static void xmp_hw_wait_clear(void) {
  uint32_t t0 = R_US;
  while ((MIX_STATUS & 0x80u) && (uint32_t)(R_US - t0) < 5000u) { }
}

static int xmp_hw_wait_idle(void) {
  for (int i = 0; i < 2000000; i++)
    if (!(MIX_STATUS & 1u)) return 1;
  return 0;
}

static int xmp_hw_probe(void) {
  int ok;
  if (!audio_hw_mixer_enabled()) return 0;
  xmp_hw_wait_clear();
  MIX_CTRL = 1;
  ok = (MIX_CTRL & 1u) != 0;
  MIX_CTRL = 0;
  xmp_hw_wait_clear();
  return ok;
}

static void xmp_hw_commit_word(int voice, int word, uint32_t val) {
  int guard = XMP_HW_POLL;
  MIX_IDX = (uint32_t)(voice * 8 + word);
  MIX_DATA = val;
  MIX_COMMIT = 1;
  while ((MIX_COMMIT & 1u) && --guard) { }
  if (guard) {
    xmp_hw_shadow[voice][word] = val;
    xmp_hw_have[voice] |= (uint8_t)(1u << word);
  } else {
    xmp_hw_have[voice] = 0;
  }
}

static int xmp_hw_clamp13(int v) {
  if (v > 4095) return 4095;
  if (v < -4096) return -4096;
  return v;
}

static uint32_t xmp_hw_base(const int16_t *p) {
  uintptr_t a = (uintptr_t)p;
  if (!a || a < SDRAM_BASE || a >= SDRAM_BASE + SDRAM_FILE_MAX) return 0;
  return (uint32_t)((a - SDRAM_BASE) >> 1) & 0xFFFFFFu;
}

// Prepare 16-bit mono SDRAM copies (with decimation for len > 65535) for all libxmp samples.
// Returns 1 if HW-mixer compatible, 0 to fall back to software mixer.
static int xmp_hw_prepare_samples(const struct xmp_module *m) {
  if (!m || m->smp > XMP_HW_MAXSMP) return 0;
  memset(xmp_hw_smp, 0, sizeof(xmp_hw_smp));
  xmp_hw_nsmp = m->smp;

  for (int i = 0; i < m->smp; i++) {
    const struct xmp_sample *s = &m->xxs[i];
    if (s->flg & XMP_SAMPLE_SYNTH) return 0; // synth patches need software mixer
    if (!s->data || s->len <= 0) continue;

    uint32_t len = (uint32_t)s->len;
    int is16 = (s->flg & XMP_SAMPLE_16BIT) != 0;
    int stereo = (s->flg & XMP_SAMPLE_STEREO) != 0;

    uint8_t k = 0;
    while (((len + ((1u << k) - 1u)) >> k) > 0xFFFFu && k < 8) k++;
    uint32_t hw_len = (len + ((1u << k) - 1u)) >> k;
    if (hw_len == 0 || hw_len > 0xFFFFu) return 0;

    uintptr_t src_addr = (uintptr_t)s->data;
    // Zero-copy fast path: already 16-bit mono in SDRAM, even address, no decimation
    if (is16 && !stereo && k == 0 && src_addr >= SDRAM_BASE && src_addr < SDRAM_BASE + SDRAM_FILE_MAX && ((src_addr & 1u) == 0)) {
      xmp_hw_smp[i].hw_data = (const int16_t *)s->data;
      xmp_hw_smp[i].hw_len = hw_len;
      xmp_hw_smp[i].hw_shift = 0;
      continue;
    }

    // Allocate 16-bit mono HW copy inside upper 16 MB SDRAM arena
    uint32_t need = (hw_len + 2u) * 2u;
    uint32_t aligned = (xmp_smp_ptr + 7u) & ~7u;
    if (aligned + need > XMP_SMP_END) return 0; // SDRAM arena full -> fallback
    int16_t *dst = (int16_t *)(uintptr_t)aligned;
    xmp_smp_ptr = aligned + need;

    uint32_t stride = 1u << k;
    if (is16) {
      const int16_t *src16 = (const int16_t *)s->data;
      if (stereo) {
        for (uint32_t j = 0; j < hw_len; j++) {
          uint32_t idx = j * stride;
          if (idx >= len) idx = len - 1;
          dst[j] = (int16_t)(((int32_t)src16[idx * 2] + (int32_t)src16[idx * 2 + 1]) >> 1);
        }
      } else {
        for (uint32_t j = 0; j < hw_len; j++) {
          uint32_t idx = j * stride;
          if (idx >= len) idx = len - 1;
          dst[j] = src16[idx];
        }
      }
    } else {
      const int8_t *src8 = (const int8_t *)s->data;
      if (stereo) {
        for (uint32_t j = 0; j < hw_len; j++) {
          uint32_t idx = j * stride;
          if (idx >= len) idx = len - 1;
          dst[j] = (int16_t)((((int32_t)src8[idx * 2] + (int32_t)src8[idx * 2 + 1]) >> 1) << 8);
        }
      } else {
        for (uint32_t j = 0; j < hw_len; j++) {
          uint32_t idx = j * stride;
          if (idx >= len) idx = len - 1;
          dst[j] = (int16_t)((int32_t)src8[idx] << 8);
        }
      }
    }
    dst[hw_len] = hw_len > 0 ? dst[hw_len - 1] : 0;
    dst[hw_len + 1] = dst[hw_len];

    xmp_hw_smp[i].hw_data = dst;
    xmp_hw_smp[i].hw_len = hw_len;
    xmp_hw_smp[i].hw_shift = k;
  }
  return 1;
}

static void xmp_hw_build(int i, uint32_t *w) {
  const xmp_hw_voice_t *v = &xmp_hw_v[i];
  const xmp_hw_smp_t *hs = (v->smp >= 0 && v->smp < xmp_hw_nsmp) ? &xmp_hw_smp[v->smp] : NULL;
  int active = v->active && hs && hs->hw_data && hs->hw_len > 0;

  if (!active) {
    w[0] = xmp_hw_shadow[i][0];
    w[1] = 0;
    w[2] = 0;
    w[3] = 0;
    w[4] = 0;
    w[5] = 0;
    w[6] = 0;
    w[7] = 0;
    xmp_hw_gl[i] = 0;
    xmp_hw_gr[i] = 0;
    return;
  }

  uint8_t k = hs->hw_shift;
  uint32_t len = hs->hw_len;
  uint32_t ls = (v->start > 0 ? (uint32_t)v->start : 0u) >> k;
  uint32_t le = (v->end > 0 ? ((uint32_t)v->end + (k ? ((1u << k) - 1u) : 0u)) : 0u) >> k;
  if (len > 0xFFFFu) len = 0xFFFFu;
  if (le > len) le = len;
  if (ls > le) ls = le;
  int loop = v->loop && (le > ls);
  int pp = loop && v->bidir;

  // Match libxmp downmix_int_16bit (amp=1, shift=11 -> Q15 gain = vol_l >> 4) scaled by xmp_vol/64
  int32_t tl = v->vol_l > 0 ? (int32_t)(((int64_t)(v->vol_l >> 4) * xmp_vol) >> 6) : 0;
  int32_t tr = v->vol_r > 0 ? (int32_t)(((int64_t)(v->vol_r >> 4) * xmp_vol) >> 6) : 0;
  if (tl > 0x7FFF) tl = 0x7FFF;
  if (tr > 0x7FFF) tr = 0x7FFF;

  int need_seek = v->seek || !xmp_hw_act[i];
  int32_t cur_l = (xmp_hw_act[i] && !need_seek) ? (int32_t)xmp_hw_gl[i] : 0;
  int32_t cur_r = (xmp_hw_act[i] && !need_seek) ? (int32_t)xmp_hw_gr[i] : 0;

  int ramp = XMP_HW_RAMP;
  if (xmp_hw_frames && ramp > (int)xmp_hw_frames) ramp = (int)xmp_hw_frames;
  if (ramp < 1) ramp = 1;
  int32_t dl = 0, dr = 0;
  int rl = 0;
  if (tl != cur_l || tr != cur_r) {
    dl = xmp_hw_clamp13((tl - cur_l) / ramp);
    dr = xmp_hw_clamp13((tr - cur_r) / ramp);
    rl = ramp;
  }
  xmp_hw_gl[i] = (uint16_t)tl;
  xmp_hw_gr[i] = (uint16_t)tr;

  double scale = 65536.0 / (double)(1u << k);
  if (need_seek) {
    double p = v->pos;
    if (p < 0.0) p = 0.0;
    uint32_t p16 = (uint32_t)(p * scale);
    if ((p16 >> 16) >= len) p16 = (len - 1u) << 16;
    w[0] = p16;
  } else {
    w[0] = xmp_hw_shadow[i][0];
  }

  int32_t st = (int32_t)(v->step_dir * scale);
  w[1] = (uint32_t)st;
  w[2] = ((uint32_t)(cur_r & 0xFFFF) << 16) | (uint32_t)(cur_l & 0xFFFF);
  w[3] = (le << 16) | ls;
  w[4] = (len << 16) | 1u | (loop ? 4u : 0u) | (pp ? 16u : 0u);
  w[5] = ((uint32_t)(rl & 0x3F) << 26) | ((uint32_t)(dr & 0x1FFF) << 13) | (uint32_t)(dl & 0x1FFF);
  w[6] = ((uint32_t)(tl & 0xFFFF) << 16) | (uint32_t)(tr & 0xFFFF);
  w[7] = xmp_hw_base(hs->hw_data);
}

static void xmp_hw_commit_voice(int i, const uint32_t *w, int force_all) {
  int now = (w[4] & 1u) != 0;
  int have4 = (xmp_hw_have[i] >> 4) & 1;
  int need4 = force_all || !have4 || xmp_hw_shadow[i][4] != w[4];
  if (!now) {
    if (need4) xmp_hw_commit_word(i, 4, w[4]);
    return;
  }
  if (force_all && xmp_hw_act[i]) {
    xmp_hw_commit_word(i, 4, 0);
    need4 = 1;
  }
  for (int k = 0; k < 8; k++) {
    if (k == 4) continue;
    if (force_all || !(xmp_hw_have[i] & (1u << k)) || xmp_hw_shadow[i][k] != w[k])
      xmp_hw_commit_word(i, k, w[k]);
  }
  if (need4) xmp_hw_commit_word(i, 4, w[4]);
}

static void xmp_hw_commit(int force_all) {
  uint32_t w[8];
  if (!xmp_hw_batch) {
    MIX_CTRL = 5;
    xmp_hw_wait_idle();
  }
  for (int i = 0; i < XMP_HW_VOICES; i++) {
    int f = force_all || xmp_hw_v[i].seek || (xmp_hw_v[i].active && !xmp_hw_act[i]);
    if (f) xmp_hw_have[i] = 0;
    xmp_hw_build(i, w);
    xmp_hw_commit_voice(i, w, f);
    xmp_hw_act[i] = (uint8_t)(w[4] & 1u);
  }
  if (!xmp_hw_batch) MIX_CTRL = 1;
}

static void xmp_hw_setup(void) {
  MIX_CTRL = 2;
  {
    uint32_t t0 = R_US;
    while ((uint32_t)(R_US - t0) < 1000u) { }
  }
  MIX_CTRL = 0;
  xmp_hw_wait_clear();
  int cleared = !(MIX_STATUS & 0x80u);
  MIX_ENGINE = 1;
  {
    uint32_t t0 = R_CYCLES;
    while ((uint32_t)(R_CYCLES - t0) < 8u) { }
  }
  xmp_hw_frames_seen = MIX_FRAMES;
  xmp_hw_paused = 0;
  for (int v = 0; v < XMP_HW_VOICES; v++) {
    xmp_hw_have[v] = (uint8_t)(cleared ? (1u << 4) : 0u);
    xmp_hw_act[v] = 0;
    xmp_hw_gl[v] = xmp_hw_gr[v] = 0;
    xmp_hw_seek_mark[v] = 0;
    for (int k = 0; k < 8; k++) xmp_hw_shadow[v][k] = 0;
  }
  memset(xmp_hw_v, 0, sizeof(xmp_hw_v));
  xmp_hw_ready = 1;
  xmp_hw_batch = (MIX_BATCH & 0x80000000u) != 0;
  MIX_CTRL = 1;
  if (xmp_hw_batch) MIX_BATCH = 0;
}

static void xmp_hw_stop(void) {
  if (!xmp_hw_ready) return;
  xmp_hw_ready = 0;
  xmp_hw_paused = 0;
  xmp_hw_frames_seen = 0;
  if (xmp_hw_batch) {
    MIX_BATCH = 0;
    xmp_hw_wait_idle();
  }
  MIX_CTRL = 0;
}

static void xmp_hw_pause(int on) {
  if (!xmp_hw || !xmp_hw_ready) return;
  if (on) {
    if (xmp_hw_paused) return;
    xmp_hw_paused = 1;
    if (xmp_hw_batch) MIX_BATCH = 0;
    MIX_CTRL = 1;
    xmp_hw_wait_idle();
    MIX_CTRL = 0;
    xmp_hw_frames_seen = MIX_FRAMES;
  } else {
    if (!xmp_hw_paused) return;
    xmp_hw_paused = 0;
    for (int i = 0; i < XMP_HW_VOICES; i++) xmp_hw_have[i] = 0;
    MIX_CTRL = 1;
    if (xmp_hw_batch) MIX_BATCH = 0;
    xmp_hw_commit(1);
    xmp_hw_frames_seen = MIX_FRAMES;
    xmp_hw_next_us = R_US;
    xmp_hw_frac_us = 0;
  }
}
#endif

static void xmp_set_err(const char *s) {
  int i = 0;
  for (; s && s[i] && i < (int)sizeof(xmp_err) - 1; i++) xmp_err[i] = s[i];
  xmp_err[i] = 0;
}

static int xmp_copy_str(const char *src, int max_src, char *dst, int cap) {
  if (!src || cap <= 0) { if (dst && cap > 0) dst[0] = 0; return 0; }
  int n = max_src < cap - 1 ? max_src : cap - 1;
  int len = 0;
  for (int i = 0; i < n; i++) {
    uint8_t c = (uint8_t)src[i];
    if (c == 0) break;
    dst[len++] = (c >= 0x20 && c < 0x7F) ? (char)c : ' ';
  }
  while (len > 0 && dst[len - 1] == ' ') len--;
  dst[len] = 0;
  return len;
}

static void xmp_publish_frame(void) {
  int chn = xmp_mi.mod ? xmp_mi.mod->chn : 0;
  if (chn > FMT_CHANNELS) chn = FMT_CHANNELS;
  int vb = xmp_mi.vol_base > 0 ? xmp_mi.vol_base : 64;
  int row_changed = (xmp_fi.pos != xmp_last_ord || xmp_fi.row != xmp_last_row);
  xmp_last_ord = xmp_fi.pos;
  xmp_last_row = xmp_fi.row;

  for (int c = 0; c < chn; c++) {
    const struct xmp_channel_info *ci = &xmp_fi.channel_info[c];
    int v64 = (int)ci->volume * 64 / vb;
    if (v64 > 64) v64 = 64;
    uint8_t vu = (uint8_t)(v64 >= 64 ? 255 : v64 * 4);
    if (vu > xmp_vu[c]) xmp_vu[c] = vu;

    if (row_changed && ci->event.note > 0 && ci->event.note < 121) {
      int n = (int)ci->event.note - 1;
      int ins = ci->event.ins ? ci->event.ins : (ci->instrument < 255 ? ci->instrument + 1 : 0);
      info_note(c, n, ins, v64 > 0 ? v64 : 64);
    }
  }
}

#if IT_HW_MIX
static void xmp_hw_tick(void) {
  if (!xmp_ctx || !xmp_active) return;
  if (xmp_play_frame(xmp_ctx) != 0) {
    xmp_ended = 1;
    xmp_active = 0;
    xmp_hw_stop();
    return;
  }
  xmp_get_frame_info(xmp_ctx, &xmp_fi);
  if (xmp_fi.loop_count > 0) {
    xmp_ended = 1;
    xmp_active = 0;
    xmp_hw_stop();
    return;
  }
  xmp_publish_frame();
  xmp_hw_frames = (uint32_t)(xmp_hw_last_ticksize > 0 ? xmp_hw_last_ticksize : 960);
  xmp_hw_commit(0);
  if (xmp_hw_batch && xmp_active) {
    MIX_BATCH = (uint32_t)(xmp_hw_frames & 0xFFFFu);
  }

  xmp_hw_frac_us += (uint64_t)xmp_hw_frames * 1000000u;
  xmp_hw_next_us += (uint32_t)(xmp_hw_frac_us / 48000u);
  xmp_hw_frac_us %= 48000u;
}
#endif

void xmp_fpga_stop(void) {
#if IT_HW_MIX
  xmp_hw_stop();
  xmp_hw = 0;
#endif
  xmp_hw_bypass = 0;
  if (xmp_ctx) {
    if (xmp_active) xmp_end_player(xmp_ctx);
    xmp_release_module(xmp_ctx);
    xmp_free_context(xmp_ctx);
    xmp_ctx = NULL;
  }
  xmp_sdram_reset();
  xmp_active = 0;
  xmp_ended = 0;
  xmp_paused = 0;
  xmp_pcm = NULL;
  xmp_pcm_len = xmp_pcm_pos = 0;
  xmp_last_ord = xmp_last_row = -1;
  xmp_peak_l = xmp_peak_r = xmp_last_l = xmp_last_r = 0;
  memset(xmp_vu, 0, sizeof(xmp_vu));
  memset(&xmp_rs, 0, sizeof(xmp_rs));
}

int xmp_fpga_start(const play_src_t *src, uint32_t size, play_progress_t progress) {
  xmp_fpga_stop();
  if (!src || !size) { xmp_set_err("XMP: empty file"); return -1; }
  if (size > XMP_FILE_MAX) { xmp_set_err("XMP: over 16 MB"); return -1; }

  const uint8_t *mod_mem = NULL;
  if (src->f) {
    uint32_t t0 = R_US;
    while (!(R_SDRAM & 1)) {
      if ((uint32_t)(R_US - t0) > 200000u) { xmp_set_err("XMP: SDRAM not ready"); return -1; }
    }
    uint8_t *dst = (uint8_t *)SDRAM_BASE;
    uint32_t off = 0;
    while (off < size) {
      uint32_t n = size - off;
      if (n > 4096) n = 4096;
      UINT got = 0;
      if (src_read((play_src_t *)src, off, dst + off, n, &got) != 0 || got == 0) {
        xmp_set_err("XMP: SD read error");
        return -1;
      }
      off += got;
      if (progress && ((off >> 15) != ((off - got) >> 15) || off == size)) progress(off, size);
    }
    mod_mem = dst;
  } else {
    mod_mem = src->mem;
  }

  xmp_sdram_reset();
  xmp_ctx = xmp_create_context();
  if (!xmp_ctx) { xmp_set_err("XMP: out of RAM"); return -1; }

  int rc = xmp_load_module_from_memory(xmp_ctx, mod_mem, (long)size);
  if (rc != 0) {
    if (rc == -XMP_ERROR_FORMAT) xmp_set_err("XMP: unsupported format");
    else if (rc == -XMP_ERROR_SYSTEM) xmp_set_err("XMP: out of memory");
    else xmp_set_err("XMP: load failed");
    xmp_free_context(xmp_ctx);
    xmp_ctx = NULL;
    xmp_sdram_reset();
    return -1;
  }

  xmp_get_module_info(xmp_ctx, &xmp_mi);
  int chn = xmp_mi.mod ? xmp_mi.mod->chn : 4;

#if IT_HW_MIX
  xmp_hw = 0;
  if (xmp_hw_probe() && xmp_hw_prepare_samples(xmp_mi.mod)) {
    xmp_hw = 1;
    xmp_hw_bypass = 1;
    xmp_mixrate = 48000u;
    xmp_set_player(xmp_ctx, XMP_PLAYER_VOICES, XMP_HW_VOICES);
  } else {
    xmp_hw_bypass = 0;
    xmp_mixrate = (chn <= 8) ? 48000u : (chn <= 16) ? 32000u : 24000u;
  }
#else
  xmp_hw = 0;
  xmp_hw_bypass = 0;
  xmp_mixrate = (chn <= 12) ? 32000u : 24000u;
#endif

  if (xmp_start_player(xmp_ctx, (int)xmp_mixrate, 0) != 0) {
    xmp_set_err("XMP: start failed");
    xmp_hw = 0;
    xmp_hw_bypass = 0;
    xmp_release_module(xmp_ctx);
    xmp_free_context(xmp_ctx);
    xmp_ctx = NULL;
    xmp_sdram_reset();
    return -1;
  }

  if (xmp_hw) {
    xmp_set_player(xmp_ctx, XMP_PLAYER_VOICES, XMP_HW_VOICES);
    xmp_set_player(xmp_ctx, XMP_PLAYER_INTERP, XMP_INTERP_NEAREST);
    xmp_set_player(xmp_ctx, XMP_PLAYER_DSP, 0);
    xmp_set_player(xmp_ctx, XMP_PLAYER_MIX, 70);
    xmp_set_player(xmp_ctx, XMP_PLAYER_VOLUME, 100);
  } else {
    int interp = (chn <= 20) ? XMP_INTERP_LINEAR : XMP_INTERP_NEAREST;
    xmp_set_player(xmp_ctx, XMP_PLAYER_INTERP, interp);
    xmp_set_player(xmp_ctx, XMP_PLAYER_DSP, 0);
    xmp_set_player(xmp_ctx, XMP_PLAYER_MIX, 70);
    xmp_set_player(xmp_ctx, XMP_PLAYER_VOLUME, (xmp_vol * 100) / 64);
    rs_init(&xmp_rs, xmp_mixrate);
  }

  xmp_file_size = size;
  xmp_copy_str(xmp_mi.mod ? xmp_mi.mod->name : "", XMP_NAME_SIZE, xmp_title, (int)sizeof(xmp_title));
  xmp_get_frame_info(xmp_ctx, &xmp_fi);

  xmp_active = 1;
  xmp_ended = 0;
  xmp_paused = 0;
  xmp_pcm = NULL;
  xmp_pcm_len = xmp_pcm_pos = 0;
  xmp_last_ord = xmp_last_row = -1;
  xmp_err[0] = 0;

#if IT_HW_MIX
  if (xmp_hw) {
    xmp_hw_setup();
    xmp_hw_next_us = R_US;
    xmp_hw_frac_us = 0;
    xmp_hw_tick(); // play tick 0 and commit initial voices immediately!
    xmp_hw_frames_seen = MIX_FRAMES;
  } else
#endif
  {
    // Prefill audio FIFO on software path so startup screen draw does not cause initial underruns
    xmp_fpga_service();
  }
  return 0;
}

void xmp_fpga_service(void) {
  if (!xmp_active || xmp_paused || xmp_ended || !xmp_ctx) return;

#if IT_HW_MIX
  if (xmp_hw) {
    if (xmp_hw_batch) {
      int guard = 0;
      while (!(MIX_BATCH & 0x1FFFFu) && audio_free() >= 4096 && guard++ < 4) {
        xmp_hw_tick();
        if (!xmp_active) break;
      }
    } else {
      uint32_t now = R_US;
      int guard = 0;
      while ((int32_t)(now - xmp_hw_next_us) >= 0 && guard++ < 2) {
        xmp_hw_tick();
        if (!xmp_active) break;
      }
    }
    if (xmp_active) {
      uint32_t fnow = MIX_FRAMES;
      uint32_t delta = fnow - xmp_hw_frames_seen;
      xmp_hw_frames_seen = fnow;
      if (delta > 0 && delta < 65536u) audio_note_written((int)delta);
      uint32_t lv = MIX_LEVEL;
      int32_t pl = (int32_t)(lv & 0xFFFFu);
      int32_t pr = (int32_t)((lv >> 16) & 0xFFFFu);
      xmp_last_l = pl;
      xmp_last_r = pr;
      if (pl > xmp_peak_l) xmp_peak_l = pl;
      if (pr > xmp_peak_r) xmp_peak_r = pr;
    }
    return;
  }
#endif

  // Software fallback path: pump up to ~2048 output frames per service call
  int budget = 2048;
  while (budget > 0 && audio_free() > 512) {
    if (xmp_pcm_pos >= xmp_pcm_len) {
      if (xmp_play_frame(xmp_ctx) != 0) {
        xmp_ended = 1;
        break;
      }
      xmp_get_frame_info(xmp_ctx, &xmp_fi);
      if (xmp_fi.loop_count > 0) {
        xmp_ended = 1;
        break;
      }
      xmp_publish_frame();
      xmp_pcm = (const int16_t *)xmp_fi.buffer;
      xmp_pcm_len = xmp_fi.buffer_size / 4; // stereo 16-bit frames
      xmp_pcm_pos = 0;
      if (!xmp_pcm || xmp_pcm_len <= 0) break;
    }

    int avail = xmp_pcm_len - xmp_pcm_pos;
    int chunk = avail < 128 ? avail : 128;
    for (int i = 0; i < chunk; i++) {
      int16_t l = xmp_pcm[(xmp_pcm_pos + i) * 2];
      int16_t r = xmp_pcm[(xmp_pcm_pos + i) * 2 + 1];
      int16_t out[2][2];
      int n = rs_frame(&xmp_rs, l, r, out);
      for (int k = 0; k < n; k++) {
        int16_t ol = out[k][0], or_ = out[k][1];
        audio_write(ol, or_);
        int32_t al = ol < 0 ? -ol : ol;
        int32_t ar = or_ < 0 ? -or_ : or_;
        xmp_last_l = ol;
        xmp_last_r = or_;
        if (al > xmp_peak_l) xmp_peak_l = al;
        if (ar > xmp_peak_r) xmp_peak_r = ar;
        budget--;
      }
    }
    xmp_pcm_pos += chunk;
  }
}

int xmp_fpga_active(void) { return xmp_active; }
int xmp_fpga_hw_active(void) {
#if IT_HW_MIX
  return xmp_active && xmp_hw;
#else
  return 0;
#endif
}
int xmp_fpga_finished(void) { return xmp_ended; }
const char *xmp_fpga_error(void) { return xmp_err; }
const char *xmp_fpga_title(void) { return xmp_title; }

int xmp_fpga_position(uint32_t *cur, uint32_t *total) {
  if (!xmp_active) return 0;
  if (cur) *cur = (uint32_t)(xmp_fi.time / 1000);
  if (total) *total = (uint32_t)(xmp_fi.total_time > 0 ? xmp_fi.total_time / 1000 : 1);
  return 2; // total is in seconds
}

void xmp_fpga_info(fmt_info_t *o) {
  const struct xmp_module *m = xmp_mi.mod;
  o->channels = m ? m->chn : 0;
  o->samples  = m ? (m->ins > 0 ? m->ins : m->smp) : 0;
  o->order    = xmp_fi.pos;
  o->pattern  = xmp_fi.pattern;
  o->row      = xmp_fi.row;
  o->song_len = m ? m->len : 0;
  o->speed    = xmp_fi.speed;
  o->bpm      = xmp_fi.bpm;
  o->size     = xmp_file_size;
}

void xmp_fpga_audio(fmt_audio_t *o) {
  info_channel_reset();
  for (int i = 0; i < FMT_CHANNELS; i++) info_channel(i, xmp_vu[i]);
  o->level_l = xmp_last_l;
  o->level_r = xmp_last_r;
  o->peak_l  = xmp_peak_l;
  o->peak_r  = xmp_peak_r;
  analysis_bands(o->bands, FMT_BANDS);
  memcpy(o->vu, xmp_vu, sizeof(o->vu));
  o->volume = xmp_vol;
  o->paused = xmp_paused;
  xmp_peak_l = xmp_peak_r = 0;
  memset(xmp_vu, 0, sizeof(xmp_vu));
}

int xmp_fpga_get_volume(void) { return xmp_vol; }
int xmp_fpga_set_volume(int v) {
  if (v < 0) v = 0;
  if (v > 64) v = 64;
  xmp_vol = v;
  if (xmp_ctx && xmp_active && !xmp_hw)
    xmp_set_player(xmp_ctx, XMP_PLAYER_VOLUME, (xmp_vol * 100) / 64);
  return xmp_vol;
}

int xmp_fpga_pause(int on) {
  if (on < 0) xmp_paused = !xmp_paused;
  else xmp_paused = on ? 1 : 0;
#if IT_HW_MIX
  if (xmp_hw) xmp_hw_pause(xmp_paused);
#endif
  return xmp_paused;
}

int xmp_fpga_seek(int32_t delta_s) {
  if (!xmp_active || !xmp_ctx) return -1;
  int target = xmp_fi.time + (int)delta_s * 1000;
  if (target < 0) target = 0;
  xmp_seek_time(xmp_ctx, target);
  xmp_pcm_pos = xmp_pcm_len = 0;
#if IT_HW_MIX
  if (xmp_hw) {
    for (int i = 0; i < XMP_HW_VOICES; i++) xmp_hw_seek_mark[i] = 1;
    xmp_hw_next_us = R_US;
    xmp_hw_frac_us = 0;
  }
#endif
  return 0;
}

// ---- Full Open Cubic Player telemetry integration (Names, Live Chan, Pattern Dump, Per-Ch Scope!) ----

int xmp_fpga_inst_name(int idx1, char *dst, int cap) {
  if (!xmp_active || !xmp_mi.mod || idx1 < 1 || cap <= 0) {
    if (dst && cap > 0) dst[0] = 0;
    return 0;
  }
  const struct xmp_module *m = xmp_mi.mod;
  int len = 0;
  if (idx1 <= m->ins && m->xxi) {
    len = xmp_copy_str(m->xxi[idx1 - 1].name, 32, dst, cap);
    if (len == 0 && m->xxi[idx1 - 1].nsm > 0 && m->xxi[idx1 - 1].sub && m->xxs) {
      int sid = m->xxi[idx1 - 1].sub[0].sid;
      if (sid >= 0 && sid < m->smp) len = xmp_copy_str(m->xxs[sid].name, 32, dst, cap);
    }
  } else if (idx1 <= m->smp && m->xxs) {
    len = xmp_copy_str(m->xxs[idx1 - 1].name, 32, dst, cap);
  } else {
    dst[0] = 0;
  }
  return len;
}

static uint8_t xmp_fx_kind(uint8_t fxt, uint8_t fxp) {
  switch (fxt) {
    case 0x00: return fxp ? FMT_FX_ARPEGGIO : FMT_FX_NONE;
    case 0x01: case 0x60: case 0x65: case 0x79: return FMT_FX_PORTA_UP;
    case 0x02: case 0x61: case 0x66: case 0x78: return FMT_FX_PORTA_DN;
    case 0x03: case 0x62: case 0x67: case 0x6F: case 0x7A: return FMT_FX_PORTA_NOTE;
    case 0x04: case 0x64: case 0x6B: case 0x7B: return FMT_FX_VIBRATO;
    case 0x05: return FMT_FX_PORTA_VOL;
    case 0x06: return FMT_FX_VIB_VOL;
    case 0x07: return FMT_FX_TREMOLO;
    case 0x08: return FMT_FX_PAN;
    case 0x09: case 0x8C: return FMT_FX_OFFSET;
    case 0x0A: return (fxp & 0xF0) ? FMT_FX_VOLSL_UP : (fxp ? FMT_FX_VOLSL_DN : FMT_FX_NONE);
    case 0x0B: case 0x0D: case 0x8E: return FMT_FX_JUMP;
    case 0x0F: case 0x68: case 0x5F: case 0x87: return FMT_FX_SPEED;
    case 0x15: return FMT_FX_ENVPOS;
    case 0x19: case 0x89: return FMT_FX_PANSLIDE;
    case 0x1B: case 0x6D: return FMT_FX_RETRIG;
    case 0x1D: return FMT_FX_TREMOR;
    case 0x21: return (fxp >> 4) == 1 ? FMT_FX_FPORTA_UP : (fxp >> 4) == 2 ? FMT_FX_FPORTA_DN : FMT_FX_NONE;
    case 0x6E: return FMT_FX_DELAY;
    case 0x70: case 0x71: case 0x72: return FMT_FX_ARPEGGIO;
    case 0x7C: return FMT_FX_VOLSL_UP;
    case 0x7D: return FMT_FX_VOLSL_DN;
    case 0x8A: return FMT_FX_PANBRELLO;
    case 0x0E:
      switch (fxp >> 4) {
        case 0x1: return FMT_FX_FPORTA_UP;
        case 0x2: return FMT_FX_FPORTA_DN;
        case 0x8: return FMT_FX_PAN;
        case 0x9: return FMT_FX_RETRIG;
        case 0xA: return FMT_FX_FVOLSL_UP;
        case 0xB: return FMT_FX_FVOLSL_DN;
        case 0xC: return FMT_FX_CUT;
        case 0xD: return FMT_FX_DELAY;
        default:  return FMT_FX_NONE;
      }
    default: return FMT_FX_NONE;
  }
}

int xmp_fpga_chan_state(fmt_chan_state_t *out, int max_ch) {
  if (!xmp_active || !xmp_mi.mod) return 0;
  int n = xmp_mi.mod->chn;
  if (n > max_ch) n = max_ch;
  if (n > XMP_MAX_CHANNELS) n = XMP_MAX_CHANNELS;
  int vb = xmp_mi.vol_base > 0 ? xmp_mi.vol_base : 64;
  for (int i = 0; i < n; i++) {
    const struct xmp_channel_info *ci = &xmp_fi.channel_info[i];
    int v64 = (int)ci->volume * 64 / vb;
    if (v64 > 64) v64 = 64;
    out[i].active = (uint8_t)(v64 > 0 ? 1 : 0);
    out[i].pan = ci->pan;
    out[i].vol = (uint8_t)v64;
    out[i].ins = (uint8_t)(ci->instrument < 255 ? ci->instrument + 1 : 0);
    uint8_t fk = xmp_fx_kind(ci->event.fxt, ci->event.fxp);
    if (fk == FMT_FX_NONE && ci->event.f2t) fk = xmp_fx_kind(ci->event.f2t, ci->event.f2p);
    out[i].fx_kind = fk;
    out[i].eff = ci->event.fxt;
    out[i].par = ci->event.fxp;
    out[i].pad = 0;
  }
  return n;
}

int xmp_fpga_pattern_dump(fmt_pat_cell_t *dst, int max_rows, int ch_off, int max_ch) {
  if (!xmp_active || !xmp_mi.mod) return 0;
  const struct xmp_module *m = xmp_mi.mod;
  int pat = xmp_fi.pattern;
  if (pat < 0 || pat >= m->pat || !m->xxp || !m->xxp[pat] || !m->xxt) return 0;
  const struct xmp_pattern *p = m->xxp[pat];
  int rows = p->rows < max_rows ? p->rows : max_rows;
  memset(dst, 0, (size_t)rows * (size_t)max_ch * sizeof(fmt_pat_cell_t));
  for (int i = 0; i < max_ch; i++) {
    int ch = ch_off + i;
    if (ch >= m->chn) break;
    int trk = p->index[ch];
    if (trk < 0 || trk >= m->trk || !m->xxt[trk]) continue;
    const struct xmp_track *t = m->xxt[trk];
    int tr_rows = t->rows < rows ? t->rows : rows;
    for (int r = 0; r < tr_rows; r++) {
      const struct xmp_event *ev = &t->event[r];
      fmt_pat_cell_t *o = &dst[r * max_ch + i];
      if (ev->note == XMP_KEY_CUT) o->note = 254;
      else if (ev->note == XMP_KEY_OFF || ev->note == XMP_KEY_FADE) o->note = 255;
      else if (ev->note >= 1 && ev->note <= 120) o->note = ev->note;
      o->ins = ev->ins;
      if (ev->vol > 0) {
        int v = (int)(ev->vol - 1);
        if (v > 64) v = 64;
        o->vol = (uint8_t)(v + 1);
      }
      if (ev->fxt || ev->fxp) {
        uint8_t f = ev->fxt;
        o->eff = (uint8_t)(f < 10 ? ('0' + f) : f < 36 ? ('A' + f - 10) : 'X');
        o->par = ev->fxp;
      }
    }
  }
  return rows;
}

int xmp_fpga_chan_scope(int ch, int16_t *dst, int n) {
  if (!xmp_active || !xmp_mi.mod || ch < 0 || ch >= xmp_mi.mod->chn || ch >= XMP_MAX_CHANNELS) return 0;
  const struct xmp_channel_info *ci = &xmp_fi.channel_info[ch];
  if (ci->volume == 0 || ci->sample >= xmp_mi.mod->smp) return 0;
  const struct xmp_sample *s = &xmp_mi.mod->xxs[ci->sample];
  if (!s->data || s->len <= 0) return 0;

  int vb = xmp_mi.vol_base > 0 ? xmp_mi.vol_base : 64;
  int vol = (int)ci->volume * 64 / vb;
  if (vol <= 0) return 0;
  if (vol > 64) vol = 64;

  uint32_t step = 32768u;
  if (ci->period > 256u) {
    uint64_t st = 20016601600ULL / (uint64_t)ci->period;
    if (st < 0x1000u) st = 0x1000u;
    if (st > 0x80000u) st = 0x80000u;
    step = (uint32_t)st;
  }

  uint64_t pos = (uint64_t)ci->position << 16;
  uint32_t len = (uint32_t)s->len;
  uint32_t ls = (uint32_t)(s->lps >= 0 ? s->lps : 0);
  uint32_t le = (uint32_t)(s->lpe > s->lps && s->lpe <= s->len ? s->lpe : s->len);
  int loop = (s->flg & XMP_SAMPLE_LOOP) && (le > ls);
  int bidir = loop && (s->flg & XMP_SAMPLE_LOOP_BIDIR);
  int is16 = (s->flg & XMP_SAMPLE_16BIT) != 0;
  int stereo = (s->flg & XMP_SAMPLE_STEREO) != 0;
  int dir = 0;

  for (int i = 0; i < n; i++) {
    uint32_t ip = (uint32_t)(pos >> 16);
    if (loop && ip >= le) {
      if (bidir) { ip = le - 1; dir = 1; pos = (uint64_t)ip << 16; }
      else { ip = ls + ((ip - ls) % (le - ls)); pos = ((uint64_t)ip << 16) | (pos & 0xFFFFu); }
    } else if (ip >= len) {
      for (; i < n; i++) dst[i] = 0;
      break;
    }
    uint32_t idx = stereo ? (ip << 1) : ip;
    int32_t v = is16 ? (int32_t)((const int16_t *)s->data)[idx]
                     : (int32_t)((const int8_t *)s->data)[idx] * 256;
    dst[i] = (int16_t)((v * vol) >> 6);
    if (dir) {
      if (pos >= step) pos -= step;
      else { pos = (uint64_t)ls << 16; dir = 0; }
      if ((uint32_t)(pos >> 16) < ls) { pos = (uint64_t)ls << 16; dir = 0; }
    } else {
      pos += step;
    }
  }
  return n;
}
