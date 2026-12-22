// Atari ST / Amstrad CPC / ZX Spectrum YM2149 (.ym) player on Karabas Go hardware FPGA YM2149!
// Supports YM2!, YM3!, YM3b, YM4!, YM5!, YM6! (raw and LHA -lh0/-lh4/-lh5/-lh6 compressed),
// interleaved & non-interleaved register streams, exact integer clock rescaling to the FPGA
// 1.7734 MHz YM2149, real hardware R_AY_TAP stereo output, and full OCP channel/note/scope telemetry!
#include <string.h>
#include <stdint.h>
#include "ym_fpga.h"
#include "lha_dec.h"
#include "mmio.h"
#include "audio.h"
#include "mixer.h"
#include "player_info.h"
#include "analysis.h"

#define YM_FPGA_CLK   1773400u
#define YM_RAW_MAX    (4u * 1024u * 1024u)
#define YM_UNP_BASE   (SDRAM_BASE + 0x00800000u) // upper SDRAM area for unpacked YM data
#define YM_UNP_CAP    (16u * 1024u * 1024u)
#define YM_CHUNK      256

static int Y_active = 0;
static int Y_ended = 0;
static int Y_paused = 0;
static int Y_vol = 64;
static char Y_err[48];
static char Y_title[64];
static uint32_t Y_file_size = 0;

static const uint8_t *Y_data = NULL;
static uint32_t Y_nframes = 0;
static uint32_t Y_loop_frame = 0;
static uint32_t Y_frame = 0;
static uint32_t Y_clock = 2000000u;
static uint32_t Y_hz = 50u;
static uint32_t Y_tick_samples = 960u;
static uint32_t Y_tick_left = 0;
static int Y_stride = 14;       // 14 for YM2/3/3b, 16 for YM4/5/6
static int Y_interleaved = 1;
static int Y_ym2 = 0;
static int Y_loop_count = 0;

static uint8_t Y_regs[16];
static uint8_t Y_prev_note[3];
static uint32_t Y_scope_ph[3];
static int32_t Y_last_l = 0, Y_last_r = 0, Y_peak_l = 0, Y_peak_r = 0;
static int32_t Y_dc_l = 0, Y_dc_r = 0;
static uint8_t Y_vu[3];

static void ym_set_err(const char *s) {
  int i = 0;
  for (; s && s[i] && i < (int)sizeof(Y_err) - 1; i++) Y_err[i] = s[i];
  Y_err[i] = 0;
}

static uint32_t be32(const uint8_t *p) {
  return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}
static uint16_t be16(const uint8_t *p) {
  return (uint16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]);
}

// Hardware FPGA YM2149 MMIO helpers (same RTL YM2149 pair as ay_fpga.c)
static void ym_hw_reg(int chip, int reg, int data) {
  MMIO(0xc0) = ((uint32_t)(chip & 1) << 12) | ((uint32_t)(reg & 15) << 8) | (uint32_t)(data & 0xff);
  for (volatile int i = 0; i < 32; i++) ;
}
static void ym_hw_reset(void) {
  MMIO(0xc0) = 1u << 31;
  for (volatile int i = 0; i < 2000; i++) ;
}
static void ym_hw_ctl(int on, int volume) {
  MMIO(0xc4) = (on ? 1u : 0u) | ((uint32_t)(volume & 0x7f) << 8);
}

// Convert YM2149 12-bit tone period (at Y_clock) to OCP note index (0..119, C-0..B-9)
static const uint32_t c0_hz_x256[12] = {
  4186, 4435, 4699, 4978, 5274, 5588, 5920, 6272, 6645, 7040, 7459, 7902
};

static int ym_period_to_note(uint32_t per) {
  if (per == 0) return -1;
  // f_hz = Y_clock / (16 * per) -> f_hz * 256 = (Y_clock * 16) / per
  uint32_t f256 = (uint32_t)(((uint64_t)Y_clock * 16u) / per);
  if (f256 < 3800u || f256 > 4200000u) return -1;
  int oct = 0;
  while (f256 >= 8150u && oct < 9) { f256 >>= 1; oct++; }
  int best = 0;
  uint32_t best_d = 0xFFFFFFFFu;
  for (int s = 0; s < 12; s++) {
    uint32_t d = f256 > c0_hz_x256[s] ? (f256 - c0_hz_x256[s]) : (c0_hz_x256[s] - f256);
    if (d < best_d) { best_d = d; best = s; }
  }
  int n = oct * 12 + best;
  if (n < 0) n = 0; else if (n > 119) n = 119;
  return n;
}

static uint32_t ym_scale_period(uint32_t p, uint32_t maxv) {
  if (p == 0 || Y_clock == YM_FPGA_CLK || Y_clock == 0) return p > maxv ? maxv : p;
  uint32_t s = (uint32_t)(((uint64_t)p * (uint64_t)YM_FPGA_CLK + (Y_clock >> 1)) / Y_clock);
  if (s < 1u) s = 1u;
  if (s > maxv) s = maxv;
  return s;
}

static void ym_apply_frame(uint32_t f) {
  uint8_t r[16];
  if (Y_interleaved) {
    for (int i = 0; i < Y_stride; i++)
      r[i] = Y_data[(uint32_t)i * Y_nframes + f];
  } else {
    memcpy(r, Y_data + f * (uint32_t)Y_stride, (size_t)Y_stride);
  }
  for (int i = Y_stride; i < 16; i++) r[i] = 0;

  // YM2! MadMax special quirk: r13 bit 7 indicates special envelope handling; mask cleanly
  if (Y_ym2) {
    if (r[11] == 0 && r[12] == 0 && (r[13] != 0xFF)) r[11] = 1;
  }

  // Save raw logical registers for telemetry
  for (int i = 0; i < 13; i++) Y_regs[i] = r[i];
  if (r[13] != 0xFF) Y_regs[13] = r[13] & 0x0F;

  // Rescale tone/noise/envelope periods from Atari ST/CPC clock to FPGA 1.7734 MHz YM2149
  for (int c = 0; c < 3; c++) {
    uint32_t per = (uint32_t)r[c * 2] | (((uint32_t)r[c * 2 + 1] & 0x0Fu) << 8);
    uint32_t sp = ym_scale_period(per, 4095u);
    ym_hw_reg(0, c * 2,     (int)(sp & 0xFFu));
    ym_hw_reg(0, c * 2 + 1, (int)((sp >> 8) & 0x0Fu));
  }
  uint32_t np = ym_scale_period((uint32_t)(r[6] & 0x1Fu), 31u);
  ym_hw_reg(0, 6, (int)(np & 0x1Fu));
  ym_hw_reg(0, 7, (int)(r[7] & 0x3Fu));
  ym_hw_reg(0, 8, (int)(r[8] & 0x1Fu));
  ym_hw_reg(0, 9, (int)(r[9] & 0x1Fu));
  ym_hw_reg(0, 10, (int)(r[10] & 0x1Fu));

  uint32_t ep = (uint32_t)r[11] | ((uint32_t)r[12] << 8);
  uint32_t sep = ym_scale_period(ep, 65535u);
  ym_hw_reg(0, 11, (int)(sep & 0xFFu));
  ym_hw_reg(0, 12, (int)((sep >> 8) & 0xFFu));
  if (r[13] != 0xFF) ym_hw_reg(0, 13, (int)(r[13] & 0x0Fu));

  // Emit OCP note telemetry on pitch/volume changes
  uint8_t mix = r[7];
  for (int c = 0; c < 3; c++) {
    uint8_t rv = r[8 + c];
    int env = (rv & 0x10) != 0;
    int lv = env ? 14 : (rv & 0x0F);
    int tone_on = !(mix & (1u << c));
    int noise_on = !(mix & (8u << c));
    int active_v = (lv > 0) && (tone_on || noise_on || env);
    Y_vu[c] = active_v ? (uint8_t)(lv >= 15 ? 255 : lv * 17) : 0;
    if (active_v && tone_on) {
      uint32_t per = (uint32_t)r[c * 2] | (((uint32_t)r[c * 2 + 1] & 0x0Fu) << 8);
      int note = ym_period_to_note(per);
      if (note >= 0 && (uint8_t)(note + 1) != Y_prev_note[c]) {
        Y_prev_note[c] = (uint8_t)(note + 1);
        int ins = env ? 4 : (noise_on ? 3 : 1);
        info_note(c, note, ins, lv * 4);
      }
    } else if (!active_v) {
      Y_prev_note[c] = 0;
    }
  }
}

static const uint8_t *skip_cstr(const uint8_t *p, const uint8_t *end, char *dst, int cap) {
  int i = 0;
  while (p < end && *p != 0) {
    if (dst && i < cap - 1) {
      uint8_t c = *p;
      dst[i++] = (c >= 0x20 && c < 0x7F) ? (char)c : ' ';
    }
    p++;
  }
  if (dst) {
    while (i > 0 && dst[i - 1] == ' ') i--;
    dst[i] = 0;
  }
  if (p < end && *p == 0) p++;
  return p;
}

static int ym_parse(const uint8_t *buf, uint32_t len) {
  if (!buf || len < 18) { ym_set_err("YM: file too small"); return -1; }
  Y_title[0] = 0;
  Y_ym2 = 0;
  Y_clock = 2000000u;
  Y_hz = 50u;
  Y_loop_frame = 0;
  Y_interleaved = 1;

  if (memcmp(buf, "YM2!", 4) == 0 || memcmp(buf, "YM3!", 4) == 0 || memcmp(buf, "YM3b", 4) == 0) {
    Y_ym2 = (buf[2] == '2');
    int has_loop = (buf[3] == 'b');
    uint32_t body = len - 4u - (has_loop ? 4u : 0u);
    if (body < 14u) { ym_set_err("YM3: no frames"); return -1; }
    Y_stride = 14;
    Y_nframes = body / 14u;
    Y_data = buf + 4;
    if (has_loop) {
      Y_loop_frame = be32(buf + len - 4);
      if (Y_loop_frame >= Y_nframes) Y_loop_frame = 0;
    }
    return 0;
  }

  if (memcmp(buf, "YM4!", 4) == 0 || memcmp(buf, "YM5!", 4) == 0 || memcmp(buf, "YM6!", 4) == 0) {
    if (len < 34 || memcmp(buf + 4, "LeOnArD!", 8) != 0) {
      ym_set_err("YM: bad LeOnArD! magic");
      return -1;
    }
    int v4 = (buf[2] == '4');
    Y_stride = 16;
    Y_nframes = be32(buf + 12);
    uint32_t attrib = be32(buf + 16);
    uint16_t ndrums = be16(buf + 20);
    Y_interleaved = (attrib & 1u) != 0;

    const uint8_t *p;
    const uint8_t *end = buf + len;
    if (v4) {
      Y_loop_frame = be32(buf + 22);
      p = buf + 26;
    } else {
      Y_clock = be32(buf + 22);
      if (Y_clock < 500000u || Y_clock > 8000000u) Y_clock = 2000000u;
      Y_hz = be16(buf + 26);
      if (Y_hz < 10u || Y_hz > 400u) Y_hz = 50u;
      Y_loop_frame = be32(buf + 28);
      uint16_t extra = be16(buf + 32);
      p = buf + 34 + extra;
    }

    // Skip digidrum sample blobs (big-endian 32-bit length + bytes)
    for (uint16_t d = 0; d < ndrums; d++) {
      if (p + 4 > end) { ym_set_err("YM: truncated drum"); return -1; }
      uint32_t dlen = be32(p);
      p += 4;
      if (p + dlen > end) { ym_set_err("YM: truncated drum data"); return -1; }
      p += dlen;
    }

    char author[48] = {0};
    p = skip_cstr(p, end, Y_title, (int)sizeof(Y_title));
    p = skip_cstr(p, end, author, (int)sizeof(author));
    p = skip_cstr(p, end, NULL, 0); // comments

    if (!Y_title[0] && author[0]) {
      int i = 0;
      for (; author[i] && i < (int)sizeof(Y_title) - 1; i++) Y_title[i] = author[i];
      Y_title[i] = 0;
    }

    if (p >= end) { ym_set_err("YM: no register data"); return -1; }
    uint32_t avail = (uint32_t)(end - p);
    if (Y_nframes == 0 || (uint64_t)Y_nframes * 16u > avail) {
      Y_nframes = avail / 16u;
    }
    if (Y_nframes == 0) { ym_set_err("YM: empty"); return -1; }
    if (Y_loop_frame >= Y_nframes) Y_loop_frame = 0;
    Y_data = p;
    return 0;
  }

  ym_set_err("YM: unknown header");
  return -1;
}

void ym_fpga_stop(void) {
  if (Y_active) {
    ym_hw_ctl(0, Y_vol);
    ym_hw_reset();
  }
  Y_active = 0;
  Y_ended = 0;
  Y_paused = 0;
  Y_data = NULL;
  Y_nframes = 0;
  Y_frame = 0;
  memset(Y_regs, 0, sizeof(Y_regs));
  memset(Y_vu, 0, sizeof(Y_vu));
  memset(Y_prev_note, 0, sizeof(Y_prev_note));
  Y_last_l = Y_last_r = Y_peak_l = Y_peak_r = 0;
}

int ym_fpga_start(const play_src_t *src, uint32_t size, play_progress_t progress) {
  ym_fpga_stop();
  if (!src || size < 18) { ym_set_err("YM: file too small"); return -1; }
  if (size > YM_RAW_MAX) { ym_set_err("YM: over 4 MB"); return -1; }

  const uint8_t *raw = NULL;
  if (src->f) {
    uint32_t t0 = R_US;
    while (!(R_SDRAM & 1)) {
      if ((uint32_t)(R_US - t0) > 200000u) { ym_set_err("YM: SDRAM not ready"); return -1; }
    }
    uint8_t *dst = (uint8_t *)SDRAM_BASE;
    uint32_t off = 0;
    while (off < size) {
      uint32_t n = size - off;
      if (n > 4096) n = 4096;
      UINT got = 0;
      if (src_read((play_src_t *)src, off, dst + off, n, &got) != 0 || got == 0) {
        ym_set_err("YM: read error");
        return -1;
      }
      off += got;
      if (progress && ((off >> 15) != ((off - got) >> 15) || off == size)) progress(off, size);
    }
    raw = dst;
  } else {
    raw = src->mem;
  }

  const uint8_t *ym_buf = raw;
  uint32_t ym_len = size;

  // Transparently unpack LHA-compressed YM archives (-lh0-, -lh4-, -lh5-, -lh6-) into upper SDRAM
  if (size >= 24 && raw[2] == '-' && raw[3] == 'l' && raw[4] == 'h' && raw[6] == '-') {
    uint8_t *unp = (uint8_t *)YM_UNP_BASE;
    uint32_t ulen = lha_extract_first(raw, size, unp, YM_UNP_CAP);
    if (ulen == 0) { ym_set_err("YM: LHA unpack failed"); return -1; }
    ym_buf = unp;
    ym_len = ulen;
  }

  if (ym_parse(ym_buf, ym_len) != 0) return -1;

  Y_file_size = size;
  Y_frame = 0;
  Y_loop_count = 0;
  Y_tick_samples = (48000u + (Y_hz >> 1)) / Y_hz;
  if (Y_tick_samples < 64u) Y_tick_samples = 64u;
  Y_tick_left = 0;
  memset(Y_regs, 0, sizeof(Y_regs));
  memset(Y_vu, 0, sizeof(Y_vu));
  memset(Y_prev_note, 0, sizeof(Y_prev_note));
  memset(Y_scope_ph, 0, sizeof(Y_scope_ph));
  Y_last_l = Y_last_r = Y_peak_l = Y_peak_r = 0;
  Y_dc_l = Y_dc_r = 0;

  info_begin();
  ym_hw_ctl(0, 0);
  ym_hw_reset();
  // Drain stale AY tap samples
  for (int i = 0; i < 1024 && (R_AY_TAP_STAT & 1); i++) (void)R_AY_TAP;
  // Pre-fill DAC FIFO with ~21 ms cushion so real-time R_AY_TAP transfer never underruns during redraws.
  if (audio_free() >= 1536) {
    for (int i = 0; i < 1024; i++) audio_write(0, 0);
  }

  ym_apply_frame(0);
  Y_frame = 1;
  Y_tick_left = Y_tick_samples;
  Y_active = 1;
  Y_ended = 0;
  Y_paused = 0;
  Y_err[0] = 0;
  return 0;
}

void ym_fpga_service(void) {
  if (!Y_active || Y_paused) return;
  int free = audio_free();
  while (free > 0 && Y_active) {
    if (Y_tick_left == 0) {
      if (Y_frame >= Y_nframes) {
        if (Y_loop_frame < Y_nframes && Y_loop_count == 0) {
          Y_active = 0;
          Y_ended = 1;
          ym_hw_ctl(0, Y_vol);
          break;
        }
        Y_frame = Y_loop_frame;
        Y_loop_count++;
      }
      ym_apply_frame(Y_frame++);
      Y_tick_left = Y_tick_samples;
    }

    int n = free > YM_CHUNK ? YM_CHUNK : free;
    if (n > (int)Y_tick_left) n = (int)Y_tick_left;
    if (n <= 0) break;

    int got = 0;
    for (int i = 0; i < n; i++) {
      if ((R_AY_TAP_STAT & 1) == 0) break;
      uint32_t v = R_AY_TAP;
      int32_t raw_l = (int16_t)(v >> 16);
      int32_t raw_r = (int16_t)(v & 0xFFFFu);
      Y_dc_l += raw_l - (Y_dc_l >> 10);
      Y_dc_r += raw_r - (Y_dc_r >> 10);
      int32_t l = raw_l - (Y_dc_l >> 10);
      int32_t r = raw_r - (Y_dc_r >> 10);
      l = (l * Y_vol) >> 6;
      r = (r * Y_vol) >> 6;
      if (l > 32767) l = 32767; else if (l < -32768) l = -32768;
      if (r > 32767) r = 32767; else if (r < -32768) r = -32768;
      int32_t al = l < 0 ? -l : l;
      int32_t ar = r < 0 ? -r : r;
      if (al > Y_peak_l) Y_peak_l = al;
      if (ar > Y_peak_r) Y_peak_r = ar;
      Y_last_l = l; Y_last_r = r;
      mixer_write((int16_t)l, (int16_t)r);
      got++;
    }
    if (got == 0) break;
    free -= got;
    Y_tick_left -= (uint32_t)got;
  }
}

int ym_fpga_active(void) { return Y_active; }
int ym_fpga_finished(void) { return Y_ended; }
const char *ym_fpga_error(void) { return Y_err; }
const char *ym_fpga_title(void) { return Y_title; }

int ym_fpga_position(uint32_t *cur, uint32_t *total) {
  if (!Y_active) return 0;
  uint32_t hz = Y_hz ? Y_hz : 50u;
  if (cur) *cur = Y_frame / hz;
  if (total) *total = (Y_nframes + hz - 1u) / hz;
  return 2;
}

void ym_fpga_info(fmt_info_t *o) {
  uint32_t pat = Y_frame >> 6;
  uint32_t total_pat = (Y_nframes + 63u) >> 6;
  o->channels = 3;
  o->samples = 4;
  o->order = (int)(pat > 255u ? 255u : pat);
  o->pattern = (int)(pat & 0xFFu);
  o->row = (int)(Y_frame & 63u);
  o->song_len = (int)(total_pat > 255u ? 255u : total_pat);
  o->speed = 1;
  o->bpm = (int)Y_hz;
  o->size = Y_file_size;
}

void ym_fpga_audio(fmt_audio_t *o) {
  info_channel_reset();
  memset(o->vu, 0, sizeof(o->vu));
  for (int c = 0; c < 3; c++) {
    o->vu[c] = Y_vu[c];
    info_channel(c, Y_vu[c]);
  }
  o->level_l = Y_last_l;
  o->level_r = Y_last_r;
  o->peak_l = Y_peak_l;
  o->peak_r = Y_peak_r;
  o->volume = Y_vol;
  o->paused = Y_paused;
  Y_peak_l = Y_peak_r = 0;
}

int ym_fpga_get_volume(void) { return Y_vol; }
int ym_fpga_set_volume(int v) {
  if (v < 0) v = 0; else if (v > 64) v = 64;
  Y_vol = v;
  return Y_vol;
}
int ym_fpga_pause(int on) {
  if (on < 0) Y_paused = !Y_paused; else Y_paused = on ? 1 : 0;
  if (Y_active) ym_hw_ctl(0, Y_vol);
  return Y_paused;
}

int ym_fpga_inst_name(int idx1, char *dst, int cap) {
  static const char *const nm[4] = {
    "YM2149 Square Tone", "YM2149 White Noise", "YM2149 Tone + Noise", "YM2149 Hard Envelope"
  };
  if (!dst || cap <= 0 || idx1 < 1 || idx1 > 4) return 0;
  const char *s = nm[idx1 - 1];
  int i = 0;
  for (; s[i] && i < cap - 1; i++) dst[i] = s[i];
  dst[i] = 0;
  return i;
}

int ym_fpga_chan_state(fmt_chan_state_t *out, int max_ch) {
  if (!Y_active) return 0;
  int n = 3 < max_ch ? 3 : max_ch;
  static const uint8_t abc_pan[3] = { 48, 128, 208 };
  uint8_t mix = Y_regs[7];
  for (int c = 0; c < n; c++) {
    uint8_t rv = Y_regs[8 + c];
    int env = (rv & 0x10) != 0;
    int lv = env ? 14 : (rv & 0x0F);
    int tone_on = !(mix & (1u << c));
    int noise_on = !(mix & (8u << c));
    out[c].active = (uint8_t)(Y_vu[c] > 0);
    out[c].pan = abc_pan[c];
    out[c].vol = (uint8_t)(lv * 4);
    out[c].ins = (uint8_t)(env ? 4 : (tone_on && noise_on ? 3 : (noise_on ? 2 : 1)));
    out[c].fx_kind = env ? FMT_FX_ENVPOS : (noise_on ? FMT_FX_TREMOR : FMT_FX_NONE);
    out[c].eff = 0;
    out[c].par = 0;
    out[c].pad = 0;
  }
  return n;
}

int ym_fpga_chan_scope(int ch, int16_t *dst, int n) {
  if (!Y_active || Y_paused || ch < 0 || ch >= 3 || !dst || n <= 0) return 0;
  if (Y_vu[ch] == 0) return 0;
  uint32_t per = (uint32_t)Y_regs[ch * 2] | (((uint32_t)Y_regs[ch * 2 + 1] & 0x0Fu) << 8);
  if (per == 0) per = 1;
  uint32_t step = (uint32_t)(((uint64_t)Y_clock << 28) / ((uint64_t)per * 48000u));
  int16_t amp = (int16_t)((int32_t)Y_vu[ch] * 96);
  uint32_t ph = Y_scope_ph[ch];
  int tone_on = !(Y_regs[7] & (1u << ch));
  uint32_t rng = 0xACE1u ^ (ph >> 16);
  for (int i = 0; i < n; i++) {
    ph += step;
    if (tone_on) {
      dst[i] = (ph & 0x80000000u) ? amp : (int16_t)-amp;
    } else {
      rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5;
      dst[i] = (int16_t)(((int32_t)(int8_t)(rng & 0xFFu) * amp) >> 7);
    }
  }
  Y_scope_ph[ch] = ph;
  return n;
}
