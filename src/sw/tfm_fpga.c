// Unified TurboSound FM (2x YM2203: 6 FM + optional 6 SSG) player for Cubic Player (Karabas Edition).
// Reuses pure-integer vgm_ym2612_t (clocked at 7.0 MHz = 2x 3.5 MHz OPN) + vgm_ay_t[2] (1.75 MHz SSG)
// at 24 kHz with linear upsampling to 48 kHz (matching VGM OPN2/OPN).
//
// Supported formats:
//   - TFC ("TFMcom"): 6-channel compressed TurboFM Compiled stream (50/60 Hz)
//   - TFD ("TFMD"):   raw dual-YM2203 register dump (50 Hz, supports FM + SSG)
//   - TFE / TF0:      TFM Music Maker v0.1-v1.2 & v1.3+ ("TFMfmtV2") tracker modules
//   - TFM:            auto-detects any of the above
#include <string.h>
#include <stdint.h>
#include "tfm_fpga.h"
#include "vgm_chips.h"
#include "ay/ay_engine.h"
#include "mmio.h"
#include "audio.h"
#include "player_info.h"
#include "analysis.h"

#define TFM_RAW_MAX    (2u * 1024u * 1024u)
#define TFM_UNP_BASE   (SDRAM_BASE + 0x00200000u)
#define TFM_V05_SIZE   1981904u
#define TFM_V13_SIZE   4341209u
#define TFM_BLK        16

enum {
  TFM_KIND_NONE = 0,
  TFM_KIND_TFC,
  TFM_KIND_TFD,
  TFM_KIND_TFE05,
  TFM_KIND_TFE13
};

// ---- Shared chip & player state ----
static int          T_active = 0;
static int          T_ended = 0;
static int          T_paused = 0;
static int          T_vol = 64;
static int          T_kind = TFM_KIND_NONE;
static char         T_err[48];
static char         T_title[64];
static uint32_t     T_file_size = 0;
static uint32_t     T_int_freq = 50;
static uint32_t     T_frame_smp = 480; // VGM_SR (24000) / int_freq
static uint32_t     T_tick_rem = 0;
static uint32_t     T_cur_frame = 0;
static uint32_t     T_tot_frames = 0;

static vgm_ym2612_t T_fm;
static vgm_ay_t     T_ssg[2];
static uint8_t      T_ssg_used[2];
static uint8_t      T_mtc_ay = 0; // 1 when MTC also ticks ay_engine_tick() into T_ssg[0..1]
static uint8_t      T_mtc_ay_chips = 0;

extern const uint8_t *ayp_regs(int chip);
extern uint16_t ayp_written(int chip);
extern void ayp_clear_written(int chip);

static int16_t      T_prev_l = 0, T_prev_r = 0;
static int32_t      T_last_l = 0, T_last_r = 0, T_peak_l = 0, T_peak_r = 0;
static uint32_t     T_scope_ph[12];

static const uint8_t *T_raw = NULL;
static uint32_t       T_raw_len = 0;

// ---- Helpers ----
static uint16_t le16(const uint8_t *p) {
  return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}
static uint16_t be16(const uint8_t *p) {
  return (uint16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]);
}
static int16_t be16s(const uint8_t *p) {
  return (int16_t)be16(p);
}

static void tfm_set_err(const char *s) {
  int i = 0;
  for (; s && s[i] && i < (int)sizeof(T_err) - 1; i++) T_err[i] = s[i];
  T_err[i] = 0;
}

static void tfm_copy_clean(char *dst, int cap, const char *src, int maxlen) {
  int o = 0;
  for (int i = 0; i < maxlen && src[i] && o < cap - 1; i++) {
    uint8_t c = (uint8_t)src[i];
    if (c == 0xFFu) break;
    dst[o++] = (c >= 0x20u && c < 0x7Fu) ? (char)c : ' ';
  }
  while (o > 0 && dst[o - 1] == ' ') o--;
  dst[o] = 0;
}

static void tfm_set_title_author(const char *title, int tlen, const char *author, int alen) {
  char t[48], a[48];
  tfm_copy_clean(t, (int)sizeof(t), title, tlen);
  tfm_copy_clean(a, (int)sizeof(a), author, alen);
  int o = 0;
  if (a[0]) {
    for (int i = 0; a[i] && o < (int)sizeof(T_title) - 1; i++) T_title[o++] = a[i];
  }
  if (t[0]) {
    if (o > 0 && o + 3 < (int)sizeof(T_title)) {
      T_title[o++] = ' '; T_title[o++] = '-'; T_title[o++] = ' ';
    }
    for (int i = 0; t[i] && o < (int)sizeof(T_title) - 1; i++) T_title[o++] = t[i];
  }
  T_title[o] = 0;
}

// Route a single YM2203 register write (chip 0 or 1) to our 2xYM2203 chip model
static void tfm_chip_write(int chip, uint8_t reg, uint8_t val) {
  chip &= 1;
  if (reg < 0x10u) {
    T_ssg_used[chip] = 1;
    vgm_ay_write(&T_ssg[chip], reg, val);
    return;
  }
  if (reg == 0x28u) {
    int ch = val & 7;
    if (chip == 1 && ch < 3) {
      val = (uint8_t)((val & 0xF0u) | (ch + 4));
    }
    vgm_ym2612_write(&T_fm, 0, 0x28u, val);
    return;
  }
  vgm_ym2612_write(&T_fm, chip, reg, val);
}

// ============================================================================
// 1. TFD ("TFMD") — Raw TurboFM 50 Hz Register Dump
// ============================================================================
static uint32_t TFD_pos = 0;
static uint32_t TFD_start = 0;
static uint32_t TFD_skip = 0;
static int      TFD_chip = 0;

static int tfd_init(const uint8_t *d, uint32_t sz) {
  if (sz < 8u || memcmp(d, "TFMD", 4) != 0) return -1;
  uint32_t p = 4;
  const char *s[3] = { "", "", "" };
  int sl[3] = { 0, 0, 0 };
  for (int k = 0; k < 3; k++) {
    s[k] = (const char *)(d + p);
    uint32_t st = p;
    while (p < sz && d[p] != 0) p++;
    if (p >= sz) return -1;
    sl[k] = (int)(p - st);
    p++;
  }
  tfm_set_title_author(s[0], sl[0], s[1], sl[1]);
  TFD_start = p;
  TFD_pos = p;
  TFD_skip = 0;
  TFD_chip = 0;

  // Fast pre-pass to count total frames
  uint32_t frames = 0;
  uint32_t q = p;
  while (q < sz) {
    uint8_t b = d[q++];
    if (b == 0xFBu) break;
    else if (b == 0xFFu) frames++;
    else if (b == 0xFEu) { if (q < sz) frames += 3u + d[q++]; else break; }
    else if (b == 0xFDu || b == 0xFCu || b == 0xFAu) { /* control */ }
    else { if (q < sz) q++; else break; }
  }
  if (frames == 0) return -1;
  T_tot_frames = frames;
  T_int_freq = 50;
  return 0;
}

static void tfd_tick(void) {
  if (TFD_skip > 0) {
    TFD_skip--;
    return;
  }
  int guard = 0;
  while (TFD_pos < T_raw_len && guard++ < 512) {
    uint8_t b = T_raw[TFD_pos++];
    if (b == 0xFFu) {
      TFD_chip = 0;
      return;
    } else if (b == 0xFEu) {
      TFD_chip = 0;
      if (TFD_pos < T_raw_len) {
        uint32_t sk = 3u + T_raw[TFD_pos++];
        TFD_skip = sk > 0 ? sk - 1u : 0u;
      }
      return;
    } else if (b == 0xFDu) {
      TFD_chip = 1;
    } else if (b == 0xFCu) {
      TFD_chip = 0;
    } else if (b == 0xFAu) {
      // loop marker (play once)
    } else if (b == 0xFBu) {
      T_active = 0;
      T_ended = 1;
      return;
    } else {
      if (TFD_pos >= T_raw_len) { T_active = 0; T_ended = 1; return; }
      uint8_t val = T_raw[TFD_pos++];
      tfm_chip_write(TFD_chip, b, val);
    }
  }
  if (TFD_pos >= T_raw_len) {
    T_active = 0;
    T_ended = 1;
  }
}

// ============================================================================
// 2. TFC ("TFMcom") — 6-Channel Compressed TurboFM Stream
// ============================================================================
typedef struct {
  uint32_t cur;
  uint32_t ret;
  uint32_t rep;
  uint32_t skip;
  uint32_t loop_cur;
  uint16_t freq;
  uint8_t  ended;
} tfc_ch_t;

static tfc_ch_t TFC_ch[6];

static uint32_t tfc_adv(uint32_t cur, int32_t off, uint32_t sz) {
  int64_t np = (int64_t)cur + (int64_t)off;
  if (np < 0 || (uint64_t)np >= sz) return sz;
  return (uint32_t)np;
}

static uint32_t tfc_exec_frame_data(int c, uint32_t cur, int emit) {
  if (cur >= T_raw_len) return T_raw_len;
  uint8_t data = T_raw[cur++];
  int chip = c < 3 ? 0 : 1;
  uint8_t key = (uint8_t)(c < 3 ? c : (c + 1));
  uint8_t sub = (uint8_t)(c % 3);

  if (emit && (data & 0xC0u)) {
    vgm_ym2612_write(&T_fm, 0, 0x28u, key);
  }
  if (data & 0x01u) {
    if (cur + 2u > T_raw_len) return T_raw_len;
    uint16_t fr = be16(T_raw + cur);
    cur += 2u;
    TFC_ch[c].freq = fr;
    if (emit) {
      tfm_chip_write(chip, (uint8_t)(0xA4u + sub), (uint8_t)(fr >> 8));
      tfm_chip_write(chip, (uint8_t)(0xA0u + sub), (uint8_t)(fr & 0xFFu));
    }
  }
  uint8_t nregs = (uint8_t)((data & 0x3Eu) >> 1);
  for (uint8_t i = 0; i < nregs; i++) {
    if (cur + 2u > T_raw_len) return T_raw_len;
    uint8_t r = T_raw[cur++];
    uint8_t v = T_raw[cur++];
    if (emit) tfm_chip_write(chip, r, v);
  }
  if (emit && (data & 0x80u)) {
    vgm_ym2612_write(&T_fm, 0, 0x28u, (uint8_t)(0xF0u | key));
  }
  return cur;
}

static void tfc_step_channel(int c, int emit) {
  tfc_ch_t *ch = &TFC_ch[c];
  if (ch->ended) return;
  if (ch->skip > 0) {
    ch->skip--;
    return;
  }
  if (ch->rep > 0) {
    if (--ch->rep == 0) {
      ch->cur = ch->ret;
      ch->ret = 0;
    }
  }
  int guard = 0;
  while (ch->cur < T_raw_len && guard++ < 64) {
    uint8_t cmd = T_raw[ch->cur++];
    if (cmd == 0x7Fu) {
      ch->ended = 1;
      return;
    } else if (cmd == 0x7Eu) {
      ch->loop_cur = ch->cur;
      continue;
    } else if (cmd == 0xD0u) {
      if (ch->cur + 3u > T_raw_len) { ch->ended = 1; return; }
      ch->rep = T_raw[ch->cur++];
      int16_t off = be16s(T_raw + ch->cur);
      ch->cur += 2u;
      ch->ret = ch->cur;
      ch->cur = tfc_adv(ch->cur, off, T_raw_len);
      break;
    } else {
      ch->cur--;
      break;
    }
  }
  if (ch->cur >= T_raw_len) { ch->ended = 1; return; }

  uint8_t cmd = T_raw[ch->cur++];
  if (cmd == 0xBFu) {
    if (ch->cur + 2u > T_raw_len) { ch->ended = 1; return; }
    int16_t off = be16s(T_raw + ch->cur);
    ch->cur += 2u;
    tfc_exec_frame_data(c, tfc_adv(ch->cur, off, T_raw_len), emit);
  } else if (cmd == 0xFFu) {
    if (ch->cur >= T_raw_len) { ch->ended = 1; return; }
    int32_t off = -256 + (int32_t)T_raw[ch->cur++];
    tfc_exec_frame_data(c, tfc_adv(ch->cur, off, T_raw_len), emit);
  } else if (cmd >= 0xE0u) {
    uint32_t cnt = 256u - cmd;
    ch->skip = cnt > 0 ? cnt - 1u : 0u;
  } else if (cmd >= 0xC0u) {
    uint32_t slide = (uint32_t)cmd + 0x30u;
    uint16_t oldf = ch->freq;
    uint16_t newf = (uint16_t)((oldf & 0xFF00u) | ((oldf + slide) & 0xFFu));
    ch->freq = newf;
    if (emit) {
      int chip = c < 3 ? 0 : 1;
      uint8_t sub = (uint8_t)(c % 3);
      tfm_chip_write(chip, (uint8_t)(0xA4u + sub), (uint8_t)(newf >> 8));
      tfm_chip_write(chip, (uint8_t)(0xA0u + sub), (uint8_t)(newf & 0xFFu));
    }
  } else {
    ch->cur = tfc_exec_frame_data(c, ch->cur - 1u, emit);
  }
}

static int tfc_init(const uint8_t *d, uint32_t sz) {
  if (sz < 43u || memcmp(d, "TFMcom", 6) != 0) return -1;
  uint8_t freq = d[9];
  T_int_freq = (freq == 50u || freq == 60u) ? freq : 50u;

  uint16_t offs[6];
  for (int c = 0; c < 6; c++) {
    offs[c] = le16(d + 10 + c * 2);
    if (offs[c] >= sz) return -1;
  }

  // Metadata C-strings right after 34-byte header
  uint32_t p = 34;
  const char *s[3] = { "", "", "" };
  int sl[3] = { 0, 0, 0 };
  for (int k = 0; k < 3; k++) {
    s[k] = (const char *)(d + p);
    uint32_t st = p;
    while (p < sz && d[p] != 0) p++;
    sl[k] = (int)(p - st);
    if (p < sz) p++;
  }
  tfm_set_title_author(s[0], sl[0], s[1], sl[1]);

  // Pre-scan channel lengths (max 60,000 frames = 20 min guard)
  uint32_t max_fr = 0;
  for (int c = 0; c < 6; c++) {
    memset(&TFC_ch[c], 0, sizeof(tfc_ch_t));
    TFC_ch[c].cur = offs[c];
    TFC_ch[c].loop_cur = offs[c];
    uint32_t fr = 0;
    while (!TFC_ch[c].ended && fr < 60000u) {
      tfc_step_channel(c, 0);
      if (!TFC_ch[c].ended) fr++;
    }
    if (fr > max_fr) max_fr = fr;
    // Reset for actual playback
    memset(&TFC_ch[c], 0, sizeof(tfc_ch_t));
    TFC_ch[c].cur = offs[c];
    TFC_ch[c].loop_cur = offs[c];
  }
  if (max_fr == 0) return -1;
  T_tot_frames = max_fr;
  return 0;
}

static void tfc_tick(void) {
  int any = 0;
  for (int c = 0; c < 6; c++) {
    if (!TFC_ch[c].ended) {
      tfc_step_channel(c, 1);
      if (!TFC_ch[c].ended) any = 1;
    }
  }
  if (!any) {
    T_active = 0;
    T_ended = 1;
  }
}

// ============================================================================
// 3. TFE / TF0 — TFM Music Maker v0.1-v1.2 (v05) & v1.3+ (v13, "TFMfmtV2")
// ============================================================================
typedef struct {
  int32_t  note;       // fixed point Q5 (1/32 halftone), -1 = none
  int32_t  vol;        // fixed point Q3 (1/8 level), 0..0xF8
  uint8_t  ins;        // 1..255, 0=none
  uint8_t  alg;        // 0..7, 255=none
  uint8_t  tl[4];
  uint8_t  has_tone;
  uint8_t  has_vol;
  // Effects
  uint8_t  arp_pos;
  uint8_t  arp_add[3];
  uint8_t  arp_val;
  uint8_t  ts_en;
  int32_t  ts_up, ts_dn;
  uint8_t  vib_en;
  uint8_t  vib_pos, vib_spd;
  int32_t  vib_dep, vib_val;
  uint8_t  vs_en;
  int32_t  vs_up, vs_dn;
  uint8_t  por_en;
  int32_t  por_step, por_tgt;
  int16_t  retrig, cut, delay;
} tfe_ch_t;

static const uint8_t *TFE_hdr = NULL;
static int      TFE_v13 = 0;
static uint16_t TFE_npos = 0;
static uint8_t  TFE_loop_pos = 0;
static uint8_t  TFE_even_spd = 6, TFE_odd_spd = 6, TFE_interleave = 1, TFE_il_cnt = 0;
static uint16_t TFE_pos = 0;
static uint8_t  TFE_pat = 0;
static uint16_t TFE_line = 0;
static uint8_t  TFE_quirk = 0;
static uint8_t  TFE_spec_mode = 0;
static int8_t   TFE_tone_off[4];
static tfe_ch_t TFE_ch[6];

// Pattern loop state (E6x)
static uint8_t  TFE_lp_active = 0;
static uint16_t TFE_lp_pos = 0;
static uint16_t TFE_lp_line = 0;
static uint8_t  TFE_lp_cnt = 0;
static uint8_t  TFE_lp_jump = 0;

// Byte offsets into unpacked RawHeader
static inline const uint8_t *tfe_positions(void) { return TFE_hdr + (TFE_v13 ? 531u : 522u); }
static inline const uint8_t *tfe_ins_names(void) { return TFE_hdr + (TFE_v13 ? 787u : 778u); }
static inline const uint8_t *tfe_ins_data(void)  { return TFE_hdr + (TFE_v13 ? 4867u : 4858u); }
static inline const uint8_t *tfe_pat_sizes(void) { return TFE_hdr + (TFE_v13 ? 15577u : 15568u); }
static inline const uint8_t *tfe_pat_base(int pat) {
  return TFE_hdr + (TFE_v13 ? 15833u : 15824u) + (uint32_t)pat * (TFE_v13 ? 16896u : 7680u);
}

static int tfe_decompress(const uint8_t *src, uint32_t slen, uint8_t *dst, uint32_t sig_sz, uint32_t target_sz) {
  uint32_t sp = 0, dp = 0;
  if (sig_sz > slen || sig_sz > target_sz) return -1;
  for (uint32_t i = 0; i < sig_sz; i++) dst[dp++] = src[sp++];
  int last = -1;
  while (dp < target_sz) {
    if (sp >= slen) return -1;
    uint8_t sym = src[sp++];
    if (sym == 0x80u) {
      uint32_t cnt = 0;
      uint32_t sh = 0;
      for (;;) {
        if (sp >= slen || sh > 21u) return -1;
        uint8_t b = src[sp++];
        cnt |= (uint32_t)(b & 0x7Fu) << sh;
        if (b & 0x80u) break;
        sh += 7u;
      }
      if (cnt > 0u) {
        if (cnt <= 1u || last < 0) return -1;
        uint32_t rep = cnt - 1u;
        if (rep > target_sz - dp) return -1;
        memset(dst + dp, last, rep);
        dp += rep;
        last = -1;
      } else {
        dst[dp++] = 0x80u;
      }
    } else {
      last = sym;
      dst[dp++] = sym;
    }
  }
  return (dp == target_sz) ? 0 : -1;
}

typedef struct {
  uint8_t code;
  uint8_t param;
} tfe_fx_t;

typedef struct {
  uint8_t  note;   // raw ^ 0xFF: 0xFF=none, 0xFE=keyoff, else note
  uint8_t  vol;
  uint8_t  ins;
  tfe_fx_t fx[4];
} tfe_cell_t;

static void tfe_read_cell(int pat, int row, int ch, tfe_cell_t *out) {
  const uint8_t *pb = tfe_pat_base(pat);
  memset(out, 0, sizeof(*out));
  if (TFE_v13) {
    const uint8_t *cb = pb + (uint32_t)ch * 2816u;
    out->note = cb[row] ^ 0xFFu;
    out->vol  = cb[256 + row];
    out->ins  = cb[512 + row];
    for (int e = 0; e < 4; e++) {
      out->fx[e].code  = cb[768 + e * 512 + row];
      out->fx[e].param = cb[768 + e * 512 + 256 + row];
    }
  } else {
    const uint8_t *cb = pb + (uint32_t)ch * 1280u;
    out->note = cb[row] ^ 0xFFu;
    out->vol  = cb[256 + row];
    out->ins  = cb[512 + row];
    uint8_t code  = cb[768 + row];
    uint8_t param = cb[1024 + row];
    if (code == 11u && param != 0u) {
      out->fx[0].code = 11; out->fx[0].param = 1;
      out->fx[1].code = 11; out->fx[1].param = (uint8_t)(16u | (param >> 4));
      out->fx[2].code = 11; out->fx[2].param = (uint8_t)(32u | (param & 15u));
      out->fx[3].code = 11; out->fx[3].param = 0x3Cu;
    } else {
      out->fx[0].code = code; out->fx[0].param = param;
      out->fx[1].code = 7; out->fx[2].code = 7; out->fx[3].code = 7;
    }
  }
}

static inline uint8_t tfe_encode_dt(int8_t d) {
  return (uint8_t)(d >= 0 ? d : (4 - d));
}

static void tfe_write_op(int ch, uint8_t base, int op, uint8_t val) {
  int chip = ch >= 3 ? 1 : 0;
  int sub = ch >= 3 ? (ch - 3) : ch;
  tfm_chip_write(chip, (uint8_t)(base + op * 4 + sub), val);
}

static void tfe_write_ch(int ch, uint8_t base, uint8_t val) {
  int chip = ch >= 3 ? 1 : 0;
  int sub = ch >= 3 ? (ch - 3) : ch;
  tfm_chip_write(chip, (uint8_t)(base + sub), val);
}

static void tfe_key(int ch, uint8_t mask) {
  int chip = ch >= 3 ? 1 : 0;
  int sub = ch >= 3 ? (ch - 3) : ch;
  tfm_chip_write(chip, 0x28u, (uint8_t)(sub | (mask << 4)));
}

static void tfe_load_ins(int ch, uint8_t ins_idx, const int8_t mult_ovr[4]) {
  if (ins_idx < 1 || ins_idx > 255) ins_idx = 1;
  const uint8_t *raw = tfe_ins_data() + (uint32_t)(ins_idx - 1u) * 42u;
  tfe_ch_t *st = &TFE_ch[ch];
  st->ins = ins_idx;
  st->alg = raw[0] & 7u;
  uint8_t fb = raw[1] & 7u;
  tfe_write_ch(ch, 0xB0u, (uint8_t)(st->alg | (fb << 3)));
  for (int op = 0; op < 4; op++) {
    const uint8_t *o = raw + 2 + op * 10;
    uint8_t mult = (mult_ovr[op] >= 0) ? (uint8_t)mult_ovr[op] : (o[0] & 15u);
    int8_t  dt   = (int8_t)o[1];
    uint8_t tl   = o[2] ^ 0x7Fu;
    uint8_t ks   = o[3] & 3u;
    uint8_t ar   = (TFE_v13 ? (o[4] ^ 0x1Fu) : o[4]) & 0x1Fu;
    uint8_t dr   = (TFE_v13 ? (o[5] ^ 0x1Fu) : o[5]) & 0x1Fu;
    uint8_t sr   = (TFE_v13 ? (o[6] ^ 0x1Fu) : o[6]) & 0x1Fu;
    uint8_t rr   = (TFE_v13 ? (o[7] ^ 0x0Fu) : o[7]) & 0x0Fu;
    uint8_t sl   = o[8] & 15u;
    uint8_t eg   = o[9] & 15u;
    st->tl[op] = tl;
    tfe_write_op(ch, 0x30u, op, (uint8_t)((tfe_encode_dt(dt) << 4) | mult));
    tfe_write_op(ch, 0x50u, op, (uint8_t)((ks << 6) | ar));
    tfe_write_op(ch, 0x60u, op, dr);
    tfe_write_op(ch, 0x70u, op, sr);
    tfe_write_op(ch, 0x80u, op, (uint8_t)((sl << 4) | rr));
    tfe_write_op(ch, 0x90u, op, eg);
  }
}

static void tfe_set_level(int ch) {
  static const uint8_t MIX_TBL[8] = { 0x08, 0x08, 0x08, 0x08, 0x0C, 0x0E, 0x0E, 0x0F };
  static const uint8_t LVL_TBL[32] = {
    0x00, 0x00, 0x58, 0x5A, 0x5B, 0x5D, 0x5F, 0x60, 0x61, 0x62, 0x64,
    0x66, 0x68, 0x6A, 0x6B, 0x6D, 0x6E, 0x70, 0x71, 0x72, 0x73, 0x74,
    0x76, 0x77, 0x78, 0x79, 0x7A, 0x7B, 0x7C, 0x7D, 0x7E, 0x7F
  };
  tfe_ch_t *st = &TFE_ch[ch];
  if (st->alg > 7u) return;
  uint8_t mix = MIX_TBL[st->alg];
  int vi = st->vol >> 3;
  if (vi < 0) vi = 0; else if (vi > 31) vi = 31;
  uint32_t scale = LVL_TBL[vi];
  for (int op = 0; op < 4; op++) {
    uint8_t tl = st->tl[op];
    uint8_t out = (mix & (1u << op)) ? (uint8_t)(0x7Fu - (((0x7Fu - tl) * scale) / 127u)) : tl;
    tfe_write_op(ch, 0x40u, op, out);
  }
}

static void tfe_convert_note(int32_t nq5, uint8_t *oct, uint16_t *freq) {
  static const uint16_t FREQS[14] = {
    707, 749, 793, 840, 890, 943, 999, 1059, 1122, 1189, 1259, 1334, 1413, 1497
  };
  if (nq5 < 0) nq5 = 0;
  else if (nq5 > 0xBFF) nq5 = 0xBFF;
  int tot = nq5 >> 5;
  int frac = nq5 & 31;
  int o = tot / 12;
  int h = tot % 12;
  *oct = (uint8_t)(o & 7);
  *freq = (uint16_t)(FREQS[h] + (((int)(FREQS[h + 1] - FREQS[h]) * frac) >> 5));
}

static void tfe_set_tone(int ch) {
  tfe_ch_t *st = &TFE_ch[ch];
  if (st->note < 0) return;
  int32_t nq5 = st->note + ((int32_t)st->arp_val << 5) + st->vib_val;
  uint8_t oct; uint16_t fr;
  tfe_convert_note(nq5, &oct, &fr);
  tfe_write_ch(ch, 0xA4u, (uint8_t)((oct << 3) | (fr >> 8)));
  tfe_write_ch(ch, 0xA0u, (uint8_t)(fr & 0xFFu));

  if (ch == 2 && TFE_spec_mode) {
    static const uint8_t hi_r[4] = { 0xA4, 0xAC, 0xAE, 0xAD };
    static const uint8_t lo_r[4] = { 0xA0, 0xA8, 0xAA, 0xA9 };
    for (int op = 1; op < 4; op++) {
      tfe_convert_note(nq5 + ((int32_t)TFE_tone_off[op] << 5), &oct, &fr);
      tfm_chip_write(0, hi_r[op], (uint8_t)((oct << 3) | (fr >> 8)));
      tfm_chip_write(0, lo_r[op], (uint8_t)(fr & 0xFFu));
    }
  }
}

static uint8_t tfe_cur_tempo(void) {
  uint8_t t = (TFE_il_cnt >= TFE_interleave) ? TFE_odd_spd : TFE_even_spd;
  return t ? t : 1u;
}

static void tfe_reset_state(void) {
  TFE_pos = 0;
  TFE_pat = tfe_positions()[0];
  TFE_line = 0;
  TFE_quirk = 0;
  if (TFE_v13) {
    TFE_even_spd = TFE_hdr[8];
    TFE_odd_spd = TFE_hdr[9];
    TFE_interleave = TFE_hdr[10];
  } else {
    TFE_even_spd = TFE_hdr[0] >> 4;
    TFE_odd_spd = TFE_hdr[0] & 15u;
    TFE_interleave = TFE_hdr[1];
  }
  if (!TFE_even_spd) TFE_even_spd = 6;
  if (!TFE_odd_spd) TFE_odd_spd = TFE_even_spd;
  if (!TFE_interleave) TFE_interleave = 1;
  TFE_il_cnt = 0;
  TFE_spec_mode = 0;
  memset(TFE_tone_off, 0, sizeof(TFE_tone_off));
  TFE_lp_active = 0;
  TFE_lp_jump = 0;
  memset(TFE_ch, 0, sizeof(TFE_ch));
  for (int c = 0; c < 6; c++) {
    TFE_ch[c].note = -1;
    TFE_ch[c].vol = 0xF8;
    TFE_ch[c].alg = 255;
    TFE_ch[c].por_tgt = -1;
    TFE_ch[c].retrig = TFE_ch[c].cut = TFE_ch[c].delay = -1;
  }
}

static uint32_t tfe_calc_total_frames(void) {
  uint32_t tot = 0;
  uint8_t es = TFE_even_spd, os = TFE_odd_spd, il = TFE_interleave, ic = 0;
  const uint8_t *pos_tbl = tfe_positions();
  const uint8_t *psz_tbl = tfe_pat_sizes();
  // Pre-scan which unique patterns contain any tempo command (code == 15) to avoid
  // millions of redundant uncached SDRAM reads on startup.
  uint8_t pat_seen[256];
  uint8_t pat_has_tmp[256];
  memset(pat_seen, 0, sizeof(pat_seen));
  memset(pat_has_tmp, 0, sizeof(pat_has_tmp));

  for (uint16_t p = 0; p < TFE_npos; p++) {
    uint8_t pat = pos_tbl[p];
    int rows = psz_tbl[pat];
    if (rows == 0) rows = 256;
    const uint8_t *pb = tfe_pat_base(pat);
    if (!pat_seen[pat]) {
      pat_seen[pat] = 1;
      int found = 0;
      if (TFE_v13) {
        for (int c = 0; c < 6 && !found; c++) {
          const uint8_t *cb = pb + (uint32_t)c * 2816u + 768u;
          for (int e = 0; e < 4 && !found; e++) {
            const uint8_t *eb = cb + (uint32_t)e * 512u;
            for (int r = 0; r < rows; r++) {
              if (eb[r] == 15u) { found = 1; break; }
            }
          }
        }
      } else {
        for (int c = 0; c < 6 && !found; c++) {
          const uint8_t *eb = pb + (uint32_t)c * 1280u + 768u;
          for (int r = 0; r < rows; r++) {
            if (eb[r] == 15u) { found = 1; break; }
          }
        }
      }
      pat_has_tmp[pat] = (uint8_t)found;
    }

    if (!pat_has_tmp[pat]) {
      for (int r = 0; r < rows; r++) {
        uint8_t sp = (ic >= il) ? os : es;
        tot += sp ? sp : 1u;
        if (++ic >= (uint8_t)(2u * il)) ic = 0;
      }
    } else {
      for (int r = 0; r < rows; r++) {
        for (int c = 0; c < 6; c++) {
          if (TFE_v13) {
            const uint8_t *cb = pb + (uint32_t)c * 2816u + 768u;
            for (int e = 0; e < 4; e++) {
              if (cb[e * 512 + r] == 15u) {
                uint8_t par = cb[e * 512 + 256 + r];
                uint8_t px = par >> 4, py = par & 15u;
                if (px) { es = px; os = py ? py : px; }
                else if (py) { il = py; }
              }
            }
          } else {
            const uint8_t *cb = pb + (uint32_t)c * 1280u + 768u;
            if (cb[r] == 15u) {
              uint8_t par = cb[256 + r];
              uint8_t px = par >> 4, py = par & 15u;
              if (px) { es = px; os = py ? py : px; }
              else if (py) { il = py; }
            }
          }
        }
        uint8_t sp = (ic >= il) ? os : es;
        tot += sp ? sp : 1u;
        if (++ic >= (uint8_t)(2u * il)) ic = 0;
      }
    }
  }
  return tot;
}

static int tfe_init(const uint8_t *d, uint32_t sz, int is_v13) {
  uint8_t *unp = (uint8_t *)TFM_UNP_BASE;
  uint32_t sig_sz = is_v13 ? 8u : 0u;
  uint32_t tgt_sz = is_v13 ? TFM_V13_SIZE : TFM_V05_SIZE;
  if (tfe_decompress(d, sz, unp, sig_sz, tgt_sz) != 0) return -1;

  TFE_hdr = unp;
  TFE_v13 = is_v13;
  uint8_t pc = is_v13 ? unp[11] : unp[2];
  TFE_npos = pc ? (uint16_t)pc : 256u;
  TFE_loop_pos = is_v13 ? unp[12] : unp[3];
  if (TFE_loop_pos >= TFE_npos) TFE_loop_pos = 0;

  const char *author = (const char *)(unp + (is_v13 ? 19u : 10u));
  const char *title  = (const char *)(unp + (is_v13 ? 83u : 74u));
  tfm_set_title_author(title, 64, author, 64);

  tfe_reset_state();
  T_int_freq = 50;
  T_tot_frames = tfe_calc_total_frames();
  return 0;
}

static void tfe_tick(void) {
  static const int16_t VIB_TBL[32] = {
    0, 49, 97, 142, 181, 212, 236, 251, 256, 251, 236, 212, 181, 142, 97, 49,
    0,-49,-97,-142,-181,-212,-236,-251,-256,-251,-236,-212,-181,-142,-97,-49
  };

  if (TFE_pos >= TFE_npos) {
    T_active = 0;
    T_ended = 1;
    return;
  }

  uint8_t pend_keyon[6] = { 0, 0, 0, 0, 0, 0 };

  if (TFE_quirk == 0) {
    TFE_lp_jump = 0;
    // Reset per-line effects
    for (int c = 0; c < 6; c++) {
      TFE_ch[c].ts_en = 0;
      TFE_ch[c].vib_en = 0;
      TFE_ch[c].vs_en = 0;
      TFE_ch[c].por_en = 0;
      TFE_ch[c].retrig = TFE_ch[c].cut = TFE_ch[c].delay = -1;
    }

    for (int c = 0; c < 6; c++) {
      tfe_cell_t cell;
      tfe_read_cell(TFE_pat, TFE_line, c, &cell);
      tfe_ch_t *st = &TFE_ch[c];

      int8_t mult_ovr[4] = { -1, -1, -1, -1 };
      int drop_fx = 0, has_porta = 0, has_opmix = 0;

      // Pass 1: pre-note commands + tempo/loop
      for (int e = 0; e < 4; e++) {
        uint8_t code = cell.fx[e].code, par = cell.fx[e].param;
        uint8_t px = par >> 4, py = par & 15u;
        if (code == 3u || code == 5u) has_porta = 1;
        else if (code == 11u) {
          if (px) { if (px < 4) TFE_tone_off[px] = (int8_t)py; }
          else {
            uint8_t on = (uint8_t)(py != 0);
            if (on != TFE_spec_mode) {
              TFE_spec_mode = on;
              tfm_chip_write(0, 0x27u, on ? 0x40u : 0x00u);
            }
          }
        } else if (code == 14u) {
          switch (px) {
            case 0: case 1: case 2: case 3: mult_ovr[px] = (int8_t)py; break;
            case 5: has_opmix = 1; break;
            case 6:
              if (py == 0) {
                if (!TFE_lp_active || TFE_lp_line != TFE_line || TFE_lp_pos != TFE_pos) {
                  TFE_lp_active = 1; TFE_lp_pos = TFE_pos; TFE_lp_line = TFE_line; TFE_lp_cnt = 0;
                }
              } else if (TFE_lp_active && TFE_lp_cnt < py) {
                TFE_lp_cnt++;
                TFE_lp_jump = 1;
              }
              break;
            case 8:
              tfe_write_ch(c, 0xB4u, (py == 1u) ? 0x80u : (py == 2u) ? 0x40u : 0xC0u);
              break;
            case 9:  if (py) st->retrig = py; break;
            case 12: if (py) st->cut = py; break;
            case 13: if (py) st->delay = py; break;
            case 14: drop_fx = 1; break;
          }
        } else if (code == 15u) {
          if (px) { TFE_even_spd = px; TFE_odd_spd = py ? py : px; }
          else if (py) { TFE_interleave = py; }
        }
      }

      // Note / KeyOff / Instrument
      if (cell.note == 0xFEu) {
        tfe_key(c, 0);
      } else if (cell.note != 0xFFu) {
        int note = (int)cell.note - 12;
        if (note < 0) note = 0; else if (note > 95) note = 95;
        if (!has_porta) tfe_key(c, 0);
        uint8_t new_ins = cell.ins;
        if (!st->ins && !new_ins) new_ins = 1;
        if (drop_fx && st->ins && !new_ins) new_ins = st->ins;
        if ((new_ins && new_ins != st->ins) || drop_fx) {
          if (cell.vol) st->vol = (int32_t)cell.vol << 3;
          tfe_load_ins(c, new_ins ? new_ins : 1, mult_ovr);
          st->has_vol = 1;
        }
        if (has_porta) {
          st->por_en = 1;
          st->por_tgt = note << 5;
        } else {
          st->note = note << 5;
          st->arp_pos = 0; st->arp_add[0] = st->arp_add[1] = st->arp_add[2] = 0; st->arp_val = 0;
          st->vib_val = 0;
          st->has_tone = 1;
          if (st->delay < 0 && !has_opmix) pend_keyon[c] = 0x0Fu;
        }
      }
      if (cell.vol) {
        int32_t nv = (int32_t)cell.vol << 3;
        if (nv != st->vol) { st->vol = nv; st->has_vol = 1; }
      }

      // Pass 2: post-note effects
      for (int e = 0; e < 4; e++) {
        uint8_t code = cell.fx[e].code, par = cell.fx[e].param;
        uint8_t px = par >> 4, py = par & 15u;
        switch (code) {
          case 0: // Arpeggio
            if (par) {
              if (px == 0x0Fu && py == 0x0Fu) { st->arp_add[1] = st->arp_add[2] = 0; }
              else { st->arp_add[1] = px; st->arp_add[2] = py; }
            }
            break;
          case 1: st->ts_en = 1; if (par) st->ts_up = par; break;
          case 2: st->ts_en = 1; if (par) st->ts_dn = -(int32_t)par; break;
          case 3: st->por_en = 1; if (par) st->por_step = par; break;
          case 4:
            st->vib_en = 1;
            if (px) st->vib_spd = px;
            if (py) st->vib_dep = (int32_t)py * 2; // 1/16 halftone in Q5 = *2
            if (px || py) { st->vib_pos = 0; st->vib_val = 0; }
            break;
          case 5:
            st->por_en = 1;
            st->vs_en = 1; if (px) st->vs_up = px; if (py) st->vs_dn = -(int32_t)py;
            break;
          case 6:
            st->vib_en = 1;
            st->vs_en = 1; if (px) st->vs_up = px; if (py) st->vs_dn = -(int32_t)py;
            break;
          case 8: case 9:
            st->tl[code - 8] = par & 0x7Fu; st->has_vol = 1; break;
          case 10:
            st->vs_en = 1; if (px) st->vs_up = px; if (py) st->vs_dn = -(int32_t)py; break;
          case 12: case 13:
            st->tl[code - 12 + 2] = par & 0x7Fu; st->has_vol = 1; break;
          case 14:
            if (px < 4 && st->ins) {
              const uint8_t *raw = tfe_ins_data() + (uint32_t)(st->ins - 1u) * 42u;
              int8_t dt = (int8_t)raw[2 + px * 10 + 1];
              tfe_write_op(c, 0x30u, px, (uint8_t)((tfe_encode_dt(dt) << 4) | py));
            } else if (px == 5) {
              pend_keyon[c] = py;
            } else if (px == 15 && st->alg <= 7u) {
              tfe_write_ch(c, 0xB0u, (uint8_t)(st->alg | ((py & 7u) << 3)));
            }
            break;
        }
      }
    }
  }

  // Synthesize continuous effects for all 6 channels
  for (int c = 0; c < 6; c++) {
    tfe_ch_t *st = &TFE_ch[c];
    if (st->por_en && st->por_tgt >= 0 && st->note >= 0 && st->por_tgt != st->note && st->por_step > 0) {
      if (st->por_tgt > st->note) {
        st->note += st->por_step;
        if (st->note > st->por_tgt) st->note = st->por_tgt;
      } else {
        st->note -= st->por_step;
        if (st->note < st->por_tgt) st->note = st->por_tgt;
      }
      st->has_tone = 1;
    }
    if (st->vib_en) {
      int32_t nv = (VIB_TBL[st->vib_pos >> 1] * st->vib_dep) >> 8;
      st->vib_pos = (uint8_t)((st->vib_pos + st->vib_spd) & 0x3Fu);
      if (nv != st->vib_val) { st->vib_val = nv; st->has_tone = 1; }
    } else if (st->vib_val != 0) {
      st->vib_val = 0; st->vib_pos = 0; st->has_tone = 1;
    }
    if (st->ts_en && st->note >= 0) {
      int32_t prev = st->note;
      if (st->ts_up) { st->note += st->ts_up; if (st->note > 0xBFF) st->note = 0xBFF; }
      if (st->ts_dn) { st->note += st->ts_dn; if (st->note < 0) st->note = 0; }
      if (st->note != prev) st->has_tone = 1;
    }
    {
      uint8_t prev = st->arp_val;
      st->arp_val = st->arp_add[st->arp_pos];
      if (++st->arp_pos >= 3u) st->arp_pos = 0;
      if (st->arp_val != prev) st->has_tone = 1;
    }
    if (st->has_tone) { tfe_set_tone(c); st->has_tone = 0; }

    if (st->vs_en) {
      int32_t prev = st->vol;
      if (st->vs_up) { st->vol += st->vs_up; if (st->vol > 0xF8) st->vol = 0xF8; }
      if (st->vs_dn) { st->vol += st->vs_dn; if (st->vol < 0) st->vol = 0; }
      if (st->vol != prev) st->has_vol = 1;
    }
    if (st->has_vol) { tfe_set_level(c); st->has_vol = 0; }
    if (pend_keyon[c]) { tfe_key(c, pend_keyon[c]); }

    // Note retrig / cut / delay
    if (st->retrig > 0 && (TFE_quirk % (uint8_t)st->retrig) == 0) {
      tfe_key(c, 0); tfe_key(c, 0x0Fu);
    }
    if (st->cut >= 0 && TFE_quirk == (uint8_t)st->cut) {
      tfe_key(c, 0);
    }
    if (st->delay >= 0 && TFE_quirk == (uint8_t)st->delay) {
      tfe_key(c, 0); tfe_key(c, 0x0Fu);
    }
  }

  // Advance quirk / row / order
  TFE_quirk++;
  if (TFE_quirk >= tfe_cur_tempo()) {
    TFE_quirk = 0;
    if (TFE_lp_jump) {
      TFE_pos = TFE_lp_pos;
      TFE_pat = tfe_positions()[TFE_pos];
      TFE_line = TFE_lp_line;
    } else {
      TFE_line++;
      if (++TFE_il_cnt >= (uint8_t)(2u * TFE_interleave)) TFE_il_cnt = 0;
      uint8_t psz = tfe_pat_sizes()[TFE_pat];
      int lim = psz ? (int)psz : 256;
      if ((int)TFE_line >= lim) {
        TFE_line = 0;
        TFE_lp_active = 0;
        TFE_pos++;
        if (TFE_pos >= TFE_npos) {
          T_active = 0;
          T_ended = 1;
        } else {
          TFE_pat = tfe_positions()[TFE_pos];
        }
      }
    }
  }
}

// ============================================================================
// Common Public Engine Interface
// ============================================================================

void tfm_fpga_stop(void) {
  if (T_mtc_ay) { ay_engine_stop(); T_mtc_ay = 0; T_mtc_ay_chips = 0; }
  T_active = 0;
  T_ended = 0;
  T_paused = 0;
  T_kind = TFM_KIND_NONE;
  T_raw = NULL;
  T_raw_len = 0;
  TFE_hdr = NULL;
  T_ssg_used[0] = T_ssg_used[1] = 0;
  T_prev_l = T_prev_r = 0;
  T_last_l = T_last_r = T_peak_l = T_peak_r = 0;
}

static int tfm_fpga_start_mem(const uint8_t *raw, uint32_t size, uint32_t file_size, int prefill) {
  T_raw = raw;
  T_raw_len = size;
  T_file_size = file_size;

  // Initialize 2x YM2203 @ 3.5 MHz (OPN FM = 7.0 MHz OPN2 equiv, SSG = 1.75 MHz)
  vgm_ym2612_init(&T_fm, 7000000u);
  vgm_ay_init(&T_ssg[0], 1750000u);
  vgm_ay_init(&T_ssg[1], 1750000u);
  T_ssg_used[0] = T_ssg_used[1] = 0;

  int rc = -1;
  if (size >= 43u && memcmp(raw, "TFMcom", 6) == 0) {
    T_kind = TFM_KIND_TFC;
    rc = tfc_init(raw, size);
  } else if (size >= 8u && memcmp(raw, "TFMD", 4) == 0) {
    T_kind = TFM_KIND_TFD;
    rc = tfd_init(raw, size);
  } else if (size >= 64u && memcmp(raw, "TFMfmtV2", 8) == 0) {
    T_kind = TFM_KIND_TFE13;
    rc = tfe_init(raw, size, 1);
  } else if (size >= 64u) {
    T_kind = TFM_KIND_TFE05;
    rc = tfe_init(raw, size, 0);
  }

  if (rc != 0) {
    T_kind = TFM_KIND_NONE;
    tfm_set_err("TFM: unsupported/corrupt");
    return -1;
  }

  T_frame_smp = VGM_SR / (T_int_freq ? T_int_freq : 50u); // 480 @ 50Hz, 400 @ 60Hz
  T_tick_rem = 0;
  T_cur_frame = 0;
  memset(T_scope_ph, 0, sizeof(T_scope_ph));

  T_active = 1;
  T_ended = 0;
  T_paused = 0;
  info_begin();

  if (prefill) {
    for (int b = 0; b < 4 && T_active; b++) tfm_fpga_service();
  }
  return 0;
}

int tfm_fpga_start(const play_src_t *src, uint32_t size, play_progress_t progress) {
  tfm_fpga_stop();
  T_err[0] = 0;
  T_title[0] = 0;
  if (!src || size < 16u) { tfm_set_err("TFM: file too small"); return -1; }
  if (size > TFM_RAW_MAX) { tfm_set_err("TFM: over 2 MB"); return -1; }

  uint32_t t0 = R_US;
  while (!(R_SDRAM & 1)) {
    if ((uint32_t)(R_US - t0) > 200000u) { tfm_set_err("TFM: SDRAM not ready"); return -1; }
  }

  const uint8_t *raw = NULL;
  if (src->f) {
    uint8_t *dst = (uint8_t *)SDRAM_BASE;
    uint32_t off = 0;
    while (off < size) {
      uint32_t n = size - off;
      if (n > 4096u) n = 4096u;
      UINT got = 0;
      if (src_read((play_src_t *)src, off, dst + off, n, &got) != 0 || got == 0) {
        tfm_set_err("TFM: read error");
        return -1;
      }
      off += got;
      if (progress && ((off >> 15) != ((off - got) >> 15) || off == size)) progress(off, size);
    }
    raw = dst;
  } else {
    raw = src->mem;
  }
  return tfm_fpga_start_mem(raw, size, size, 1);
}

static void tfm_sync_mtc_ay(int all) {
  for (int c = 0; c < (int)T_mtc_ay_chips; c++) {
    uint16_t mask = all ? 0x3FFFu : ayp_written(c);
    const uint8_t *r = ayp_regs(c);
    for (int i = 0; i < 14; i++) {
      if (mask & (1u << i)) vgm_ay_write(&T_ssg[c], (uint8_t)i, r[i]);
    }
    ayp_clear_written(c);
  }
}

int tfm_fpga_start_mtc(const uint8_t *fm_buf, uint32_t fm_len,
                       int ay_fmt0, const uint8_t *ay_d0, uint32_t ay_sz0,
                       int ay_fmt1, const uint8_t *ay_d1, uint32_t ay_sz1,
                       uint32_t file_size, const char *title_ovr) {
  tfm_fpga_stop();
  T_err[0] = 0;
  T_title[0] = 0;
  if (tfm_fpga_start_mem(fm_buf, fm_len, file_size, 0) != 0) return -1;
  if (title_ovr && title_ovr[0]) {
    tfm_copy_clean(T_title, (int)sizeof(T_title), title_ovr, 63);
  }
  if (ay_d0 && ay_sz0 >= 16u && ay_fmt0 >= 0) {
    if (ay_engine_start_pair(ay_fmt0, ay_d0, ay_sz0, ay_fmt1, ay_d1, ay_sz1) == 0) {
      T_mtc_ay = 1;
      T_mtc_ay_chips = (uint8_t)(ay_engine_channels() > 3 ? 2 : 1);
      vgm_ay_init(&T_ssg[0], 1773400u);
      vgm_ay_init(&T_ssg[1], 1773400u);
      T_ssg_used[0] = 1;
      T_ssg_used[1] = (uint8_t)(T_mtc_ay_chips > 1);
    }
  }
  for (int b = 0; b < 4 && T_active; b++) tfm_fpga_service();
  return 0;
}

void tfm_fpga_service(void) {
  if (!T_active || T_paused) return;
  int free = audio_free();
  if (free < 256) return;

  int rem = (free > 4096) ? 512 : 256;
  int max_f = (free - 16) >> 1;
  if (rem > max_f) rem = max_f;
  if (rem <= 0) return;

  int vol = T_vol;
  int16_t pl = T_prev_l, pr = T_prev_r;
  int32_t pk_l = T_peak_l, pk_r = T_peak_r;
  int16_t last_l = (int16_t)T_last_l, last_r = (int16_t)T_last_r;
  int total_out = 0;
  int32_t bl[TFM_BLK], br[TFM_BLK];

  while (rem > 0 && T_active) {
    if (T_tick_rem == 0) {
      if (T_kind == TFM_KIND_TFC)      tfc_tick();
      else if (T_kind == TFM_KIND_TFD) tfd_tick();
      else                             tfe_tick();
      if (!T_active) break;
      if (T_mtc_ay) {
        ay_engine_tick();
        tfm_sync_mtc_ay(T_cur_frame == 0 ? 1 : 0);
      }
      T_cur_frame++;
      T_tick_rem = T_frame_smp;
    }

    int n = rem < TFM_BLK ? rem : TFM_BLK;
    if ((uint32_t)n > T_tick_rem) n = (int)T_tick_rem;

    for (int i = 0; i < n; i++) { bl[i] = 0; br[i] = 0; }
    vgm_ym2612_render(&T_fm, bl, br, n);
    if (T_mtc_ay) {
      int32_t al[TFM_BLK], ar[TFM_BLK];
      for (int i = 0; i < n; i++) { al[i] = 0; ar[i] = 0; }
      if (T_ssg_used[0]) vgm_ay_render(&T_ssg[0], al, ar, n);
      if (T_ssg_used[1]) vgm_ay_render(&T_ssg[1], al, ar, n);
      for (int i = 0; i < n; i++) { bl[i] += al[i] >> 1; br[i] += ar[i] >> 1; }
    } else {
      if (T_ssg_used[0]) vgm_ay_render(&T_ssg[0], bl, br, n);
      if (T_ssg_used[1]) vgm_ay_render(&T_ssg[1], bl, br, n);
    }

    for (int i = 0; i < n; i++) {
      int32_t sl = (bl[i] * vol) >> 6;
      int32_t sr = (br[i] * vol) >> 6;
      if (sl > 32767) sl = 32767; else if (sl < -32768) sl = -32768;
      if (sr > 32767) sr = 32767; else if (sr < -32768) sr = -32768;
      int16_t cl = (int16_t)sl, cr = (int16_t)sr;
      int16_t ml = (int16_t)(((int32_t)pl + cl) >> 1);
      int16_t mr = (int16_t)(((int32_t)pr + cr) >> 1);
      pl = cl; pr = cr;
      MMIO(0x70) = ((uint32_t)(uint16_t)ml << 16) | (uint32_t)(uint16_t)mr;
      MMIO(0x70) = ((uint32_t)(uint16_t)cl << 16) | (uint32_t)(uint16_t)cr;
      int32_t al = cl < 0 ? -cl : cl;
      int32_t ar = cr < 0 ? -cr : cr;
      if (al > pk_l) pk_l = al;
      if (ar > pk_r) pk_r = ar;
      last_l = cl; last_r = cr;
    }

    T_tick_rem -= (uint32_t)n;
    rem -= n;
    total_out += n << 1;
  }

  T_prev_l = pl; T_prev_r = pr;
  T_peak_l = pk_l; T_peak_r = pk_r;
  T_last_l = last_l; T_last_r = last_r;
  if (total_out > 0) {
    audio_note_written(total_out);
    info_audio((int16_t)(pk_l > 32767 ? 32767 : pk_l), (int16_t)(pk_r > 32767 ? 32767 : pk_r));
  }
}

int tfm_fpga_active(void) { return T_active; }
int tfm_fpga_finished(void) { return T_ended; }
const char *tfm_fpga_error(void) { return T_err; }
const char *tfm_fpga_title(void) { return T_title; }

int tfm_fpga_position(uint32_t *cur, uint32_t *total) {
  if (!T_active) return 0;
  uint32_t hz = T_int_freq ? T_int_freq : 50u;
  if (cur) *cur = T_cur_frame / hz;
  if (total) *total = T_tot_frames / hz;
  return 2;
}

static int tfm_num_ch(void) {
  int n = 6;
  if (T_ssg_used[0]) n += 3;
  if (T_ssg_used[1]) n += 3;
  return n;
}

void tfm_fpga_info(fmt_info_t *o) {
  o->channels = tfm_num_ch();
  o->size = T_file_size;
  if (T_kind == TFM_KIND_TFE05 || T_kind == TFM_KIND_TFE13) {
    o->samples = 32;
    o->order = (int)TFE_pos;
    o->pattern = (int)TFE_pat;
    o->row = (int)TFE_line;
    o->song_len = (int)TFE_npos;
    o->speed = (int)tfe_cur_tempo();
    o->bpm = 125;
  } else {
    o->samples = 2;
    o->order = (int)((T_cur_frame >> 6) > 255u ? 255u : (T_cur_frame >> 6));
    o->pattern = (int)((T_cur_frame >> 6) & 0xFFu);
    o->row = (int)(T_cur_frame & 63u);
    o->song_len = (int)(((T_tot_frames + 63u) >> 6) > 255u ? 255u : ((T_tot_frames + 63u) >> 6));
    o->speed = 1;
    o->bpm = (int)T_int_freq;
  }
}

static uint8_t tfm_ch_vu(int ch) {
  if (ch < 6) return T_fm.ch[ch].vu;
  int idx = ch - 6;
  if (T_ssg_used[0]) {
    if (idx < 3) return T_ssg[0].vu[idx];
    idx -= 3;
  }
  if (T_ssg_used[1] && idx < 3) return T_ssg[1].vu[idx];
  return 0;
}

void tfm_fpga_audio(fmt_audio_t *o) {
  info_channel_reset();
  memset(o->vu, 0, sizeof(o->vu));
  int nch = tfm_num_ch();
  for (int i = 0; i < nch && i < FMT_CHANNELS; i++) {
    uint8_t v = tfm_ch_vu(i);
    o->vu[i] = v;
    info_channel(i, v);
  }
  o->level_l = T_last_l;
  o->level_r = T_last_r;
  o->peak_l = T_peak_l;
  o->peak_r = T_peak_r;
  o->volume = T_vol;
  o->paused = T_paused;
  T_peak_l = T_peak_r = 0;
}

int tfm_fpga_get_volume(void) { return T_vol; }
int tfm_fpga_set_volume(int v) {
  if (v < 0) v = 0; else if (v > 64) v = 64;
  T_vol = v;
  return T_vol;
}
int tfm_fpga_pause(int on) {
  if (on < 0) T_paused = !T_paused; else T_paused = on ? 1 : 0;
  if (T_paused) { T_prev_l = T_prev_r = 0; }
  return T_paused;
}

int tfm_fpga_pattern_dump(fmt_pat_cell_t *dst, int max_rows, int ch_off, int max_ch) {
  if (!T_active || !TFE_hdr || (T_kind != TFM_KIND_TFE05 && T_kind != TFM_KIND_TFE13)) return 0;
  if (!dst || max_rows <= 0 || max_ch <= 0) return 0;
  uint8_t psz = tfe_pat_sizes()[TFE_pat];
  int rows = psz ? (int)psz : 256;
  if (rows > max_rows) rows = max_rows;
  memset(dst, 0, (size_t)rows * (size_t)max_ch * sizeof(fmt_pat_cell_t));
  for (int r = 0; r < rows; r++) {
    for (int j = 0; j < max_ch; j++) {
      int c = ch_off + j;
      if (c < 0 || c >= 6) continue;
      tfe_cell_t cell;
      tfe_read_cell(TFE_pat, r, c, &cell);
      fmt_pat_cell_t *out = &dst[r * max_ch + j];
      if (cell.note == 0xFEu) out->note = 254u;
      else if (cell.note != 0xFFu && cell.note >= 12u) {
        int n = (int)(cell.note - 12u) + 1;
        out->note = (uint8_t)(n <= 120 ? n : 120);
      }
      if (cell.ins && cell.ins <= 99) out->ins = cell.ins;
      if (cell.vol) out->vol = (uint8_t)(cell.vol * 2 + 1);
      for (int e = 0; e < 4; e++) {
        uint8_t cd = cell.fx[e].code, pr = cell.fx[e].param;
        if (cd != 7u && !(cd == 0u && pr == 0u)) {
          out->eff = (uint8_t)(cd < 10u ? ('0' + cd) : ('A' + (cd - 10u)));
          out->par = pr;
          break;
        }
      }
    }
  }
  return rows;
}

int tfm_fpga_inst_name(int idx1, char *dst, int cap) {
  if (!dst || cap <= 0 || idx1 < 1) return 0;
  if ((T_kind == TFM_KIND_TFE05 || T_kind == TFM_KIND_TFE13) && TFE_hdr && idx1 <= 255) {
    const char *nm = (const char *)(tfe_ins_names() + (uint32_t)(idx1 - 1) * 16u);
    tfm_copy_clean(dst, cap, nm, 16);
    if (dst[0]) return (int)strlen(dst);
  }
  static const char *const fb[2] = { "YM2203 OPN 4-Op FM", "YM2203 SSG (AY-3-8910)" };
  const char *s = (idx1 == 2) ? fb[1] : fb[0];
  int i = 0;
  for (; s[i] && i < cap - 1; i++) dst[i] = s[i];
  dst[i] = 0;
  return i;
}

int tfm_fpga_chan_state(fmt_chan_state_t *out, int max_ch) {
  if (!T_active) return 0;
  int nch = tfm_num_ch();
  int n = nch < max_ch ? nch : max_ch;
  for (int i = 0; i < n; i++) {
    uint8_t vu = tfm_ch_vu(i);
    uint8_t pan = 128;
    uint8_t ins = 1;
    if (i < 6) {
      uint8_t p = T_fm.ch[i].pan;
      pan = (p == 0x80u) ? 24 : (p == 0x40u) ? 232 : 128;
      if ((T_kind == TFM_KIND_TFE05 || T_kind == TFM_KIND_TFE13) && TFE_ch[i].ins)
        ins = TFE_ch[i].ins;
    } else {
      static const uint8_t sp[3] = { 48, 128, 208 };
      pan = sp[(i - 6) % 3];
      ins = 2;
    }
    out[i].active = (uint8_t)(vu > 4);
    out[i].pan = pan;
    out[i].vol = (uint8_t)(vu >> 2);
    out[i].ins = ins;
    out[i].fx_kind = FMT_FX_NONE;
    out[i].eff = 0;
    out[i].par = 0;
    out[i].pad = 0;
  }
  return n;
}

int tfm_fpga_chan_scope(int ch, int16_t *dst, int n) {
  int nch = tfm_num_ch();
  if (!T_active || T_paused || ch < 0 || ch >= nch || !dst || n <= 0) return 0;
  uint8_t vu = tfm_ch_vu(ch);
  if (vu <= 4) return 0;
  uint32_t ph = T_scope_ph[ch];
  uint32_t step = 0x05000000u + (uint32_t)ch * 0x00800000u;
  int16_t amp = (int16_t)((int32_t)vu * 96);
  for (int i = 0; i < n; i++) {
    ph += step;
    int32_t t = (int32_t)(ph >> 16) - 32768;
    if (t < 0) t = -t;
    dst[i] = (int16_t)(((t - 16384) * amp) >> 14);
  }
  T_scope_ph[ch] = ph;
  return n;
}
