// S98 v1 / v2 / v3 Sound Log Backend (PC-88 / PC-98 / X1 / X68000 / MSX / Arcade)
// Supports YM2149/AY-3-8910, YM2203 (OPN), YM2612 (OPN2), YM2608 (OPNA + rhythm),
// YM2151 (OPM 8-ch mapped to 4-op FM), YM2413 (OPLL), YM3526/YM3812/YMF262 (OPL/2/3),
// SN76489, K051649 (SCC), and SAA1099.
// Zero extra BSS: all chip states live in shared con_ram[65536].
#include <string.h>
#include <stdint.h>
#include "con_fpga.h"
#include "vgm_chips.h"
#include "opl3/fast_opl.h"
#include "saa1099.h"

#define S98_MAX_DEV 8

enum {
  S98_DEV_NONE   = 0,
  S98_DEV_YM2149 = 1,
  S98_DEV_YM2203 = 2,
  S98_DEV_YM2612 = 3,
  S98_DEV_YM2608 = 4,
  S98_DEV_YM2151 = 5,
  S98_DEV_YM2413 = 6,
  S98_DEV_YM3526 = 7,
  S98_DEV_YM3812 = 8,
  S98_DEV_YMF262 = 9,
  S98_DEV_AY8910 = 15,
  S98_DEV_SN76489= 16,
  S98_DEV_SCC    = 17,
  S98_DEV_SAA1099= 18
};

// Lightweight integer YM2608 OPNA 6-channel rhythm synthesizer (BD/SD/TOP/HH/TOM/RIM)
typedef struct {
  uint8_t  tl;         // reg 0x11: total level (0..63)
  uint8_t  ch_ctrl[6]; // reg 0x18..0x1D: bit7=L, bit6=R, bits4:0=IL (0..31)
  int32_t  env[6];     // Q12 decay envelope
  uint32_t ph[6];      // oscillator phase
  uint32_t lfsr;       // noise generator
  uint8_t  vu;
} s98_opna_rhy_t;

typedef struct {
  uint8_t  type;
  uint32_t clock;
  uint8_t  slot;       // primary chip pool index
  uint8_t  ssg_slot;   // secondary AY pool index (for OPN / OPNA)
  uint8_t  slot2;      // secondary FM pool index (for OPM ch 6..7)
  uint8_t  opm_kc[8];
  uint8_t  opm_kf[8];
} s98_dev_t;

typedef struct {
  const uint8_t *raw;
  uint32_t size;
  uint32_t dump_off;
  uint32_t loop_off;
  uint32_t pos;
  uint32_t spt_q16;    // samples per sync tick in Q16 at CON_SR (24 kHz)
  uint32_t samp_acc;   // fractional Q16 sample accumulator
  int32_t  wait_samps;
  uint32_t total_samps;
  uint32_t max_samps;  // safety cap (~180 s) for looping tracks
  uint8_t  loops_done;
  uint8_t  active;
  uint8_t  n_dev;
  uint8_t  n_ch;
  s98_dev_t dev[S98_MAX_DEV];

  // Chip pools (all inside con_ram[65536]!)
  uint8_t        n_opn, n_ay, n_opl, n_sn, n_scc, n_saa, has_rhy;
  uint8_t        opl_is_opll;
  vgm_ym2612_t   opn[2];
  vgm_ay_t       ay[2];
  fast_opl_t     opl;
  vgm_opll_map_t opll;
  vgm_sn_t       sn;
  vgm_scc_t      scc;
  saa1099_t      saa;
  s98_opna_rhy_t rhy;
  int32_t        dc_pl, dc_pr, dc_hl, dc_hr;
} s98_state_t;

static s98_state_t *S;

static uint32_t s98_le32(const uint8_t *p) {
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

// ---- YM2608 OPNA 6-channel rhythm synth (crisp percussive integer synthesis) ----
static void s98_rhy_init(s98_opna_rhy_t *r) {
  memset(r, 0, sizeof(*r));
  r->lfsr = 0x1ACE1u;
  r->tl = 0x30;
  for (int i = 0; i < 6; i++) r->ch_ctrl[i] = 0xDF;
}

static void s98_rhy_write(s98_opna_rhy_t *r, uint8_t reg, uint8_t val) {
  if (reg == 0x10u) {
    if (val & 0x80u) { // Dump (key off)
      for (int i = 0; i < 6; i++) if (val & (1u << i)) r->env[i] = 0;
    } else {           // Key on
      for (int i = 0; i < 6; i++) if (val & (1u << i)) { r->env[i] = 4096; r->ph[i] = 0; }
    }
  } else if (reg == 0x11u) {
    r->tl = val & 0x3Fu;
  } else if (reg >= 0x18u && reg <= 0x1Du) {
    r->ch_ctrl[reg - 0x18u] = val;
  }
}

static void s98_rhy_render(s98_opna_rhy_t *r, int32_t *bl, int32_t *br, int n) {
  static const int32_t dec_mul[6] = { 4082, 4076, 4090, 4050, 4078, 4035 };
  int active = 0;
  for (int c = 0; c < 6; c++) if (r->env[c] > 8) active = 1;
  if (!active) { r->vu = 0; return; }
  int32_t peak = 0;
  int32_t tl_gain = (int32_t)r->tl; // 0..63
  for (int i = 0; i < n; i++) {
    uint32_t l = r->lfsr;
    l = (l >> 1) ^ ((l & 1u) ? 0xB400u : 0u);
    r->lfsr = l;
    int32_t nz = (l & 1u) ? 1 : -1;
    int32_t sl = 0, sr = 0;
    for (int c = 0; c < 6; c++) {
      int32_t e = r->env[c];
      if (e <= 8) continue;
      int32_t s = 0;
      if (c == 0) { // BD: pitch-dropping sine-like triangle
        uint32_t step = 0x00800000u + (uint32_t)(e * 12000);
        r->ph[0] += step;
        int32_t t = (int32_t)(r->ph[0] >> 24);
        s = (t < 128 ? (t - 64) : (192 - t)) * 2;
      } else if (c == 1) { // SD: snare body + bright noise
        r->ph[1] += 0x03600000u;
        int32_t body = (r->ph[1] & 0x80000000u) ? 48 : -48;
        s = body + nz * 96;
      } else if (c == 2) { // TOP: metallic cymbal
        r->ph[2] += 0x19000000u;
        s = ((r->ph[2] & 0x80000000u) ? nz : -nz) * 64;
      } else if (c == 3) { // HH: crisp closed hi-hat
        s = nz * 72;
      } else if (c == 4) { // TOM: pitched tom
        r->ph[4] += 0x01C00000u + (uint32_t)(e * 4000);
        s = (r->ph[4] & 0x80000000u) ? 88 : -88;
      } else {             // RIM: short sharp click
        r->ph[5] += 0x0B000000u;
        s = ((r->ph[5] & 0x80000000u) ? 80 : -80) + nz * 32;
      }
      uint8_t cc = r->ch_ctrl[c];
      int32_t il = (int32_t)(cc & 0x1Fu);
      int32_t out = (s * e * il * tl_gain) >> 18;
      if (cc & 0x80u) sl += out;
      if (cc & 0x40u) sr += out;
      int32_t ao = out < 0 ? -out : out;
      if (ao > peak) peak = ao;
      r->env[c] = (e * dec_mul[c]) >> 12;
    }
    bl[i] += sl;
    br[i] += sr;
  }
  int32_t v = peak >> 5;
  r->vu = (uint8_t)(v > 255 ? 255 : v);
}

// ---- YM2151 (OPM) -> 4-op FM bridge (maps OPM 8 ch onto 2x vgm_ym2612_t) ----
// OPM KC low nibble maps 12 semitones: 0=C#, 1=D, 2=D#, 4=E, 5=F, 6=F#, 8=G, 9=G#, 10=A, 12=A#, 13=B, 14=C(+1)
static void s98_opm_update_pitch(s98_dev_t *d, int ch) {
  static const int8_t kc_note[16] = { 1, 2, 3, 3, 4, 5, 6, 6, 7, 8, 9, 9, 10, 11, 12, 12 };
  // OPN F-number table for C..B at 7.67 MHz reference (OPM at 3.58 MHz * 2 = 7.16 MHz)
  static const uint16_t fnum_semi[13] = {
    644, 682, 723, 766, 811, 860, 911, 965, 1022, 1083, 1148, 1216, 1288
  };
  uint8_t kc = d->opm_kc[ch];
  int oct = (kc >> 4) & 7;
  int semi = kc_note[kc & 15];
  if (semi == 12) { semi = 0; oct++; }
  if (oct > 7) oct = 7;
  int32_t fn0 = fnum_semi[semi];
  int32_t fn1 = fnum_semi[semi + 1];
  int32_t kf  = (d->opm_kf[ch] >> 2) & 63;
  uint16_t fnum = (uint16_t)(fn0 + (((fn1 - fn0) * kf) >> 6));
  if (fnum > 2047u) fnum = 2047u;

  vgm_ym2612_t *y = (ch < 6) ? &S->opn[d->slot] : &S->opn[d->slot2];
  int lch = (ch < 6) ? ch : (ch - 6);
  int port = (lch >= 3) ? 1 : 0;
  int c3   = lch % 3;
  vgm_ym2612_write(y, port, (uint8_t)(0xA4u + c3), (uint8_t)((oct << 3) | ((fnum >> 8) & 7u)));
  vgm_ym2612_write(y, port, (uint8_t)(0xA0u + c3), (uint8_t)(fnum & 0xFFu));
}

static void s98_opm_write(s98_dev_t *d, uint8_t reg, uint8_t val) {
  if (reg == 0x08u) { // Key On/Off
    int ch = val & 7;
    uint8_t slots = (val >> 3) & 0x0Fu;
    vgm_ym2612_t *y = (ch < 6) ? &S->opn[d->slot] : &S->opn[d->slot2];
    int lch = (ch < 6) ? ch : (ch - 6);
    uint8_t opn_ch = (uint8_t)((lch >= 3) ? (4 + (lch - 3)) : lch);
    vgm_ym2612_write(y, 0, 0x28u, (uint8_t)((slots << 4) | opn_ch));
    return;
  }
  if (reg >= 0x20u && reg < 0x28u) { // RL / FB / CON
    int ch = reg & 7;
    vgm_ym2612_t *y = (ch < 6) ? &S->opn[d->slot] : &S->opn[d->slot2];
    int lch = (ch < 6) ? ch : (ch - 6);
    int port = (lch >= 3) ? 1 : 0;
    int c3   = lch % 3;
    vgm_ym2612_write(y, port, (uint8_t)(0xB0u + c3), val & 0x3Fu);
    // OPM RL: bit7=R, bit6=L; OPN pan: bit7=L, bit6=R
    uint8_t pan = (uint8_t)(((val & 0x40u) ? 0x80u : 0u) | ((val & 0x80u) ? 0x40u : 0u));
    if (!pan) pan = 0xC0u;
    vgm_ym2612_write(y, port, (uint8_t)(0xB4u + c3), pan);
    return;
  }
  if (reg >= 0x28u && reg < 0x30u) { // KC
    int ch = reg & 7;
    d->opm_kc[ch] = val;
    s98_opm_update_pitch(d, ch);
    return;
  }
  if (reg >= 0x30u && reg < 0x38u) { // KF
    int ch = reg & 7;
    d->opm_kf[ch] = val;
    s98_opm_update_pitch(d, ch);
    return;
  }
  if (reg >= 0x40u) {
    int ch = reg & 7;
    // OPM operator index: bits 4:3 -> 0=M1, 1=M2, 2=C1, 3=C2 (matches OPN slot order 0,2,1,3!)
    static const uint8_t opm_to_opn_op[4] = { 0, 2, 1, 3 };
    int op = opm_to_opn_op[(reg >> 3) & 3];
    vgm_ym2612_t *y = (ch < 6) ? &S->opn[d->slot] : &S->opn[d->slot2];
    int lch = (ch < 6) ? ch : (ch - 6);
    int port = (lch >= 3) ? 1 : 0;
    int c3   = lch % 3;
    uint8_t base = 0;
    uint8_t grp = reg & 0xE0u;
    if      (grp == 0x40u) base = 0x30u; // DT1 / MUL
    else if (grp == 0x60u) base = 0x40u; // TL
    else if (grp == 0x80u) base = 0x50u; // KS / AR
    else if (grp == 0xA0u) base = 0x60u; // AM / D1R
    else if (grp == 0xC0u) base = 0x70u; // DT2 / D2R
    else if (grp == 0xE0u) base = 0x80u; // D1L / RR
    if (base) vgm_ym2612_write(y, port, (uint8_t)(base + (op << 2) + c3), val);
  }
}

static void s98_dev_write(uint8_t dev_idx, uint8_t port, uint8_t reg, uint8_t val) {
  if (dev_idx >= S->n_dev) return;
  s98_dev_t *d = &S->dev[dev_idx];
  switch (d->type) {
    case S98_DEV_YM2149:
    case S98_DEV_AY8910:
      if (d->slot < S->n_ay) vgm_ay_write(&S->ay[d->slot], reg & 0x0Fu, val);
      break;
    case S98_DEV_YM2203:
      if (port == 0 && reg < 0x10u) {
        if (d->ssg_slot < S->n_ay) vgm_ay_write(&S->ay[d->ssg_slot], reg, val);
      } else if (port == 0 && d->slot < S->n_opn) {
        if (reg >= 0xB4u && reg <= 0xB6u) val |= 0xC0u;
        vgm_ym2612_write(&S->opn[d->slot], 0, reg, val);
      }
      break;
    case S98_DEV_YM2612:
      if (d->slot < S->n_opn) {
        if (port == 0 && reg == 0x2Au) vgm_ym2612_dac(&S->opn[d->slot], val);
        else vgm_ym2612_write(&S->opn[d->slot], port, reg, val);
      }
      break;
    case S98_DEV_YM2608:
      if (port == 0 && reg < 0x10u) {
        if (d->ssg_slot < S->n_ay) vgm_ay_write(&S->ay[d->ssg_slot], reg, val);
      } else if (port == 0 && reg >= 0x10u && reg < 0x20u) {
        if (S->has_rhy) s98_rhy_write(&S->rhy, reg, val);
      } else if (d->slot < S->n_opn) {
        vgm_ym2612_write(&S->opn[d->slot], port, reg, val);
      }
      break;
    case S98_DEV_YM2151:
      if (port == 0 && d->slot < S->n_opn) s98_opm_write(d, reg, val);
      break;
    case S98_DEV_YM2413:
      if (S->n_opl && S->opl_is_opll) vgm_opll_write(&S->opll, &S->opl, reg, val);
      break;
    case S98_DEV_YM3526:
    case S98_DEV_YM3812:
    case S98_DEV_YMF262:
      if (S->n_opl && !S->opl_is_opll) fast_opl_write(&S->opl, (uint16_t)((port ? 0x100u : 0u) | reg), val);
      break;
    case S98_DEV_SN76489:
      if (S->n_sn) vgm_sn_write(&S->sn, val);
      break;
    case S98_DEV_SCC:
      if (S->n_scc) vgm_scc_write(&S->scc, port, reg, val);
      break;
    case S98_DEV_SAA1099:
      if (S->n_saa) saa1099_write(&S->saa, reg, val);
      break;
    default:
      break;
  }
}

static void s98_parse_tag(const uint8_t *raw, uint32_t size, uint32_t off, char *title, int cap) {
  title[0] = 0;
  if (!off || off >= size || cap < 4) return;
  if (off + 5u <= size && memcmp(raw + off, "[S98]", 5) == 0) {
    char t_title[48] = {0}, t_artist[32] = {0}, t_game[32] = {0};
    uint32_t p = off + 5u;
    // Optional UTF-8 BOM
    if (p + 3u <= size && raw[p] == 0xEFu && raw[p + 1] == 0xBBu && raw[p + 2] == 0xBFu) p += 3u;
    while (p < size && raw[p] != 0) {
      while (p < size && (raw[p] == '\r' || raw[p] == '\n' || raw[p] == ' ')) p++;
      if (p >= size || raw[p] == 0) break;
      uint32_t ks = p;
      while (p < size && raw[p] != '=' && raw[p] != '\n' && raw[p] != '\r' && raw[p] != 0) p++;
      uint32_t ke = p;
      if (p < size && raw[p] == '=') p++;
      uint32_t vs = p;
      while (p < size && raw[p] != '\n' && raw[p] != '\r' && raw[p] != 0) p++;
      uint32_t ve = p;
      uint32_t klen = ke - ks;
      char *dst = NULL; int dcap = 0;
      if (klen == 5 && memcmp(raw + ks, "title", 5) == 0) { dst = t_title; dcap = (int)sizeof(t_title); }
      else if (klen == 6 && memcmp(raw + ks, "artist", 6) == 0) { dst = t_artist; dcap = (int)sizeof(t_artist); }
      else if (klen == 4 && memcmp(raw + ks, "game", 4) == 0) { dst = t_game; dcap = (int)sizeof(t_game); }
      if (dst) {
        int o = 0;
        for (uint32_t i = vs; i < ve && o < dcap - 1; i++) {
          uint8_t c = raw[i];
          if (c >= 0x20u && c < 0x7Fu) dst[o++] = (char)c;
        }
        dst[o] = 0;
      }
    }
    const char *p1 = t_artist[0] ? t_artist : t_game;
    int o = 0;
    if (p1[0]) {
      for (int i = 0; p1[i] && o < cap - 1; i++) title[o++] = p1[i];
      if (t_title[0] && o + 3 < cap) { title[o++] = ' '; title[o++] = '-'; title[o++] = ' '; }
    }
    for (int i = 0; t_title[i] && o < cap - 1; i++) title[o++] = t_title[i];
    title[o] = 0;
  } else {
    int o = 0;
    for (uint32_t i = off; i < size && raw[i] && o < cap - 1; i++) {
      uint8_t c = raw[i];
      if (c >= 0x20u && c < 0x7Fu) title[o++] = (char)c;
    }
    title[o] = 0;
  }
}

static int s98_start(const uint8_t *raw, uint32_t size, char *title, int title_cap, char *err, int err_cap) {
  (void)err_cap;
  if (!raw || size < 0x20u || memcmp(raw, "S98", 3) != 0) { strcpy(err, "S98: bad header"); return -1; }
  uint8_t ver = raw[3];
  if (ver != '1' && ver != '2' && ver != '3') { strcpy(err, "S98: unsupported version"); return -1; }
  uint32_t comp = s98_le32(raw + 0x0Cu);
  if (ver != '3' && comp != 0u) { strcpy(err, "S98: compressed v2 unsupported"); return -1; }

  S = (s98_state_t *)(void *)con_ram;
  memset(S, 0, sizeof(*S));
  S->raw = raw;
  S->size = size;

  uint32_t t1 = s98_le32(raw + 0x04u); if (!t1) t1 = 10u;
  uint32_t t2 = s98_le32(raw + 0x08u); if (!t2) t2 = 1000u;
  uint64_t spt = (((uint64_t)CON_SR * (uint64_t)t1) << 16) / (uint64_t)t2;
  if (spt < 65536u) spt = 65536u;
  S->spt_q16 = (uint32_t)spt;

  uint32_t tag_off  = s98_le32(raw + 0x10u);
  uint32_t dump_off = s98_le32(raw + 0x14u);
  uint32_t loop_off = s98_le32(raw + 0x18u);
  if (dump_off < 0x20u || dump_off >= size) { strcpy(err, "S98: bad dump offset"); return -1; }
  S->dump_off = dump_off;
  S->loop_off = (loop_off >= dump_off && loop_off < size) ? loop_off : 0u;
  S->pos = dump_off;

  uint32_t dev_cnt = (ver == '3') ? s98_le32(raw + 0x1Cu) : 0u;
  if (dev_cnt == 0u) {
    // S98 v1/v2 or v3 default: single YM2608 (OPNA) @ 7,987,200 Hz
    S->n_dev = 1;
    S->dev[0].type = S98_DEV_YM2608;
    S->dev[0].clock = 7987200u;
  } else {
    if (dev_cnt > S98_MAX_DEV) dev_cnt = S98_MAX_DEV;
    if (0x20u + dev_cnt * 16u > size) { strcpy(err, "S98: truncated dev table"); return -1; }
    S->n_dev = (uint8_t)dev_cnt;
    for (uint32_t i = 0; i < dev_cnt; i++) {
      const uint8_t *dp = raw + 0x20u + i * 16u;
      S->dev[i].type  = (uint8_t)s98_le32(dp + 0);
      S->dev[i].clock = s98_le32(dp + 4);
    }
  }

  // Instantiate sound chips
  int total_ch = 0;
  for (int i = 0; i < S->n_dev; i++) {
    s98_dev_t *d = &S->dev[i];
    d->slot = 0xFF; d->ssg_slot = 0xFF; d->slot2 = 0xFF;
    switch (d->type) {
      case S98_DEV_YM2149:
      case S98_DEV_AY8910:
        if (S->n_ay < 2) {
          d->slot = S->n_ay++;
          uint32_t clk = d->clock ? d->clock : 1789772u;
          // In S98, YM2149 (type 1) clock is divided by 2 (SSG-style ~3.58-4.0 MHz -> ~1.79-2.0 MHz)
          if (d->type == S98_DEV_YM2149 && clk > 2500000u) clk >>= 1;
          vgm_ay_init(&S->ay[d->slot], clk);
          total_ch += 3;
        }
        break;
      case S98_DEV_YM2203:
        if (S->n_opn < 2) {
          d->slot = S->n_opn++;
          uint32_t clk = d->clock ? d->clock : 3993600u;
          vgm_ym2612_init(&S->opn[d->slot], clk * 2u);
          total_ch += 3;
          if (S->n_ay < 2) {
            d->ssg_slot = S->n_ay++;
            vgm_ay_init(&S->ay[d->ssg_slot], clk / 2u);
            total_ch += 3;
          }
        }
        break;
      case S98_DEV_YM2612:
        if (S->n_opn < 2) {
          d->slot = S->n_opn++;
          vgm_ym2612_init(&S->opn[d->slot], d->clock ? d->clock : 7670454u);
          total_ch += 6;
        }
        break;
      case S98_DEV_YM2608:
        if (S->n_opn < 2) {
          d->slot = S->n_opn++;
          uint32_t clk = d->clock ? d->clock : 7987200u;
          vgm_ym2612_init(&S->opn[d->slot], clk);
          total_ch += 6;
          if (S->n_ay < 2) {
            d->ssg_slot = S->n_ay++;
            vgm_ay_init(&S->ay[d->ssg_slot], clk / 4u);
            total_ch += 3;
          }
          if (!S->has_rhy) {
            S->has_rhy = 1;
            s98_rhy_init(&S->rhy);
            total_ch += 1;
          }
        }
        break;
      case S98_DEV_YM2151:
        if (S->n_opn < 2) {
          d->slot = S->n_opn++;
          uint32_t clk = d->clock ? d->clock : 3579545u;
          vgm_ym2612_init(&S->opn[d->slot], clk * 2u);
          if (S->n_opn < 2) {
            d->slot2 = S->n_opn++;
            vgm_ym2612_init(&S->opn[d->slot2], clk * 2u);
          }
          total_ch += 8;
        }
        break;
      case S98_DEV_YM2413:
        if (!S->n_opl) {
          S->n_opl = 1; S->opl_is_opll = 1;
          fast_opl_reset(&S->opl);
          vgm_opll_init(&S->opll, &S->opl);
          total_ch += 9;
        }
        break;
      case S98_DEV_YM3526:
      case S98_DEV_YM3812:
      case S98_DEV_YMF262:
        if (!S->n_opl) {
          S->n_opl = 1; S->opl_is_opll = 0;
          fast_opl_reset(&S->opl);
          total_ch += (d->type == S98_DEV_YMF262) ? 18 : 9;
        }
        break;
      case S98_DEV_SN76489:
        if (!S->n_sn) {
          S->n_sn = 1;
          vgm_sn_init(&S->sn, d->clock ? d->clock : 3579545u, 0x0009u, 16);
          total_ch += 4;
        }
        break;
      case S98_DEV_SCC:
        if (!S->n_scc) {
          S->n_scc = 1;
          vgm_scc_init(&S->scc, d->clock ? d->clock : 1789772u);
          total_ch += 5;
        }
        break;
      case S98_DEV_SAA1099:
        if (!S->n_saa) {
          S->n_saa = 1;
          saa1099_init(&S->saa, d->clock ? d->clock : 8000000u, CON_SR, 1);
          total_ch += 6;
        }
        break;
      default:
        break;
    }
  }
  if (total_ch == 0) { strcpy(err, "S98: unsupported chip"); return -1; }
  if (total_ch > 16) total_ch = 16;
  S->n_ch = (uint8_t)total_ch;
  S->max_samps = CON_SR * 180u;
  S->active = 1;

  s98_parse_tag(raw, size, tag_off, title, title_cap);
  if (!title[0]) {
    const char *lbl = "S98 Sound Log";
    int i = 0;
    for (; lbl[i] && i < title_cap - 1; i++) title[i] = lbl[i];
    title[i] = 0;
  }
  return 0;
}

static void s98_process_cmds(void) {
  int guard = 4096;
  while (S->active && S->wait_samps <= 0 && guard-- > 0) {
    if (S->pos >= S->size) {
      if (S->loop_off && S->loops_done < 2u) { S->pos = S->loop_off; S->loops_done++; continue; }
      S->active = 0;
      break;
    }
    uint8_t cmd = S->raw[S->pos++];
    if (cmd < 0x80u) {
      if (S->pos + 2u > S->size) { S->active = 0; break; }
      uint8_t reg = S->raw[S->pos++];
      uint8_t val = S->raw[S->pos++];
      s98_dev_write(cmd >> 1, cmd & 1u, reg, val);
    } else if (cmd == 0xFFu) {
      uint64_t acc = (uint64_t)S->samp_acc + S->spt_q16;
      S->wait_samps += (int32_t)(acc >> 16);
      S->samp_acc = (uint32_t)(acc & 0xFFFFu);
    } else if (cmd == 0xFEu) {
      uint32_t n = 0, sh = 0;
      while (S->pos < S->size) {
        uint8_t b = S->raw[S->pos++];
        n |= (uint32_t)(b & 0x7Fu) << sh;
        sh += 7u;
        if (!(b & 0x80u) || sh >= 28u) break;
      }
      uint64_t ticks = (uint64_t)n + 2u;
      if (ticks > 60000u) ticks = 60000u;
      uint64_t acc = (uint64_t)S->samp_acc + ticks * (uint64_t)S->spt_q16;
      S->wait_samps += (int32_t)(acc >> 16);
      S->samp_acc = (uint32_t)(acc & 0xFFFFu);
    } else if (cmd == 0xFDu) {
      if (S->loop_off && S->loops_done < 2u && S->total_samps < S->max_samps) {
        S->pos = S->loop_off;
        S->loops_done++;
      } else {
        S->active = 0;
        break;
      }
    }
  }
}

static int s98_render(int32_t *bl, int32_t *br, int n) {
  if (!S || !S->active) return 1;
  int done = 0;
  while (done < n && S->active) {
    if (S->wait_samps <= 0) s98_process_cmds();
    if (!S->active) break;
    int k = n - done;
    if (S->wait_samps > 0 && k > S->wait_samps) k = S->wait_samps;
    if (k <= 0) k = 1;

    for (int i = 0; i < S->n_opn; i++) vgm_ym2612_render(&S->opn[i], bl + done, br + done, k);
    for (int i = 0; i < S->n_ay;  i++) vgm_ay_render(&S->ay[i], bl + done, br + done, k);
    if (S->has_rhy) s98_rhy_render(&S->rhy, bl + done, br + done, k);
    if (S->n_opl) fast_opl_render(&S->opl, bl + done, br + done, k);
    if (S->n_sn)  vgm_sn_render(&S->sn, bl + done, br + done, k);
    if (S->n_scc) vgm_scc_render(&S->scc, bl + done, br + done, k);
    if (S->n_saa) saa1099_render(&S->saa, bl + done, br + done, k);

    // Gentle DC blocker + headroom scaling
    for (int i = 0; i < k; i++) {
      int32_t xl = bl[done + i], xr = br[done + i];
      S->dc_hl = xl - S->dc_pl + ((S->dc_hl * 252) >> 8);
      S->dc_hr = xr - S->dc_pr + ((S->dc_hr * 252) >> 8);
      S->dc_pl = xl; S->dc_pr = xr;
      bl[done + i] = S->dc_hl;
      br[done + i] = S->dc_hr;
    }

    S->wait_samps -= k;
    S->total_samps += (uint32_t)k;
    done += k;
    if (S->total_samps >= S->max_samps) { S->active = 0; break; }
  }
  return !S->active;
}

static void s98_stop(void) { if (S) S->active = 0; }

static void s98_info(fmt_info_t *o) {
  if (!S) return;
  o->channels = S->n_ch;
  o->samples = S->n_dev;
  o->order = S->loops_done;
  o->pattern = (int)(S->total_samps / (CON_SR * 2u));
  o->row = (int)((S->total_samps / 750u) & 63u);
  o->song_len = 90;
  o->speed = 1;
  o->bpm = 100;
}

static void s98_vu(uint8_t *vu, int max_ch) {
  if (!S) return;
  int idx = 0;
  for (int i = 0; i < S->n_opn && idx < max_ch; i++) {
    for (int c = 0; c < 6 && idx < max_ch; c++) vu[idx++] = S->opn[i].ch[c].vu;
  }
  for (int i = 0; i < S->n_ay && idx < max_ch; i++) {
    for (int c = 0; c < 3 && idx < max_ch; c++) vu[idx++] = S->ay[i].vu[c];
  }
  if (S->has_rhy && idx < max_ch) vu[idx++] = S->rhy.vu;
  if (S->n_opl && idx < max_ch) {
    for (int c = 0; c < 9 && idx < max_ch; c++) vu[idx++] = S->opl.ch[c].vu;
  }
  if (S->n_sn)  for (int c = 0; c < 4 && idx < max_ch; c++) vu[idx++] = S->sn.vu[c];
  if (S->n_scc) for (int c = 0; c < 5 && idx < max_ch; c++) vu[idx++] = S->scc.vu[c];
  if (S->n_saa) for (int c = 0; c < 6 && idx < max_ch; c++) vu[idx++] = S->saa.vu[c];
}

static int s98_pos(uint32_t *cur, uint32_t *tot) {
  if (!S) return 0;
  *cur = S->total_samps / CON_SR;
  *tot = S->max_samps / CON_SR;
  return 1;
}

const con_backend_t con_be_s98 = { s98_start, s98_render, s98_stop, s98_info, s98_vu, s98_pos };
