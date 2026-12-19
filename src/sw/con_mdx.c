// Sharp X68000 (.mdx / MXDRV) 8-channel YM2151 OPM MML Sequencer Backend
// Pure-integer (zero-float) 24 kHz synthesizer for Cubic Player (Karabas Edition).
// Supports all 8 YM2151 OPM 4-op FM channels (via 2x vgm_ym2612_t @ 8 MHz = 2x 4 MHz OPM),
// full MXDRV MML bytecode (notes, rests, voices, pan, log/fine volume, quantize, tie/legato,
// repeat loops/escapes, detune, portamento, pitch/amp LFO, sync, OPM direct reg writes, loops).
// Zero extra BSS: entire state lives inside shared con_ram[65536].
#include <string.h>
#include <stdint.h>
#include "con_fpga.h"
#include "vgm_chips.h"

#define MDX_MAX_TRK   16
#define MDX_LOOP_MAX  8
#define MDX_VOICE_MAX 256

typedef struct {
  uint32_t ptr;
  int32_t  counter;
  int32_t  gate;
  int16_t  note;        // -1 = off, 0..95 = active note
  uint8_t  voice;
  uint8_t  pan;         // 0=off, 1=R, 2=L, 3=L+R
  uint8_t  vol;         // 0..127 (127 = max)
  uint8_t  vol_norm;    // 0..15 (v0..v15)
  uint8_t  vol_is_norm;
  uint8_t  q1;          // 1..8 (8ths of note length)
  uint8_t  q2;          // 0 or ticks before end
  uint8_t  tie;
  uint8_t  wait_sync;
  uint8_t  key_on;
  uint8_t  slot_mask;
  uint8_t  alg;
  uint8_t  base_tl[4];  // voice TL for OPM ops 0..3 (M1, M2, C1, C2)
  int16_t  detune;      // 1/64 semitone
  int16_t  porta;       // Q8 1/64 semitone per tick
  int32_t  step;        // ticks since note on
  int32_t  lfo_step;
  uint8_t  lfo_delay;
  // Pitch LFO
  uint8_t  plfo_on, plfo_form;
  uint16_t plfo_clk;
  int16_t  plfo_depth;
  // Amp LFO
  uint8_t  alfo_on, alfo_form;
  uint16_t alfo_clk;
  int16_t  alfo_depth;
  // Repeat stack
  uint8_t  loop_sp;
  uint8_t  loop_cnt[MDX_LOOP_MAX];
  uint16_t inf_loops;
} mdx_trk_t;

typedef struct {
  const uint8_t *raw;
  uint32_t size;
  uint32_t base_off;
  uint32_t voice_off;
  uint32_t voice_ptr[MDX_VOICE_MAX]; // 0 = not defined
  uint8_t  n_tracks;
  uint8_t  tempo;       // OPM Timer B (default 200)
  uint32_t spt_q16;     // samples per tick at 24 kHz in Q16
  uint32_t samp_acc;
  int32_t  wait_samps;
  uint32_t total_samps;
  uint32_t max_samps;
  uint32_t tick_cnt;
  uint8_t  active;

  mdx_trk_t trk[MDX_MAX_TRK];
  vgm_ym2612_t opn[2];  // opn[0] = ch 0..5, opn[1] = ch 6..7
  uint8_t  opm_kc[8];
  uint8_t  opm_kf[8];
  int32_t  dc_pl, dc_pr, dc_hl, dc_hr;
} mdx_state_t;

static mdx_state_t *M;

static const uint8_t mdx_vol_tab[16] = {
   85,  87,  90,  93,  95,  98, 101, 103,
  106, 109, 111, 114, 117, 119, 122, 125
};

// OPM carrier mask per algorithm (bit0=M1, bit1=M2, bit2=C1, bit3=C2 -> matches mdxmini is_vol_set)
static const uint8_t mdx_car_mask[8] = { 0x08, 0x08, 0x08, 0x08, 0x0C, 0x0E, 0x0E, 0x0F };

static uint16_t mdx_be16(const uint8_t *p) { return ((uint16_t)p[0] << 8) | p[1]; }

// ---- YM2151 OPM (4.000 MHz X68000) -> 2x vgm_ym2612_t (8.000 MHz) ----
static void mdx_opm_pitch_commit(int ch) {
  static const int8_t kc_note[16] = { 1, 2, 3, 3, 4, 5, 6, 6, 7, 8, 9, 9, 10, 11, 12, 12 };
  // OPN F-number for C..B at 8.000 MHz (OPN2 clock = 2 * 4 MHz OPM -> 1.000x exact pitch!)
  static const uint16_t fnum_semi[13] = {
    617, 654, 693, 734, 778, 824, 873, 925, 980, 1038, 1100, 1165, 1235
  };
  uint8_t kc = M->opm_kc[ch];
  int oct = (kc >> 4) & 7;
  int semi = kc_note[kc & 15];
  if (semi == 12) { semi = 0; oct++; }
  if (oct > 7) oct = 7;
  int32_t fn0 = fnum_semi[semi];
  int32_t fn1 = fnum_semi[semi + 1];
  int32_t kf  = (M->opm_kf[ch] >> 2) & 63;
  uint16_t fnum = (uint16_t)(fn0 + (((fn1 - fn0) * kf) >> 6));
  if (fnum > 2047u) fnum = 2047u;

  vgm_ym2612_t *y = (ch < 6) ? &M->opn[0] : &M->opn[1];
  int lch = (ch < 6) ? ch : (ch - 6);
  int port = (lch >= 3) ? 1 : 0;
  int c3   = lch % 3;
  vgm_ym2612_write(y, port, (uint8_t)(0xA4u + c3), (uint8_t)((oct << 3) | ((fnum >> 8) & 7u)));
  vgm_ym2612_write(y, port, (uint8_t)(0xA0u + c3), (uint8_t)(fnum & 0xFFu));
}

static void mdx_opm_write(uint8_t reg, uint8_t val) {
  if (reg == 0x08u) {
    int ch = val & 7;
    uint8_t slots = (val >> 3) & 0x0Fu;
    vgm_ym2612_t *y = (ch < 6) ? &M->opn[0] : &M->opn[1];
    int lch = (ch < 6) ? ch : (ch - 6);
    uint8_t opn_ch = (uint8_t)((lch >= 3) ? (4 + (lch - 3)) : lch);
    vgm_ym2612_write(y, 0, 0x28u, (uint8_t)((slots << 4) | opn_ch));
    return;
  }
  if (reg >= 0x20u && reg < 0x28u) {
    int ch = reg & 7;
    vgm_ym2612_t *y = (ch < 6) ? &M->opn[0] : &M->opn[1];
    int lch = (ch < 6) ? ch : (ch - 6);
    int port = (lch >= 3) ? 1 : 0;
    int c3   = lch % 3;
    vgm_ym2612_write(y, port, (uint8_t)(0xB0u + c3), val & 0x3Fu);
    uint8_t pan = (uint8_t)(((val & 0x40u) ? 0x80u : 0u) | ((val & 0x80u) ? 0x40u : 0u));
    vgm_ym2612_write(y, port, (uint8_t)(0xB4u + c3), pan);
    return;
  }
  if (reg >= 0x28u && reg < 0x30u) {
    int ch = reg & 7;
    M->opm_kc[ch] = val;
    mdx_opm_pitch_commit(ch);
    return;
  }
  if (reg >= 0x30u && reg < 0x38u) {
    int ch = reg & 7;
    M->opm_kf[ch] = val;
    mdx_opm_pitch_commit(ch);
    return;
  }
  if (reg >= 0x40u) {
    int ch = reg & 7;
    // OPM slot order in regs: 0=M1, 1=M2(S3), 2=C1(S2), 3=C2(S4) == OPN reg +0,+4,+8,+12!
    int op = (reg >> 3) & 3;
    vgm_ym2612_t *y = (ch < 6) ? &M->opn[0] : &M->opn[1];
    int lch = (ch < 6) ? ch : (ch - 6);
    int port = (lch >= 3) ? 1 : 0;
    int c3   = lch % 3;
    uint8_t base = 0;
    uint8_t grp = reg & 0xE0u;
    if      (grp == 0x40u) base = 0x30u; // DT1/MUL
    else if (grp == 0x60u) base = 0x40u; // TL
    else if (grp == 0x80u) base = 0x50u; // KS/AR
    else if (grp == 0xA0u) base = 0x60u; // AM/D1R
    else if (grp == 0xC0u) base = 0x70u; // DT2/D2R
    else if (grp == 0xE0u) base = 0x80u; // D1L/RR
    if (base) vgm_ym2612_write(y, port, (uint8_t)(base + (op << 2) + c3), val);
  }
}

static void mdx_set_tempo(uint8_t t) {
  if (t < 2) return;
  M->tempo = t;
  // X68000 OPM Timer B tick = 1024 * (256 - t) / 4,000,000 sec
  uint64_t spt = (((uint64_t)CON_SR * 1024ull * (uint64_t)(256u - t)) << 16) / 4000000ull;
  if (spt < 65536u) spt = 65536u;
  M->spt_q16 = (uint32_t)spt;
}

static void mdx_commit_vol(int ch) {
  if (ch >= 8) return;
  mdx_trk_t *t = &M->trk[ch];
  int32_t vol = (int32_t)t->vol; // 0..127
  // Amplitude LFO
  int32_t d = t->lfo_step - t->lfo_delay;
  if (t->alfo_on && d >= 0 && t->alfo_clk > 0) {
    int32_t cl = d % t->alfo_clk;
    int32_t f = 0;
    uint8_t fm = t->alfo_form & 3u;
    if (fm == 0) f = (int32_t)t->alfo_depth * cl;
    else if (fm == 1) f = (d % (t->alfo_clk * 2) < t->alfo_clk) ? (t->alfo_depth >> 1) : -(t->alfo_depth >> 1);
    else if (fm == 2) {
      int32_t q = t->alfo_clk >> 1;
      if (q < 1) q = 1;
      int32_t c2 = (d % (q * 4));
      int32_t sub = c2 % q;
      int seg = c2 / q;
      if (seg == 0) f = t->alfo_depth * sub;
      else if (seg == 1) f = t->alfo_depth * (q - sub);
      else if (seg == 2) f = -t->alfo_depth * sub;
      else f = -t->alfo_depth * (q - sub);
    }
    vol += (f >> 8);
    if (vol < 0) vol = 0; else if (vol > 127) vol = 127;
  }
  uint8_t cm = mdx_car_mask[t->alg & 7];
  int32_t att = 127 - vol;
  for (int o = 0; o < 4; o++) {
    int32_t tl = (int32_t)t->base_tl[o];
    if (cm & (1u << o)) tl += att;
    if (tl < 0) tl = 0; else if (tl > 127) tl = 127;
    mdx_opm_write((uint8_t)(0x60u + (o << 3) + ch), (uint8_t)tl);
  }
}

static void mdx_commit_freq(int ch) {
  if (ch >= 8) return;
  mdx_trk_t *t = &M->trk[ch];
  if (t->note < 0) return;

  // Total pitch in 1/64 semitone units
  int32_t p64 = (int32_t)t->note * 64 + (int32_t)t->detune;
  if (t->porta != 0) p64 += (t->porta * t->step) >> 8;

  int32_t d = t->lfo_step - t->lfo_delay;
  if (t->plfo_on && d >= 0 && t->plfo_clk > 0) {
    int32_t f = 0;
    uint8_t fm = t->plfo_form & 3u;
    if (fm == 0) {
      f = (int32_t)t->plfo_depth * (d % t->plfo_clk);
    } else if (fm == 1) {
      f = (d % (t->plfo_clk * 2) < t->plfo_clk) ? (t->plfo_depth >> 1) : -(t->plfo_depth >> 1);
    } else if (fm == 2) {
      int32_t q = t->plfo_clk >> 1;
      if (q < 1) q = 1;
      int32_t c2 = d % (q * 4);
      int32_t sub = c2 % q;
      int seg = c2 / q;
      if (seg == 0) f = t->plfo_depth * sub;
      else if (seg == 1) f = t->plfo_depth * (q - sub);
      else if (seg == 2) f = -t->plfo_depth * sub;
      else f = -t->plfo_depth * (q - sub);
    }
    p64 += (f >> 8);
  }

  if (p64 < 0) p64 = 0;
  if (p64 > 95 * 64 + 63) p64 = 95 * 64 + 63;

  int n = p64 >> 6;
  int kf = p64 & 63;
  static const uint8_t opm_note[12] = { 0, 1, 2, 4, 5, 6, 8, 9, 10, 12, 13, 14 };
  int oct = n / 12;
  if (oct > 7) oct = 7;
  uint8_t kc = (uint8_t)((oct << 4) | opm_note[n % 12]);
  mdx_opm_write((uint8_t)(0x28u + ch), kc);
  mdx_opm_write((uint8_t)(0x30u + ch), (uint8_t)(kf << 2));
}

static void mdx_load_voice(int ch, uint8_t vid) {
  if (ch >= 8) return;
  mdx_trk_t *t = &M->trk[ch];
  t->voice = vid;
  uint32_t vo = M->voice_ptr[vid];
  if (!vo || vo + 27u > M->size) return;
  const uint8_t *v = M->raw + vo;
  t->alg = v[1] & 7u;
  t->slot_mask = v[2] & 0x0Fu;
  uint8_t pan_bits = (uint8_t)(((t->pan & 2u) ? 0x40u : 0u) | ((t->pan & 1u) ? 0x80u : 0u));
  mdx_opm_write((uint8_t)(0x20u + ch), (uint8_t)(pan_bits | (v[1] & 0x3Fu)));
  for (int o = 0; o < 4; o++) {
    int r = (o << 3) + ch;
    mdx_opm_write((uint8_t)(0x40u + r), v[3 + o]);
    t->base_tl[o] = v[7 + o] & 0x7Fu;
    mdx_opm_write((uint8_t)(0x80u + r), v[11 + o]);
    mdx_opm_write((uint8_t)(0xA0u + r), v[15 + o]);
    mdx_opm_write((uint8_t)(0xC0u + r), v[19 + o]);
    mdx_opm_write((uint8_t)(0xE0u + r), v[23 + o]);
  }
  mdx_commit_vol(ch);
}

static void mdx_note_off(int ch) {
  mdx_trk_t *t = &M->trk[ch];
  if (!t->tie) {
    t->note = -1;
    t->key_on = 0;
    if (ch < 8) mdx_opm_write(0x08u, (uint8_t)ch);
  }
  t->tie = 0;
}

static void mdx_note_on(int ch, int note) {
  mdx_trk_t *t = &M->trk[ch];
  int was_on = t->key_on;
  if (t->step != 0) t->porta = 0;
  if (!was_on) { t->step = 0; t->lfo_step = 0; }
  t->note = (int16_t)note;
  if (t->pan != 0 && ch < 8) {
    t->key_on = 1;
    mdx_commit_freq(ch);
    mdx_commit_vol(ch);
    if (!was_on) mdx_opm_write(0x08u, (uint8_t)((t->slot_mask << 3) | ch));
  }
}

static int32_t mdx_next_event(int ch) {
  mdx_trk_t *t = &M->trk[ch];
  if (t->ptr >= M->size) return -1;
  uint32_t p = t->ptr;
  uint8_t cmd = M->raw[p];
  int32_t cnt = 0;
  uint32_t adv = 1;

  if (cmd <= 0x7Fu) {
    mdx_note_off(ch);
    cnt = (int32_t)cmd + 1;
    t->gate = cnt + 1;
  } else if (cmd <= 0xDFu) {
    if (p + 1u >= M->size) return -1;
    mdx_note_on(ch, (int)(cmd - 0x80u));
    cnt = (int32_t)M->raw[p + 1] + 1;
    if (t->q2 > 0) {
      t->gate = cnt - (int32_t)t->q2;
      if (t->gate < 1) t->gate = 1;
    } else {
      t->gate = (cnt * (int32_t)t->q1) >> 3;
      if (t->gate < 1) t->gate = 1;
    }
    adv = 2;
  } else {
    switch (cmd) {
      case 0xFFu: if (p + 1 < M->size) mdx_set_tempo(M->raw[p + 1]); adv = 2; break;
      case 0xFEu: if (p + 2 < M->size && ch < 8) mdx_opm_write(M->raw[p + 1], M->raw[p + 2]); adv = 3; break;
      case 0xFDu: if (p + 1 < M->size) mdx_load_voice(ch, M->raw[p + 1]); adv = 2; break;
      case 0xFCu:
        if (p + 1 < M->size) {
          t->pan = M->raw[p + 1] & 3u;
          if (ch < 8 && M->voice_ptr[t->voice]) {
            uint8_t v1 = M->raw[M->voice_ptr[t->voice] + 1] & 0x3Fu;
            uint8_t pb = (uint8_t)(((t->pan & 2u) ? 0x40u : 0u) | ((t->pan & 1u) ? 0x80u : 0u));
            mdx_opm_write((uint8_t)(0x20u + ch), (uint8_t)(pb | v1));
          }
        }
        adv = 2; break;
      case 0xFBu:
        if (p + 1 < M->size) {
          uint8_t vv = M->raw[p + 1];
          if (vv < 16u) { t->vol_norm = vv; t->vol = mdx_vol_tab[vv]; t->vol_is_norm = 1; }
          else if (vv >= 0x80u) { t->vol = (uint8_t)(127u - (vv & 0x7Fu)); t->vol_is_norm = 0; }
          mdx_commit_vol(ch);
        }
        adv = 2; break;
      case 0xFAu:
        if (t->vol_is_norm) { if (t->vol_norm > 0) t->vol_norm--; t->vol = mdx_vol_tab[t->vol_norm]; }
        else if (t->vol > 0) t->vol--;
        mdx_commit_vol(ch); adv = 1; break;
      case 0xF9u:
        if (t->vol_is_norm) { if (t->vol_norm < 15) t->vol_norm++; t->vol = mdx_vol_tab[t->vol_norm]; }
        else if (t->vol < 127) t->vol++;
        mdx_commit_vol(ch); adv = 1; break;
      case 0xF8u:
        if (p + 1 < M->size) {
          uint8_t q = M->raw[p + 1];
          if (q < 9u) { t->q1 = q ? q : 1u; t->q2 = 0; }
          else { t->q2 = (uint8_t)(256u - q); }
        }
        adv = 2; break;
      case 0xF7u: t->tie = 1; adv = 1; break;
      case 0xF6u:
        if (p + 2 < M->size && t->loop_sp < MDX_LOOP_MAX) {
          t->loop_cnt[t->loop_sp++] = M->raw[p + 1];
        }
        adv = 3; break;
      case 0xF5u:
        if (p + 2 < M->size && t->loop_sp > 0) {
          if (--t->loop_cnt[t->loop_sp - 1] == 0) {
            t->loop_sp--;
            adv = 3;
          } else {
            int16_t off = (int16_t)mdx_be16(M->raw + p + 1);
            int32_t np = (int32_t)p + 3 + (int32_t)off;
            if (np < (int32_t)M->base_off || np >= (int32_t)M->size) return -1;
            t->ptr = (uint32_t)np;
            return 0;
          }
        } else adv = 3;
        break;
      case 0xF4u:
        if (p + 2 < M->size && t->loop_sp > 0 && t->loop_cnt[t->loop_sp - 1] == 1) {
          t->loop_sp--;
          int16_t off = (int16_t)mdx_be16(M->raw + p + 1);
          int32_t np = (int32_t)p + 5 + (int32_t)off;
          if (np < (int32_t)M->base_off || np >= (int32_t)M->size) return -1;
          t->ptr = (uint32_t)np;
          return 0;
        }
        adv = 3; break;
      case 0xF3u: if (p + 2 < M->size) t->detune = (int16_t)mdx_be16(M->raw + p + 1); adv = 3; break;
      case 0xF2u: if (p + 2 < M->size) t->porta  = (int16_t)mdx_be16(M->raw + p + 1); adv = 3; break;
      case 0xF1u:
        if (p + 1 < M->size && M->raw[p + 1] == 0x00u) {
          mdx_note_off(ch);
          t->ptr = p + 2;
          return -1;
        } else if (p + 2 < M->size) {
          int16_t off = (int16_t)mdx_be16(M->raw + p + 1);
          int32_t np = (int32_t)p + 3 + (int32_t)off;
          if (np < (int32_t)M->base_off || np >= (int32_t)M->size) return -1;
          t->inf_loops++;
          t->ptr = (uint32_t)np;
          return 0;
        }
        return -1;
      case 0xF0u: adv = 2; break; // key-on delay
      case 0xEFu:
        if (p + 1 < M->size) {
          uint8_t dst = M->raw[p + 1];
          if (dst < M->n_tracks) M->trk[dst].wait_sync = 0;
        }
        adv = 2; break;
      case 0xEEu: t->wait_sync = 1; t->ptr = p + 1; return 1;
      case 0xEDu: adv = 2; break; // OPM noise freq
      case 0xECu:
        if (p + 1 < M->size && (M->raw[p + 1] == 0x80u || M->raw[p + 1] == 0x81u)) {
          t->plfo_on = (uint8_t)(M->raw[p + 1] - 0x80u); adv = 2;
        } else if (p + 5 < M->size) {
          t->plfo_form  = M->raw[p + 1];
          t->plfo_clk   = mdx_be16(M->raw + p + 2);
          t->plfo_depth = (int16_t)mdx_be16(M->raw + p + 4);
          t->plfo_on    = 1;
          adv = 6;
        } else return -1;
        break;
      case 0xEBu:
        if (p + 1 < M->size && (M->raw[p + 1] == 0x80u || M->raw[p + 1] == 0x81u)) {
          t->alfo_on = (uint8_t)(M->raw[p + 1] - 0x80u); adv = 2;
        } else if (p + 5 < M->size) {
          t->alfo_form  = M->raw[p + 1];
          t->alfo_clk   = mdx_be16(M->raw + p + 2);
          t->alfo_depth = (int16_t)mdx_be16(M->raw + p + 4);
          t->alfo_on    = 1;
          adv = 6;
        } else return -1;
        break;
      case 0xEAu:
        if (p + 1 < M->size && (M->raw[p + 1] == 0x80u || M->raw[p + 1] == 0x81u)) adv = 2;
        else adv = 6;
        break;
      case 0xE9u: if (p + 1 < M->size) t->lfo_delay = M->raw[p + 1]; adv = 2; break;
      case 0xE8u: adv = 1; break;
      case 0xE7u: adv = (p + 1 < M->size && M->raw[p + 1] == 0x00u) ? 2u : 3u; break;
      default: return -1;
    }
  }
  t->ptr = p + adv;
  return cnt;
}

static void mdx_tick(void) {
  int all_done = 1;
  uint16_t min_loops = 0xFFFFu;
  for (int i = 0; i < (int)M->n_tracks; i++) {
    mdx_trk_t *t = &M->trk[i];
    if (t->wait_sync || t->counter < 0) continue;
    all_done = 0;
    t->gate--;
    if (t->gate == 0) mdx_note_off(i);
    if (i < 8) {
      t->step++;
      t->lfo_step++;
      if (t->key_on) {
        if (t->porta || t->plfo_on) mdx_commit_freq(i);
        if (t->alfo_on) mdx_commit_vol(i);
      }
    }
    t->counter--;
    int guard = 128;
    while (t->counter == 0 && guard-- > 0) {
      t->counter = mdx_next_event(i);
    }
    if (t->inf_loops < min_loops) min_loops = t->inf_loops;
  }
  M->tick_cnt++;
  if (all_done || (min_loops >= 2u && min_loops != 0xFFFFu)) M->active = 0;
}

static int mdx_start(const uint8_t *raw, uint32_t size, char *title, int title_cap, char *err, int err_cap) {
  (void)err_cap;
  if (!raw || size < 32u) { strcpy(err, "MDX: file too small"); return -1; }

  // Find header end marker: 0x0D 0x0A 0x1A, followed by null-terminated PDX filename
  uint32_t pos = 0;
  int found_eof = 0;
  uint32_t title_end = 0;
  while (pos + 2u < size && pos < 512u) {
    if (raw[pos] == 0x0Du && raw[pos + 1] == 0x0Au && raw[pos + 2] == 0x1Au) {
      title_end = pos;
      pos += 3u;
      found_eof = 1;
      break;
    }
    pos++;
  }
  if (!found_eof) { strcpy(err, "MDX: bad header"); return -1; }
  // Skip PDX filename (null-terminated)
  while (pos < size && raw[pos] != 0x00u) pos++;
  if (pos >= size) { strcpy(err, "MDX: truncated header"); return -1; }
  pos++; // skip '\0'

  uint32_t base = pos;
  if (base + 20u > size) { strcpy(err, "MDX: truncated body"); return -1; }
  uint16_t voff = mdx_be16(raw + base);
  if (base + (uint32_t)voff > size) { strcpy(err, "MDX: bad voice table"); return -1; }

  // Detect standard 9-track vs 16-track EXPCM header (first track starts with 0xE8)
  uint16_t t0_off = mdx_be16(raw + base + 2u);
  int ntrk = 9;
  if (base + (uint32_t)t0_off < size && raw[base + t0_off] == 0xE8u && base + 2u + 16u * 2u <= size) {
    ntrk = 16;
  }

  M = (mdx_state_t *)(void *)con_ram;
  memset(M, 0, sizeof(*M));
  M->raw = raw;
  M->size = size;
  M->base_off = base;
  M->voice_off = base + voff;
  M->n_tracks = (uint8_t)ntrk;

  // Index 27-byte FM voices
  uint32_t vp = M->voice_off;
  while (vp + 27u <= size) {
    uint8_t id = raw[vp];
    M->voice_ptr[id] = vp;
    vp += 27u;
  }

  // Init 2x vgm_ym2612_t at 8,000,000 Hz (= 2x 4.000 MHz X68000 OPM)
  vgm_ym2612_init(&M->opn[0], 8000000u);
  vgm_ym2612_init(&M->opn[1], 8000000u);

  for (int i = 0; i < ntrk; i++) {
    uint16_t toff = mdx_be16(raw + base + 2u + (uint32_t)i * 2u);
    M->trk[i].ptr = base + toff;
    M->trk[i].counter = 1;
    M->trk[i].gate = 1;
    M->trk[i].note = -1;
    M->trk[i].pan = 3; // L+R
    M->trk[i].vol = mdx_vol_tab[8];
    M->trk[i].vol_norm = 8;
    M->trk[i].vol_is_norm = 1;
    M->trk[i].q1 = 8;
    M->trk[i].slot_mask = 0x0Fu;
  }
  mdx_set_tempo(200);
  M->wait_samps = 0;
  M->max_samps = CON_SR * 180u;
  M->active = 1;

  // Extract ASCII printable title from header
  int o = 0;
  for (uint32_t i = 0; i < title_end && o < title_cap - 1; i++) {
    uint8_t c = raw[i];
    if (c >= 0x20u && c < 0x7Fu) title[o++] = (char)c;
  }
  while (o > 0 && title[o - 1] == ' ') o--;
  title[o] = 0;
  if (!title[0]) {
    const char *lbl = "Sharp X68000 MDX";
    int i = 0;
    for (; lbl[i] && i < title_cap - 1; i++) title[i] = lbl[i];
    title[i] = 0;
  }
  return 0;
}

static int mdx_render(int32_t *bl, int32_t *br, int n) {
  if (!M || !M->active) return 1;
  int done = 0;
  while (done < n && M->active) {
    if (M->wait_samps <= 0) {
      mdx_tick();
      if (!M->active) break;
      uint64_t acc = (uint64_t)M->samp_acc + M->spt_q16;
      M->wait_samps += (int32_t)(acc >> 16);
      M->samp_acc = (uint32_t)(acc & 0xFFFFu);
    }
    int k = n - done;
    if (k > M->wait_samps) k = M->wait_samps;
    if (k <= 0) k = 1;

    vgm_ym2612_render(&M->opn[0], bl + done, br + done, k);
    vgm_ym2612_render(&M->opn[1], bl + done, br + done, k);
    for (int i = 0; i < k; i++) {
      int32_t xl = bl[done + i], xr = br[done + i];
      M->dc_hl = xl - M->dc_pl + ((M->dc_hl * 252) >> 8);
      M->dc_hr = xr - M->dc_pr + ((M->dc_hr * 252) >> 8);
      M->dc_pl = xl; M->dc_pr = xr;
      bl[done + i] = M->dc_hl;
      br[done + i] = M->dc_hr;
    }
    M->wait_samps -= k;
    M->total_samps += (uint32_t)k;
    done += k;
    if (M->total_samps >= M->max_samps) { M->active = 0; break; }
  }
  return !M->active;
}

static void mdx_stop(void) { if (M) M->active = 0; }

static void mdx_info(fmt_info_t *o) {
  if (!M) return;
  o->channels = 8;
  o->samples = M->n_tracks;
  o->order = 0;
  o->pattern = (int)(M->tick_cnt / 64u);
  o->row = (int)(M->tick_cnt & 63u);
  o->song_len = 90;
  o->speed = M->tempo;
  o->bpm = (int)((4000000u / (1024u * (uint32_t)(256u - M->tempo))) * 60u / 48u);
}

static void mdx_vu(uint8_t *vu, int max_ch) {
  if (!M) return;
  for (int i = 0; i < 6 && i < max_ch; i++) vu[i] = M->opn[0].ch[i].vu;
  for (int i = 0; i < 2 && (6 + i) < max_ch; i++) vu[6 + i] = M->opn[1].ch[i].vu;
}

static int mdx_pos(uint32_t *cur, uint32_t *tot) {
  if (!M) return 0;
  *cur = M->total_samps / CON_SR;
  *tot = M->max_samps / CON_SR;
  return 1;
}

const con_backend_t con_be_mdx = { mdx_start, mdx_render, mdx_stop, mdx_info, mdx_vu, mdx_pos, NULL };
