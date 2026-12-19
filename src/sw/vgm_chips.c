// Pure-integer sound chip synthesizers for VGM/VGZ at 44,100 Hz on 75 MHz RV32IM (no floats!).
#include <string.h>
#include "vgm_chips.h"
#include "mmio.h"

// ============================================================================
// 1. SN76489 / Sega PSG (3 square tones + 1 LFSR noise + Game Gear stereo)
// ============================================================================
static const int16_t sn_vol_tab[16] = {
  8192, 6507, 5169, 4106, 3261, 2591, 2058, 1635,
  1298, 1031,  819,  651,  517,  411,  326,    0
};

void vgm_sn_init(vgm_sn_t *s, uint32_t clock, uint16_t tap, uint8_t bits) {
  memset(s, 0, sizeof(*s));
  s->clock = clock ? clock : 3579545u;
  s->step_q16 = (uint32_t)(((uint64_t)s->clock << 16) / (16ull * VGM_SR));
  for (int i = 0; i < 4; i++) s->vol[i] = 15;
  for (int i = 0; i < 3; i++) { s->tone_per[i] = 1; s->tone_out[i] = 1; }
  s->lfsr_tap = tap ? tap : 0x0009u;
  s->lfsr_bits = (bits >= 14 && bits <= 16) ? bits : 16;
  s->lfsr = (uint16_t)(1u << (s->lfsr_bits - 1));
  s->noise_out = 1;
  s->gg_pan = 0xFFu;
}

void vgm_sn_write(vgm_sn_t *s, uint8_t val) {
  if (val & 0x80u) {
    s->latch = (val >> 4) & 7u;
    uint8_t ch = s->latch >> 1;
    if (s->latch & 1u) {
      s->vol[ch] = val & 0x0Fu;
    } else if (ch < 3) {
      s->tone_per[ch] = (uint16_t)((s->tone_per[ch] & 0x3F0u) | (val & 0x0Fu));
    } else {
      s->noise_reg = val & 0x07u;
      s->lfsr = (uint16_t)(1u << (s->lfsr_bits - 1));
    }
  } else {
    uint8_t ch = s->latch >> 1;
    if (s->latch & 1u) {
      s->vol[ch] = val & 0x0Fu;
    } else if (ch < 3) {
      s->tone_per[ch] = (uint16_t)((s->tone_per[ch] & 0x00Fu) | ((uint16_t)(val & 0x3Fu) << 4));
    } else {
      s->noise_reg = val & 0x07u;
      s->lfsr = (uint16_t)(1u << (s->lfsr_bits - 1));
    }
  }
}

void vgm_sn_stereo(vgm_sn_t *s, uint8_t val) {
  s->gg_pan = val;
}

static uint16_t parity16(uint16_t v) {
  v ^= v >> 8; v ^= v >> 4; v ^= v >> 2; v ^= v >> 1;
  return v & 1u;
}

__attribute__((noinline))
void vgm_sn_step(vgm_sn_t *s, int32_t *ol, int32_t *or_) {
  s->acc += s->step_q16;
  int32_t ticks = (int32_t)(s->acc >> 16);
  s->acc &= 0xFFFFu;

  for (int c = 0; c < 3; c++) {
    int32_t p = s->tone_per[c];
    if (p <= 1) {
      s->tone_out[c] = 1;
    } else {
      s->tone_cnt[c] -= ticks;
      while (s->tone_cnt[c] <= 0) {
        s->tone_cnt[c] += p;
        s->tone_out[c] = (int8_t)-s->tone_out[c];
      }
    }
  }

  int32_t np;
  switch (s->noise_reg & 3u) {
    case 0: np = 0x10; break;
    case 1: np = 0x20; break;
    case 2: np = 0x40; break;
    default: np = s->tone_per[2] ? (int32_t)s->tone_per[2] : 0x10; break;
  }
  s->noise_cnt -= ticks;
  while (s->noise_cnt <= 0) {
    s->noise_cnt += np * 2;
    uint16_t fb = (s->noise_reg & 4u) ? parity16(s->lfsr & s->lfsr_tap) : (s->lfsr & 1u);
    s->lfsr = (uint16_t)((s->lfsr >> 1) | (fb << (s->lfsr_bits - 1)));
    s->noise_out = (s->lfsr & 1u) ? 1 : -1;
  }

  int32_t sl = 0, sr = 0;
  for (int c = 0; c < 4; c++) {
    int16_t amp = sn_vol_tab[s->vol[c] & 15u];
    s->vu[c] = (uint8_t)(amp ? ((15 - (s->vol[c] & 15u)) * 17) : 0);
    if (!amp) continue;
    int32_t v = (c < 3 ? s->tone_out[c] : s->noise_out) * amp;
    if (s->gg_pan & (0x10u << c)) sl += v;
    if (s->gg_pan & (0x01u << c)) sr += v;
  }
  *ol += sl >> 1;
  *or_ += sr >> 1;
}

__attribute__((noinline))
void vgm_sn_render(vgm_sn_t *s, int32_t *bl, int32_t *br, int n) {
  if (n <= 0) return;
  uint32_t acc = s->acc;
  uint32_t step_q16 = s->step_q16;
  uint8_t nreg = s->noise_reg;
  uint8_t pan = s->gg_pan;
  uint16_t lfsr = s->lfsr;
  uint16_t lfsr_tap = s->lfsr_tap;
  int lfsr_sh = s->lfsr_bits - 1;
  int8_t nout = s->noise_out;
  int32_t ncnt = s->noise_cnt;

  int32_t amp[4];
  for (int c = 0; c < 4; c++) {
    uint8_t v = s->vol[c] & 15u;
    amp[c] = sn_vol_tab[v];
    s->vu[c] = (uint8_t)(amp[c] ? ((15 - v) * 17) : 0);
  }

  int active_mask = 0;
  for (int c = 0; c < 4; c++) {
    if (amp[c] && (pan & ((0x10u | 0x01u) << c))) active_mask |= (1 << c);
  }
  int run_noise = (active_mask & 8) != 0;
  int32_t np;
  switch (nreg & 3u) {
    case 0: np = 0x10; break;
    case 1: np = 0x20; break;
    case 2: np = 0x40; break;
    default: np = s->tone_per[2] ? (int32_t)s->tone_per[2] : 0x10; break;
  }
  int32_t np2 = np * 2;
  int32_t tper[3] = { s->tone_per[0], s->tone_per[1], s->tone_per[2] };
  int32_t tcnt[3] = { s->tone_cnt[0], s->tone_cnt[1], s->tone_cnt[2] };
  int8_t  tout[3] = { s->tone_out[0], s->tone_out[1], s->tone_out[2] };

  if (!active_mask) {
    // Fast-forward accumulator only when all 4 SN channels are silent
    acc += step_q16 * (uint32_t)n;
    s->acc = acc & 0xFFFFu;
    return;
  }

  for (int i = 0; i < n; i++) {
    acc += step_q16;
    int32_t ticks = (int32_t)(acc >> 16);
    acc &= 0xFFFFu;

    int32_t sl = 0, sr = 0;
    for (int c = 0; c < 3; c++) {
      if (!(active_mask & (1 << c))) continue;
      int32_t p = tper[c];
      if (p <= 1) {
        tout[c] = 1;
      } else {
        tcnt[c] -= ticks;
        while (tcnt[c] <= 0) {
          tcnt[c] += p;
          tout[c] = (int8_t)-tout[c];
        }
      }
      int32_t v = tout[c] * amp[c];
      if (pan & (0x10u << c)) sl += v;
      if (pan & (0x01u << c)) sr += v;
    }

    if (run_noise) {
      ncnt -= ticks;
      while (ncnt <= 0) {
        ncnt += np2;
        uint16_t fb = (nreg & 4u) ? parity16(lfsr & lfsr_tap) : (lfsr & 1u);
        lfsr = (uint16_t)((lfsr >> 1) | (fb << lfsr_sh));
        nout = (lfsr & 1u) ? 1 : -1;
      }
      int32_t v = nout * amp[3];
      if (pan & 0x80u) sl += v;
      if (pan & 0x08u) sr += v;
    }

    bl[i] += sl >> 1;
    br[i] += sr >> 1;
  }

  s->acc = acc;
  s->lfsr = lfsr;
  s->noise_out = nout;
  s->noise_cnt = ncnt;
  for (int c = 0; c < 3; c++) {
    s->tone_cnt[c] = tcnt[c];
    s->tone_out[c] = tout[c];
  }
}

// ============================================================================
// 2. AY-3-8910 / YM2149 (3 tone + noise + 16-shape envelope, ABC stereo)
// ============================================================================
static const uint16_t ay_dac32[32] = {
     0,   40,   60,   88,  125,  176,  240,  328,
   440,  590,  785, 1040, 1370, 1790, 2320, 2990,
  3820, 4850, 6100, 7600, 9400,11500,14000,16900,
 20300,24200,28700,33900,39800,46500,54200,62500
};

static void ay_update_tone(vgm_ay_t *a, int c) {
  uint32_t p = (uint32_t)a->regs[c * 2] | (((uint32_t)a->regs[c * 2 + 1] & 0x0Fu) << 8);
  if (p < 1u) p = 1u;
  // Half-period transitions per VGM_SR sample in Q16: clock / (8 * p * VGM_SR)
  a->tinc[c] = (uint32_t)(((uint64_t)a->clock << 16) / ((uint64_t)p * 8ull * VGM_SR));
}

static void ay_update_noise(vgm_ay_t *a) {
  uint32_t np = (uint32_t)(a->regs[6] & 0x1Fu);
  if (np < 1u) np = 1u;
  a->ninc = (uint32_t)(((uint64_t)a->clock << 16) / ((uint64_t)np * 16ull * VGM_SR));
}

static void ay_update_env(vgm_ay_t *a) {
  uint32_t ep = (uint32_t)a->regs[11] | ((uint32_t)a->regs[12] << 8);
  if (ep < 1u) ep = 1u;
  a->einc_ph = (uint32_t)(((uint64_t)a->clock << 16) / ((uint64_t)ep * 8ull * VGM_SR));
}

void vgm_ay_init(vgm_ay_t *a, uint32_t clock) {
  memset(a, 0, sizeof(*a));
  a->clock = clock ? clock : 1789773u;
  a->regs[7] = 0x3Fu;
  a->lfsr = 1u;
  a->nout = 1;
  a->ehold = 1;
  for (int c = 0; c < 3; c++) ay_update_tone(a, c);
  ay_update_noise(a);
  ay_update_env(a);
}

void vgm_ay_write(vgm_ay_t *a, uint8_t reg, uint8_t val) {
  reg &= 15u;
  a->regs[reg] = val;
  if (reg < 6u) {
    ay_update_tone(a, reg >> 1);
  } else if (reg == 6u) {
    ay_update_noise(a);
  } else if (reg == 11u || reg == 12u) {
    ay_update_env(a);
  } else if (reg == 13u) {
    a->eshape = (int8_t)(val & 15u);
    a->ehold = 0;
    a->eph = 0;
    if (a->eshape & 4) { a->evol = 0; a->einc = 1; }
    else               { a->evol = 31; a->einc = -1; }
  }
}

__attribute__((noinline))
void vgm_ay_step(vgm_ay_t *a, int32_t *ol, int32_t *or_) {
  // Noise LFSR (zero inner loop: advance 1 step per overflow)
  a->nph += a->ninc;
  if (a->nph >= 0x10000u) {
    a->nph &= 0xFFFFu;
    uint32_t bit = ((a->lfsr ^ (a->lfsr >> 3)) & 1u);
    a->lfsr = (a->lfsr >> 1) | (bit << 16);
    a->nout = (int8_t)(a->lfsr & 1u);
  }

  // Envelope step (only when active)
  if (!a->ehold) {
    a->eph += a->einc_ph;
    uint32_t steps = a->eph >> 16;
    if (steps) {
      a->eph &= 0xFFFFu;
      if (steps > 32u) steps = 32u;
      while (steps--) {
        a->evol += a->einc;
        if (a->evol < 0 || a->evol > 31) {
          if (!(a->eshape & 8)) {
            a->evol = 0; a->ehold = 1; break;
          } else if (a->eshape & 1) {
            a->evol = ((a->eshape & 2) ^ ((a->eshape & 4) >> 1)) ? 31 : 0;
            a->ehold = 1; break;
          } else if (a->eshape & 2) {
            a->einc = (int8_t)-a->einc;
            a->evol = (a->einc > 0) ? 0 : 31;
          } else {
            a->evol = (a->einc > 0) ? 0 : 31;
          }
        }
      }
    }
  }

  uint8_t mix = a->regs[7];
  int32_t sl = 0, sr = 0;
  int mono = a->ym2149_mono != 0;
  for (int c = 0; c < 3; c++) {
    a->tph[c] += a->tinc[c];
    uint8_t rv = a->regs[8 + c];
    int use_env = (rv & 0x10u) != 0;
    uint8_t r4 = rv & 15u;
    int v = use_env ? (int)(a->evol & 31) : (r4 ? (int)((r4 << 1) | 1u) : 0);
    if (!v) {
      a->vu[c] = 0;
      continue;
    }
    int ton = !(mix & (1u << c));
    int non = !(mix & (8u << c));
    int ultra = (ton && a->tinc[c] >= 0x10000u); // ultrasonic (tp=0/1) -> analog 50% avg, no aliasing!
    int tout = ultra ? 1 : (int)((a->tph[c] >> 16) & 1u);
    int gate = (ton ? tout : 1) & (non ? a->nout : 1);
    int32_t lv = (int32_t)(ay_dac32[v & 31] >> 3); // 0..7812
    a->vu[c] = (uint8_t)(v * 8);
    if (mono) {
      // True Atari ST unipolar YM2149F DAC (0..+2*lv) summed equally across A+B+C
      int32_t s = gate ? (ultra ? lv : (lv << 1)) : 0;
      sl += s;
    } else {
      int32_t s = (!ton && !non) ? lv : (gate ? (ultra ? 0 : lv) : -lv);
      if (c == 0)      { sl += s << 1; sr += s >> 1; }
      else if (c == 1) { sl += s;      sr += s;      }
      else             { sl += s >> 1; sr += s << 1; }
    }
  }
  if (mono) {
    int32_t sm = sl >> 1;
    *ol += sm;
    *or_ += sm;
  } else {
    *ol += sl >> 1;
    *or_ += sr >> 1;
  }
}

__attribute__((noinline))
void vgm_ay_render(vgm_ay_t *a, int32_t *bl, int32_t *br, int n) {
  if (n <= 0) return;
  uint8_t mix = a->regs[7];
  int need_noise = ((~mix) & 0x38u) != 0;
  uint8_t nbuf[32];
  if (need_noise) {
    uint32_t nph = a->nph, ninc = a->ninc, lfsr = a->lfsr;
    int8_t nout = a->nout;
    for (int i = 0; i < n; i++) {
      nph += ninc;
      if (nph >= 0x10000u) {
        nph &= 0xFFFFu;
        uint32_t bit = ((lfsr ^ (lfsr >> 3)) & 1u);
        lfsr = (lfsr >> 1) | (bit << 16);
        nout = (int8_t)(lfsr & 1u);
      }
      nbuf[i] = (uint8_t)nout;
    }
    a->nph = nph; a->lfsr = lfsr; a->nout = nout;
  } else {
    a->nph = (a->nph + a->ninc * (uint32_t)n) & 0xFFFFu;
  }

  int any_env = ((a->regs[8] | a->regs[9] | a->regs[10]) & 0x10u) != 0;
  int use_ebuf = 0;
  uint8_t ebuf[32];
  if (!a->ehold) {
    if (any_env) {
      use_ebuf = 1;
      for (int i = 0; i < n; i++) {
        if (!a->ehold) {
          a->eph += a->einc_ph;
          uint32_t steps = a->eph >> 16;
          if (steps) {
            a->eph &= 0xFFFFu;
            if (steps > 32u) steps = 32u;
            while (steps--) {
              a->evol += a->einc;
              if (a->evol < 0 || a->evol > 31) {
                if (!(a->eshape & 8)) {
                  a->evol = 0; a->ehold = 1; break;
                } else if (a->eshape & 1) {
                  a->evol = ((a->eshape & 2) ^ ((a->eshape & 4) >> 1)) ? 31 : 0;
                  a->ehold = 1; break;
                } else if (a->eshape & 2) {
                  a->einc = (int8_t)-a->einc;
                  a->evol = (a->einc > 0) ? 0 : 31;
                } else {
                  a->evol = (a->einc > 0) ? 0 : 31;
                }
              }
            }
          }
        }
        ebuf[i] = (uint8_t)(a->evol & 31);
      }
    } else {
      a->eph += a->einc_ph * (uint32_t)n;
      uint32_t steps = a->eph >> 16;
      if (steps) {
        a->eph &= 0xFFFFu;
        if (steps > 64u) steps = 64u;
        while (steps--) {
          a->evol += a->einc;
          if (a->evol < 0 || a->evol > 31) {
            if (!(a->eshape & 8)) { a->evol = 0; a->ehold = 1; break; }
            else if (a->eshape & 1) { a->evol = ((a->eshape & 2) ^ ((a->eshape & 4) >> 1)) ? 31 : 0; a->ehold = 1; break; }
            else if (a->eshape & 2) { a->einc = (int8_t)-a->einc; a->evol = (a->einc > 0) ? 0 : 31; }
            else { a->evol = (a->einc > 0) ? 0 : 31; }
          }
        }
      }
    }
  }

  int mono = a->ym2149_mono != 0;
  for (int c = 0; c < 3; c++) {
    uint8_t rv = a->regs[8 + c];
    int use_env = (rv & 0x10u) != 0;
    uint8_t r4 = rv & 15u;
    int ton = !(mix & (1u << c));
    int non = !(mix & (8u << c));
    uint32_t ph = a->tph[c], inc = a->tinc[c];

    if ((!use_env && r4 == 0) || (use_env && !use_ebuf && a->evol == 0)) {
      a->tph[c] = ph + inc * (uint32_t)n;
      a->vu[c] = 0;
      continue;
    }

    int ultra = (ton && inc >= 0x10000u);
    if (!use_env && !non && ton && !ultra && !mono) {
      // Pure fixed-volume tone channel (~7 insns/sample!)
      int v = (int)((r4 << 1) | 1u);
      int32_t lv = (int32_t)(ay_dac32[v & 31] >> 3);
      int32_t gl = (c == 0) ? lv : ((c == 1) ? (lv >> 1) : (lv >> 2));
      int32_t gr = (c == 2) ? lv : ((c == 1) ? (lv >> 1) : (lv >> 2));
      for (int i = 0; i < n; i++) {
        ph += inc;
        if (ph & 0x10000u) { bl[i] += gl; br[i] += gr; }
        else               { bl[i] -= gl; br[i] -= gr; }
      }
      a->tph[c] = ph;
      a->vu[c] = (uint8_t)(v * 8);
      continue;
    }

    // General path (noise, envelope, SID-voice/DAC, or Atari ST unipolar mono)
    int v_const = use_env ? (int)(a->evol & 31) : (int)((r4 << 1) | 1u);
    int last_v = v_const;
    for (int i = 0; i < n; i++) {
      ph += inc;
      int v = (use_env && use_ebuf) ? (int)ebuf[i] : v_const;
      last_v = v;
      int tout = ultra ? 1 : (int)((ph >> 16) & 1u);
      int gate = (ton ? tout : 1) & (non ? (int)nbuf[i] : 1);
      int32_t lv = (int32_t)(ay_dac32[v & 31] >> 3);
      if (mono) {
        int32_t sm = gate ? (ultra ? (lv >> 1) : lv) : 0;
        bl[i] += sm; br[i] += sm;
      } else {
        int32_t s = (!ton && !non) ? lv : (gate ? (ultra ? 0 : lv) : -lv);
        if (c == 0)      { bl[i] += s;      br[i] += s >> 2; }
        else if (c == 1) { bl[i] += s >> 1; br[i] += s >> 1; }
        else             { bl[i] += s >> 2; br[i] += s;      }
      }
    }
    a->tph[c] = ph;
    a->vu[c] = (uint8_t)(last_v * 8);
  }
}

// ============================================================================
// 3. YM2612 / OPN2 (Pure-integer 6-ch 4-op FM + 8-bit DAC for Sega Mega Drive)
// ============================================================================
// 256-entry quarter-wave log-sine & 256-entry exp tables (exact Yamaha OPN2 curve, Q8)
static int16_t fm_sin1024[1024];
static uint16_t fm_exp256[256];
static int fm_tabs_ready = 0;

// Pure integer initialization of exact Yamaha FM sine & exp tables (zero float!)
static void fm_init_tables(void) {
  if (fm_tabs_ready) return;
  fm_tabs_ready = 1;
  // Build accurate 256-entry quarter-sine using Bhaskara / cubic integer approximation:
  // sin(pi/2 * t) for t in [0..1] in Q15
  static const int16_t qsin32[33] = {
        0,  1608,  3212,  4808,  6393,  7962,  9512, 11039,
    12539, 14010, 15446, 16846, 18204, 19519, 20787, 22005,
    23170, 24279, 25329, 26319, 27245, 28105, 28898, 29621,
    30273, 30852, 31356, 31785, 32137, 32412, 32609, 32728, 32767
  };
  for (int i = 0; i < 256; i++) {
    int seg = i >> 3;
    int frac = i & 7;
    int32_t v = qsin32[seg] + (((qsin32[seg + 1] - qsin32[seg]) * frac) >> 3);
    fm_sin1024[i] = (int16_t)v;
    fm_sin1024[511 - i] = (int16_t)v;
    fm_sin1024[512 + i] = (int16_t)-v;
    fm_sin1024[1023 - i] = (int16_t)-v;
  }
  // Exact Yamaha OPN/OPN2 exponential attenuation table: 96 dB across 256 entries (idx = atten10 >> 2)
  // 2^(-idx/16) * 32768 -> 6 dB per 16 entries (64 EG steps = 8 TL steps), matching real YM2203/YM2612!
  // Q24 multiplier: round(2^(-1/16) * 16777216) = 16065917 (zero cumulative drift)
  uint64_t cur = 32768ull << 24;
  for (int i = 0; i < 256; i++) {
    fm_exp256[i] = (uint16_t)(cur >> 24);
    cur = (cur * 16065917ull) >> 24;
  }
}

static inline int32_t fm_op_eval(int32_t phase10, int32_t atten10) {
  if (atten10 >= 1024) return 0;
  int32_t s = fm_sin1024[phase10 & 1023];
  int idx = atten10 >> 2;
  return (s * (int32_t)fm_exp256[idx]) >> 17; // -8192..+8192
}

static const uint8_t op_slot_map[4] = { 0, 2, 1, 3 }; // YM2612 reg slot order: S1, S3, S2, S4
static const uint8_t mul_tab[16] = { 1, 2, 4, 6, 8, 10, 12, 14, 16, 18, 20, 22, 24, 26, 28, 30 };

// Authentic Yamaha OPN/OPN2 Detune table (magnitude 0..3 x keycode 0..31)
static const uint8_t fm_dt_tab[4][32] = {
  { 0,0,0,0,0,0,0,0, 0,0,0,0,0,0,0,0, 0,0,0,0,0,0,0,0, 0,0,0,0,0,0,0,0 },
  { 0,0,0,0,1,1,1,1, 1,1,1,1,2,2,2,2, 2,3,3,3,4,4,4,5, 5,6,6,7,8,8,8,8 },
  { 1,1,1,1,2,2,2,2, 2,3,3,3,4,4,4,5, 5,6,6,7,8,8,9,10, 11,12,13,14,16,16,16,16 },
  { 2,2,2,2,2,3,3,3, 4,4,4,5,5,6,6,7, 8,8,9,10,11,12,13,14, 16,17,19,20,22,22,22,22 },
};

static void ym2612_update_inc(vgm_ym2612_t *y, int ci) {
  ym2612_ch_t *c = &y->ch[ci];
  for (int o = 0; o < 4; o++) {
    uint16_t fn = c->fnum;
    uint8_t blk = c->block;
    if (ci == 2 && (y->ch3_mode & 0xC0u) == 0x40u) {
      // OPN/OPN2 Ch3 special-mode register map: op0->0xA9(1), op1->0xAA(2), op2->0xA8(0), op3->0xA2(ch)
      static const int8_t ch3_slot[4] = { 1, 2, 0, -1 };
      int s = ch3_slot[o];
      if (s >= 0) {
        fn = y->ch3_fnum[s];
        blk = y->ch3_block[s];
      }
    }
    uint8_t kc = (uint8_t)(((blk & 7u) << 2) | ((fn >> 9) & 3u));
    c->op[o].kc = kc;
    // Native OPN2 phase increment before MUL + exact Yamaha detune
    int32_t base = (int32_t)(((uint32_t)fn << blk) >> 1);
    uint8_t dt = c->op[o].dt & 7u;
    int32_t dval = (int32_t)fm_dt_tab[dt & 3u][kc];
    if (dt & 4u) base -= dval; else base += dval;
    if (base < 0) base = 0;
    uint64_t inc = ((uint64_t)(uint32_t)base * (uint64_t)y->freq_scale) >> 16;
    inc = (inc * (uint64_t)mul_tab[c->op[o].mul & 15u]) >> 1;
    c->op[o].inc = (uint32_t)inc;
  }
}

void vgm_ym2612_init(vgm_ym2612_t *y, uint32_t clock) {
  fm_init_tables();
  memset(y, 0, sizeof(*y));
  y->clock = clock ? clock : 7670454u;
  // (clock / 144) / VGM_SR in Q16:
  y->freq_scale = (uint32_t)(((uint64_t)y->clock << 16) / (144ull * VGM_SR));
  // Exact Yamaha OPN/OPN2 EG rate = (clock / 432) / VGM_SR in Q16:
  y->eg_step_q16 = (uint32_t)(((uint64_t)y->clock << 16) / (432ull * VGM_SR));
  for (int c = 0; c < 6; c++) {
    y->ch[c].pan = 0xC0u;
    for (int o = 0; o < 4; o++) {
      y->ch[c].op[o].eg_level = 1023;
      y->ch[c].op[o].eg_state = 0;
      y->ch[c].op[o].tl = 127;
    }
  }
}

void vgm_ym2612_dac(vgm_ym2612_t *y, uint8_t val) {
  y->dac_sample = (int16_t)(((int32_t)val - 128) << 6);
  int32_t a = y->dac_sample < 0 ? -y->dac_sample : y->dac_sample;
  uint8_t v = (uint8_t)(a >> 5);
  if (v > y->dac_vu) y->dac_vu = v;
}

void vgm_ym2612_write(vgm_ym2612_t *y, int port, uint8_t reg, uint8_t val) {
  if (port == 0) {
    if (reg == 0x27) {
      y->ch3_mode = val;
      ym2612_update_inc(y, 2);
      return;
    }
    if (reg == 0x28) {
      int ch = val & 7;
      if (ch == 3 || ch == 7) return;
      if (ch > 3) ch -= 1; // 4,5,6 -> 3,4,5
      ym2612_ch_t *c = &y->ch[ch];
      for (int o = 0; o < 4; o++) {
        int on = (val & (0x10u << o)) != 0;
        ym2612_op_t *op = &c->op[o];
        if (on && !op->key) {
          op->key = 1;
          op->phase = 0;
          if (o == 0) { c->fb1 = 0; c->fb2 = 0; }
          op->ssg_inv = (uint8_t)((op->ssg & 0x0Cu) == 0x0Cu);
          int ar_eff = op->ar ? (op->ar * 2 + (op->kc >> (3 - op->ks))) : 0;
          if (ar_eff >= 62) { op->eg_level = 0; op->eg_state = 2; }
          else              { op->eg_state = 1; }
        } else if (!on && op->key) {
          op->key = 0;
          if (op->ssg_inv) { op->eg_level = (512 - op->eg_level) & 1023; op->ssg_inv = 0; }
          op->eg_state = 4;
        }
      }
      return;
    }
    if (reg == 0x2A) { vgm_ym2612_dac(y, val); return; }
    if (reg == 0x2B) { y->dac_en = (val & 0x80u) != 0; return; }
  }

  int base_ch = port ? 3 : 0;
  if (reg >= 0x30 && reg < 0xA0) {
    int ch_off = reg & 3;
    if (ch_off == 3) return;
    int ci = base_ch + ch_off;
    int slot = op_slot_map[(reg >> 2) & 3];
    ym2612_op_t *op = &y->ch[ci].op[slot];
    switch (reg & 0xF0u) {
      case 0x30: op->dt = (val >> 4) & 7u; op->mul = val & 15u; ym2612_update_inc(y, ci); break;
      case 0x40: op->tl = val & 0x7Fu; break;
      case 0x50: op->ks = (val >> 6) & 3u; op->ar = val & 0x1Fu; break;
      case 0x60: op->dr = val & 0x1Fu; break;
      case 0x70: op->sr = val & 0x1Fu; break;
      case 0x80: op->sl = (val >> 4) & 15u; op->rr = val & 15u; break;
      case 0x90: op->ssg = val & 15u; break;
    }
    return;
  }

  if (reg >= 0xA0 && reg <= 0xA2) {
    int ci = base_ch + (reg - 0xA0);
    ym2612_ch_t *c = &y->ch[ci];
    c->fnum = (uint16_t)(((uint16_t)(c->latch_hi & 7u) << 8) | val);
    c->block = (c->latch_hi >> 3) & 7u;
    ym2612_update_inc(y, ci);
  } else if (reg >= 0xA4 && reg <= 0xA6) {
    y->ch[base_ch + (reg - 0xA4)].latch_hi = val;
  } else if (port == 0 && reg >= 0xA8 && reg <= 0xAA) {
    int s = reg - 0xA8;
    y->ch3_fnum[s] = (uint16_t)(((uint16_t)(y->ch3_latch[s] & 7u) << 8) | val);
    y->ch3_block[s] = (y->ch3_latch[s] >> 3) & 7u;
    ym2612_update_inc(y, 2);
  } else if (port == 0 && reg >= 0xAC && reg <= 0xAE) {
    y->ch3_latch[reg - 0xAC] = val;
  } else if (reg >= 0xB0 && reg <= 0xB2) {
    int ci = base_ch + (reg - 0xB0);
    y->ch[ci].alg = val & 7u;
    y->ch[ci].fb = (val >> 3) & 7u;
  } else if (reg >= 0xB4 && reg <= 0xB6) {
    y->ch[base_ch + (reg - 0xB4)].pan = val & 0xC0u;
  }
}

// Authentic Yamaha OPN/OPN2 EG increment patterns (19 rows x 8 steps, verbatim from MAME fm.c)
static const uint8_t fm_eg_inc[19][8] = {
  {0,0,0,0,0,0,0,0}, //  0: rate 0..1 (halted)
  {0,1,0,1,0,1,0,1}, //  1: rate 2..3 / sub 0 (4/8)
  {0,1,0,1,1,1,0,1}, //  2: sub 1 (5/8)
  {0,1,1,1,0,1,1,1}, //  3: sub 2 (6/8)
  {0,1,1,1,1,1,1,1}, //  4: sub 3 (7/8)
  {1,1,1,1,1,1,1,1}, //  5: rate 48
  {1,1,1,2,1,1,1,2}, //  6: rate 49
  {1,2,1,2,1,2,1,2}, //  7: rate 50
  {1,2,2,2,1,2,2,2}, //  8: rate 51
  {2,2,2,2,2,2,2,2}, //  9: rate 52
  {2,2,2,4,2,2,2,4}, // 10: rate 53
  {2,4,2,4,2,4,2,4}, // 11: rate 54
  {2,4,4,4,2,4,4,4}, // 12: rate 55
  {4,4,4,4,4,4,4,4}, // 13: rate 56
  {4,4,4,8,4,4,4,8}, // 14: rate 57
  {4,8,4,8,4,8,4,8}, // 15: rate 58
  {4,8,8,8,4,8,8,8}, // 16: rate 59
  {8,8,8,8,8,8,8,8}, // 17: rate 60..63
  {0,0,0,0,0,0,0,0},
};

static void ym2612_eg_step(ym2612_op_t *op, uint32_t eg_cnt) {
  // Authentic Yamaha Decay->Sustain check BEFORE stepping (critical when SL==0!)
  if (op->eg_state == 2) {
    int sl_lvl = (op->sl == 15) ? 992 : ((int)op->sl << 5);
    if (op->eg_level >= sl_lvl) op->eg_state = 3;
  }
  int ksr = (int)(op->kc >> (3 - op->ks));
  int rate = 0;
  switch (op->eg_state) {
    case 1: rate = op->ar ? (op->ar * 2 + ksr) : 0; break;
    case 2: rate = op->dr ? (op->dr * 2 + ksr) : 0; break;
    case 3: rate = op->sr ? (op->sr * 2 + ksr) : 0; break;
    case 4: rate = op->rr * 4 + 2 + ksr; break;
    default: return;
  }
  if (rate <= 1) return;
  if (rate > 63) rate = 63;

  int shift, row;
  if (rate < 48) {
    shift = 11 - (rate >> 2);
    row = (rate < 4) ? 1 : (1 + (rate & 3));
  } else {
    shift = 0;
    row = (rate >= 60) ? 17 : (5 + (rate - 48));
  }
  if ((eg_cnt & ((1u << shift) - 1u)) != 0) return;
  int inc = fm_eg_inc[row][(eg_cnt >> shift) & 7u];
  if (inc == 0) return;

  if (op->eg_state == 1) {
    if (rate >= 62) { op->eg_level = 0; op->eg_state = 2; return; }
    // Exact Yamaha exponential attack curve
    int step = ((~op->eg_level * inc) >> 4);
    op->eg_level += step;
    if (op->eg_level <= 0) { op->eg_level = 0; op->eg_state = 2; }
  } else {
    // SSG-EG runs 4x faster during decay/sustain
    if ((op->ssg & 8u) && op->eg_state != 4) inc <<= 2;
    op->eg_level += inc;
    if (op->eg_state == 2) {
      int sl_lvl = (op->sl == 15) ? 992 : ((int)op->sl << 5);
      if (op->eg_level >= sl_lvl) op->eg_state = 3;
    }
    if ((op->ssg & 8u) && op->eg_state != 4 && op->eg_level >= 512) {
      if (op->ssg & 1u) { // Hold
        if (op->ssg & 2u) op->ssg_inv ^= 1u;
        op->eg_level = 512;
      } else {            // Repeat
        if (op->ssg & 2u) op->ssg_inv ^= 1u;
        op->eg_level = 0;
        op->eg_state = (op->ar >= 31) ? 2 : 1;
      }
      return;
    }
    if (op->eg_level >= 1023) {
      op->eg_level = 1023;
      if (op->eg_state == 4) op->eg_state = 0;
    }
  }
}

__attribute__((noinline))
void vgm_ym2612_step(vgm_ym2612_t *y, int32_t *ol, int32_t *or_) {
  y->eg_cnt++;
  int eg_tick = (y->eg_cnt & 3u) == 0;
  uint32_t eg_c = y->eg_cnt >> 2;
  int32_t sl = 0, sr = 0;

  for (int ci = 0; ci < 6; ci++) {
    ym2612_ch_t *c = &y->ch[ci];
    if (ci == 5 && y->dac_en) {
      int32_t d = y->dac_sample;
      c->last_out = (int16_t)d;
      if (c->pan & 0x80u) sl += d;
      if (c->pan & 0x40u) sr += d;
      c->vu = y->dac_vu;
      if (eg_tick && (eg_c & 63u) == 0 && y->dac_vu > 4) y->dac_vu -= 4;
      continue;
    }

    int any_active = 0;
    for (int o = 0; o < 4; o++) {
      if (c->op[o].eg_state != 0) {
        any_active = 1;
        if (eg_tick) ym2612_eg_step(&c->op[o], eg_c);
      }
    }
    if (!any_active) {
      c->last_out = 0;
      c->vu = 0;
      continue;
    }

    // Advance phases
    for (int o = 0; o < 4; o++) c->op[o].phase += c->op[o].inc;

    // Operator 1 with self-feedback
    int32_t fb_mod = c->fb ? ((c->fb1 + c->fb2) >> (10 - c->fb)) : 0;
    int32_t o0 = fm_op_eval((int32_t)(c->op[0].phase >> 10) + fb_mod,
                            c->op[0].eg_level + ((int32_t)c->op[0].tl << 3));
    c->fb2 = c->fb1;
    c->fb1 = o0;

    int32_t m0 = o0 >> 2; // modulation depth
    int32_t o1, o2, o3, out = 0;
    switch (c->alg) {
      case 0: // 1->2->3->4
        o1 = fm_op_eval((int32_t)(c->op[1].phase >> 10) + m0,        c->op[1].eg_level + ((int32_t)c->op[1].tl << 3));
        o2 = fm_op_eval((int32_t)(c->op[2].phase >> 10) + (o1 >> 2), c->op[2].eg_level + ((int32_t)c->op[2].tl << 3));
        o3 = fm_op_eval((int32_t)(c->op[3].phase >> 10) + (o2 >> 2), c->op[3].eg_level + ((int32_t)c->op[3].tl << 3));
        out = o3;
        break;
      case 1: // (1+2)->3->4
        o1 = fm_op_eval((int32_t)(c->op[1].phase >> 10),                   c->op[1].eg_level + ((int32_t)c->op[1].tl << 3));
        o2 = fm_op_eval((int32_t)(c->op[2].phase >> 10) + ((o0 + o1)>>2),  c->op[2].eg_level + ((int32_t)c->op[2].tl << 3));
        o3 = fm_op_eval((int32_t)(c->op[3].phase >> 10) + (o2 >> 2),       c->op[3].eg_level + ((int32_t)c->op[3].tl << 3));
        out = o3;
        break;
      case 2: // (1 + (2->3)) -> 4
        o1 = fm_op_eval((int32_t)(c->op[1].phase >> 10),                   c->op[1].eg_level + ((int32_t)c->op[1].tl << 3));
        o2 = fm_op_eval((int32_t)(c->op[2].phase >> 10) + (o1 >> 2),       c->op[2].eg_level + ((int32_t)c->op[2].tl << 3));
        o3 = fm_op_eval((int32_t)(c->op[3].phase >> 10) + ((o0 + o2)>>2),  c->op[3].eg_level + ((int32_t)c->op[3].tl << 3));
        out = o3;
        break;
      case 3: // ((1->2) + 3) -> 4
        o1 = fm_op_eval((int32_t)(c->op[1].phase >> 10) + m0,              c->op[1].eg_level + ((int32_t)c->op[1].tl << 3));
        o2 = fm_op_eval((int32_t)(c->op[2].phase >> 10),                   c->op[2].eg_level + ((int32_t)c->op[2].tl << 3));
        o3 = fm_op_eval((int32_t)(c->op[3].phase >> 10) + ((o1 + o2)>>2),  c->op[3].eg_level + ((int32_t)c->op[3].tl << 3));
        out = o3;
        break;
      case 4: // (1->2) + (3->4)
        o1 = fm_op_eval((int32_t)(c->op[1].phase >> 10) + m0,        c->op[1].eg_level + ((int32_t)c->op[1].tl << 3));
        o2 = fm_op_eval((int32_t)(c->op[2].phase >> 10),             c->op[2].eg_level + ((int32_t)c->op[2].tl << 3));
        o3 = fm_op_eval((int32_t)(c->op[3].phase >> 10) + (o2 >> 2), c->op[3].eg_level + ((int32_t)c->op[3].tl << 3));
        out = (o1 + o3) >> 1;
        break;
      case 5: // 1->(2+3+4)
        o1 = fm_op_eval((int32_t)(c->op[1].phase >> 10) + m0, c->op[1].eg_level + ((int32_t)c->op[1].tl << 3));
        o2 = fm_op_eval((int32_t)(c->op[2].phase >> 10) + m0, c->op[2].eg_level + ((int32_t)c->op[2].tl << 3));
        o3 = fm_op_eval((int32_t)(c->op[3].phase >> 10) + m0, c->op[3].eg_level + ((int32_t)c->op[3].tl << 3));
        out = (o1 + o2 + o3) >> 1;
        break;
      case 6: // (1->2) + 3 + 4
        o1 = fm_op_eval((int32_t)(c->op[1].phase >> 10) + m0, c->op[1].eg_level + ((int32_t)c->op[1].tl << 3));
        o2 = fm_op_eval((int32_t)(c->op[2].phase >> 10),      c->op[2].eg_level + ((int32_t)c->op[2].tl << 3));
        o3 = fm_op_eval((int32_t)(c->op[3].phase >> 10),      c->op[3].eg_level + ((int32_t)c->op[3].tl << 3));
        out = (o1 + o2 + o3) >> 1;
        break;
      default: // 7: 1 + 2 + 3 + 4
        o1 = fm_op_eval((int32_t)(c->op[1].phase >> 10), c->op[1].eg_level + ((int32_t)c->op[1].tl << 3));
        o2 = fm_op_eval((int32_t)(c->op[2].phase >> 10), c->op[2].eg_level + ((int32_t)c->op[2].tl << 3));
        o3 = fm_op_eval((int32_t)(c->op[3].phase >> 10), c->op[3].eg_level + ((int32_t)c->op[3].tl << 3));
        out = (o0 + o1 + o2 + o3) >> 2;
        break;
    }

    c->last_out = (int16_t)out;
    if (c->pan & 0x80u) sl += out;
    if (c->pan & 0x40u) sr += out;
    int32_t a = out < 0 ? -out : out;
    uint8_t nv = (uint8_t)(a > 7650 ? 255 : (a / 30));
    if (nv > c->vu) c->vu = nv;
    else if (eg_tick && (eg_c & 31u) == 0 && c->vu > 4) c->vu -= 4;
  }

  *ol += sl;
  *or_ += sr;
}

// Fast bit-exact block advance for YM2612 EG over ticks [t_start .. t_end].
// Hoists rate/shift/row out of the per-tick loop and jumps directly by (1 << shift).
static void ym2612_eg_advance(ym2612_op_t *op, uint32_t t_start, uint32_t t_end) {
  int ksr = (int)(op->kc >> (3 - op->ks));
  uint32_t t = t_start;
  while (t <= t_end && op->eg_state != 0) {
    uint8_t st = op->eg_state;
    int rate = 0;
    switch (st) {
      case 1: rate = op->ar ? (op->ar * 2 + ksr) : 0; break;
      case 2: rate = op->dr ? (op->dr * 2 + ksr) : 0; break;
      case 3: rate = op->sr ? (op->sr * 2 + ksr) : 0; break;
      case 4: rate = op->rr * 4 + 2 + ksr; break;
      default: return;
    }
    if (rate <= 1) return;
    if (rate > 63) rate = 63;

    int shift, row;
    if (rate < 48) {
      shift = 11 - (rate >> 2);
      row = (rate < 4) ? 1 : (1 + (rate & 3));
    } else {
      shift = 0;
      row = (rate >= 60) ? 17 : (5 + (rate - 48));
    }

    uint32_t step = 1u << shift;
    uint32_t mask = step - 1u;
    uint32_t rem = t & mask;
    if (rem) {
      uint32_t add = step - rem;
      if (add > t_end - t) return;
      t += add;
    }

    const uint8_t *inc_row = fm_eg_inc[row];
    if (st == 1) {
      if (rate >= 62) {
        op->eg_level = 0;
        op->eg_state = 2;
        if (t == t_end) return;
        t++;
        continue;
      }
      for (;;) {
        int inc = inc_row[(t >> shift) & 7u];
        if (inc) {
          op->eg_level += ((~op->eg_level * inc) >> 4);
          if (op->eg_level <= 0) {
            op->eg_level = 0;
            op->eg_state = 2;
            if (t == t_end) return;
            t++;
            break;
          }
        }
        if (step > t_end - t) return;
        t += step;
      }
    } else {
      int ssg_on = (op->ssg & 8u) && st != 4;
      int sl_lvl = (op->sl == 15) ? 992 : ((int)op->sl << 5);
      for (;;) {
        int inc = inc_row[(t >> shift) & 7u];
        if (inc) {
          if (ssg_on) inc <<= 2;
          op->eg_level += inc;
          if (st == 2 && op->eg_level >= sl_lvl) {
            op->eg_state = 3;
            if (ssg_on && op->eg_level >= 512) {
              if (op->ssg & 1u) {
                if (op->ssg & 2u) op->ssg_inv ^= 1u;
                op->eg_level = 512;
              } else {
                if (op->ssg & 2u) op->ssg_inv ^= 1u;
                op->eg_level = 0;
                op->eg_state = (op->ar >= 31) ? 2 : 1;
              }
            } else if (op->eg_level >= 1023) {
              op->eg_level = 1023;
            }
            if (t == t_end) return;
            t++;
            break;
          }
          if (ssg_on && op->eg_level >= 512) {
            if (op->ssg & 1u) {
              if (op->ssg & 2u) op->ssg_inv ^= 1u;
              op->eg_level = 512;
            } else {
              if (op->ssg & 2u) op->ssg_inv ^= 1u;
              op->eg_level = 0;
              op->eg_state = (op->ar >= 31) ? 2 : 1;
              if (t == t_end) return;
              t++;
              break;
            }
          } else if (op->eg_level >= 1023) {
            op->eg_level = 1023;
            if (st == 4) {
              op->eg_state = 0;
              return;
            }
          }
        }
        if (step > t_end - t) return;
        t += step;
      }
    }
  }
}

#define FM_OP_BLK(ph, amp) ((fm_sin1024[(ph) & 1023] * (amp)) >> 17)

__attribute__((noinline))
void vgm_ym2612_render(vgm_ym2612_t *y, int32_t *bl, int32_t *br, int n) {
  if (n <= 0) return;
  uint32_t acc = y->eg_acc + y->eg_step_q16 * (uint32_t)n;
  uint32_t ticks = acc >> 16;
  y->eg_acc = acc & 0xFFFFu;
  uint32_t eg0 = y->eg_cnt;
  uint32_t eg1 = eg0 + ticks;
  y->eg_cnt = eg1;
  uint32_t t_start = eg0 + 1u;
  uint32_t t_end   = eg1;
  int32_t chbuf[32];

  for (int ci = 0; ci < 6; ci++) {
    ym2612_ch_t *c = &y->ch[ci];
    if (ci == 5 && y->dac_en) {
      int32_t d = y->dac_sample;
      c->last_out = (int16_t)d;
      if (d) {
        if (c->pan & 0x80u) for (int i = 0; i < n; i++) bl[i] += d;
        if (c->pan & 0x40u) for (int i = 0; i < n; i++) br[i] += d;
      }
      c->vu = y->dac_vu;
      if ((eg1 >> 8) != (eg0 >> 8) && y->dac_vu > 4) y->dac_vu -= 4;
      continue;
    }

    int any_active = 0;
    for (int o = 0; o < 4; o++) {
      if (c->op[o].eg_state != 0) {
        any_active = 1;
        if (ticks) ym2612_eg_advance(&c->op[o], t_start, t_end);
      }
    }
    if (!any_active) {
      c->last_out = 0;
      c->vu = 0;
      continue;
    }

    int32_t a0, a1, a2, a3;
    {
      int32_t lv, att;
      lv = c->op[0].ssg_inv ? ((512 - c->op[0].eg_level) & 1023) : c->op[0].eg_level;
      att = lv + ((int32_t)c->op[0].tl << 3); a0 = (att < 1024) ? (int32_t)fm_exp256[att >> 2] : 0;
      lv = c->op[1].ssg_inv ? ((512 - c->op[1].eg_level) & 1023) : c->op[1].eg_level;
      att = lv + ((int32_t)c->op[1].tl << 3); a1 = (att < 1024) ? (int32_t)fm_exp256[att >> 2] : 0;
      lv = c->op[2].ssg_inv ? ((512 - c->op[2].eg_level) & 1023) : c->op[2].eg_level;
      att = lv + ((int32_t)c->op[2].tl << 3); a2 = (att < 1024) ? (int32_t)fm_exp256[att >> 2] : 0;
      lv = c->op[3].ssg_inv ? ((512 - c->op[3].eg_level) & 1023) : c->op[3].eg_level;
      att = lv + ((int32_t)c->op[3].tl << 3); a3 = (att < 1024) ? (int32_t)fm_exp256[att >> 2] : 0;
    }

    uint32_t p0 = c->op[0].phase, i0 = c->op[0].inc;
    uint32_t p1 = c->op[1].phase, i1 = c->op[1].inc;
    uint32_t p2 = c->op[2].phase, i2 = c->op[2].inc;
    uint32_t p3 = c->op[3].phase, i3 = c->op[3].inc;

    uint8_t pan = c->pan & 0xC0u;
    if (!pan || !(a0 | a1 | a2 | a3)) {
      c->op[0].phase = p0 + i0 * (uint32_t)n;
      c->op[1].phase = p1 + i1 * (uint32_t)n;
      c->op[2].phase = p2 + i2 * (uint32_t)n;
      c->op[3].phase = p3 + i3 * (uint32_t)n;
      c->last_out = 0;
      c->vu = 0;
      continue;
    }

    int32_t fb1 = c->fb1, fb2 = c->fb2;
    int fbsh = c->fb ? (10 - c->fb) : 0;
    int32_t peak = 0, last_out = 0;

    switch (c->alg) {
      case 0:
        for (int i = 0; i < n; i++) {
          p0 += i0; p1 += i1; p2 += i2; p3 += i3;
          int32_t fbm = fbsh ? ((fb1 + fb2) >> fbsh) : 0;
          int32_t o0 = FM_OP_BLK((int32_t)(p0 >> 10) + fbm, a0); fb2 = fb1; fb1 = o0;
          int32_t o1 = FM_OP_BLK((int32_t)(p1 >> 10) + (o0 >> 1), a1);
          int32_t o2 = FM_OP_BLK((int32_t)(p2 >> 10) + (o1 >> 1), a2);
          int32_t out = FM_OP_BLK((int32_t)(p3 >> 10) + (o2 >> 1), a3);
          chbuf[i] = out; last_out = out;
          int32_t av = out < 0 ? -out : out; if (av > peak) peak = av;
        }
        break;
      case 1:
        for (int i = 0; i < n; i++) {
          p0 += i0; p1 += i1; p2 += i2; p3 += i3;
          int32_t fbm = fbsh ? ((fb1 + fb2) >> fbsh) : 0;
          int32_t o0 = FM_OP_BLK((int32_t)(p0 >> 10) + fbm, a0); fb2 = fb1; fb1 = o0;
          int32_t o1 = FM_OP_BLK((int32_t)(p1 >> 10), a1);
          int32_t o2 = FM_OP_BLK((int32_t)(p2 >> 10) + ((o0 + o1) >> 1), a2);
          int32_t out = FM_OP_BLK((int32_t)(p3 >> 10) + (o2 >> 1), a3);
          chbuf[i] = out; last_out = out;
          int32_t av = out < 0 ? -out : out; if (av > peak) peak = av;
        }
        break;
      case 2:
        for (int i = 0; i < n; i++) {
          p0 += i0; p1 += i1; p2 += i2; p3 += i3;
          int32_t fbm = fbsh ? ((fb1 + fb2) >> fbsh) : 0;
          int32_t o0 = FM_OP_BLK((int32_t)(p0 >> 10) + fbm, a0); fb2 = fb1; fb1 = o0;
          int32_t o1 = FM_OP_BLK((int32_t)(p1 >> 10), a1);
          int32_t o2 = FM_OP_BLK((int32_t)(p2 >> 10) + (o1 >> 1), a2);
          int32_t out = FM_OP_BLK((int32_t)(p3 >> 10) + ((o0 + o2) >> 1), a3);
          chbuf[i] = out; last_out = out;
          int32_t av = out < 0 ? -out : out; if (av > peak) peak = av;
        }
        break;
      case 3:
        for (int i = 0; i < n; i++) {
          p0 += i0; p1 += i1; p2 += i2; p3 += i3;
          int32_t fbm = fbsh ? ((fb1 + fb2) >> fbsh) : 0;
          int32_t o0 = FM_OP_BLK((int32_t)(p0 >> 10) + fbm, a0); fb2 = fb1; fb1 = o0;
          int32_t o1 = FM_OP_BLK((int32_t)(p1 >> 10) + (o0 >> 1), a1);
          int32_t o2 = FM_OP_BLK((int32_t)(p2 >> 10), a2);
          int32_t out = FM_OP_BLK((int32_t)(p3 >> 10) + ((o1 + o2) >> 1), a3);
          chbuf[i] = out; last_out = out;
          int32_t av = out < 0 ? -out : out; if (av > peak) peak = av;
        }
        break;
      case 4:
        for (int i = 0; i < n; i++) {
          p0 += i0; p1 += i1; p2 += i2; p3 += i3;
          int32_t fbm = fbsh ? ((fb1 + fb2) >> fbsh) : 0;
          int32_t o0 = FM_OP_BLK((int32_t)(p0 >> 10) + fbm, a0); fb2 = fb1; fb1 = o0;
          int32_t o1 = FM_OP_BLK((int32_t)(p1 >> 10) + (o0 >> 1), a1);
          int32_t o2 = FM_OP_BLK((int32_t)(p2 >> 10), a2);
          int32_t o3 = FM_OP_BLK((int32_t)(p3 >> 10) + (o2 >> 1), a3);
          int32_t out = o1 + o3;
          if (out > 10240) out = 10240; else if (out < -10240) out = -10240;
          chbuf[i] = out; last_out = out;
          int32_t av = out < 0 ? -out : out; if (av > peak) peak = av;
        }
        break;
      case 5:
        for (int i = 0; i < n; i++) {
          p0 += i0; p1 += i1; p2 += i2; p3 += i3;
          int32_t fbm = fbsh ? ((fb1 + fb2) >> fbsh) : 0;
          int32_t o0 = FM_OP_BLK((int32_t)(p0 >> 10) + fbm, a0); fb2 = fb1; fb1 = o0;
          int32_t m0 = o0 >> 1;
          int32_t o1 = FM_OP_BLK((int32_t)(p1 >> 10) + m0, a1);
          int32_t o2 = FM_OP_BLK((int32_t)(p2 >> 10) + m0, a2);
          int32_t o3 = FM_OP_BLK((int32_t)(p3 >> 10) + m0, a3);
          int32_t out = o1 + o2 + o3;
          if (out > 10240) out = 10240; else if (out < -10240) out = -10240;
          chbuf[i] = out; last_out = out;
          int32_t av = out < 0 ? -out : out; if (av > peak) peak = av;
        }
        break;
      case 6:
        for (int i = 0; i < n; i++) {
          p0 += i0; p1 += i1; p2 += i2; p3 += i3;
          int32_t fbm = fbsh ? ((fb1 + fb2) >> fbsh) : 0;
          int32_t o0 = FM_OP_BLK((int32_t)(p0 >> 10) + fbm, a0); fb2 = fb1; fb1 = o0;
          int32_t o1 = FM_OP_BLK((int32_t)(p1 >> 10) + (o0 >> 1), a1);
          int32_t o2 = FM_OP_BLK((int32_t)(p2 >> 10), a2);
          int32_t o3 = FM_OP_BLK((int32_t)(p3 >> 10), a3);
          int32_t out = o1 + o2 + o3;
          if (out > 10240) out = 10240; else if (out < -10240) out = -10240;
          chbuf[i] = out; last_out = out;
          int32_t av = out < 0 ? -out : out; if (av > peak) peak = av;
        }
        break;
      default:
        for (int i = 0; i < n; i++) {
          p0 += i0; p1 += i1; p2 += i2; p3 += i3;
          int32_t fbm = fbsh ? ((fb1 + fb2) >> fbsh) : 0;
          int32_t o0 = FM_OP_BLK((int32_t)(p0 >> 10) + fbm, a0); fb2 = fb1; fb1 = o0;
          int32_t o1 = FM_OP_BLK((int32_t)(p1 >> 10), a1);
          int32_t o2 = FM_OP_BLK((int32_t)(p2 >> 10), a2);
          int32_t o3 = FM_OP_BLK((int32_t)(p3 >> 10), a3);
          int32_t out = o0 + o1 + o2 + o3;
          if (out > 10240) out = 10240; else if (out < -10240) out = -10240;
          chbuf[i] = out; last_out = out;
          int32_t av = out < 0 ? -out : out; if (av > peak) peak = av;
        }
        break;
    }

    c->op[0].phase = p0; c->op[1].phase = p1; c->op[2].phase = p2; c->op[3].phase = p3;
    c->fb1 = fb1; c->fb2 = fb2;
    c->last_out = (int16_t)last_out;

    if (pan == 0xC0u) {
      for (int i = 0; i < n; i++) { int32_t v = chbuf[i]; bl[i] += v; br[i] += v; }
    } else if (pan & 0x80u) {
      for (int i = 0; i < n; i++) bl[i] += chbuf[i];
    } else {
      for (int i = 0; i < n; i++) br[i] += chbuf[i];
    }

    uint8_t nv = (uint8_t)(peak > 8160 ? 255 : (peak >> 5));
    if (nv > c->vu) c->vu = nv;
    else if (c->vu > 4) c->vu -= 4;
    else c->vu = 0;
  }
}

// ============================================================================
// 4. YM2413 / OPLL -> Nuked OPL3 patch mapper (authentic 15 ROM patches + user)
// ============================================================================
static const uint8_t opll_rom_patches[16][8] = {
  { 0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00 }, // 0: User
  { 0x61,0x61,0x1E,0x17,0xF0,0x7F,0x00,0x17 }, // 1: Violin
  { 0x13,0x41,0x16,0x0E,0xFD,0xF4,0x23,0x23 }, // 2: Guitar
  { 0x03,0x01,0x9A,0x04,0xF3,0xF3,0x13,0xF3 }, // 3: Piano
  { 0x11,0x61,0x0E,0x07,0xFA,0x64,0x70,0x17 }, // 4: Flute
  { 0x22,0x21,0x1E,0x06,0xF0,0x76,0x00,0x28 }, // 5: Clarinet
  { 0x21,0x22,0x16,0x05,0xF0,0x71,0x00,0x18 }, // 6: Oboe
  { 0x21,0x61,0x1D,0x07,0x82,0x80,0x17,0x17 }, // 7: Trumpet
  { 0x23,0x21,0x2D,0x16,0x90,0x90,0x00,0x07 }, // 8: Organ
  { 0x21,0x61,0x1B,0x06,0x64,0x65,0x10,0x17 }, // 9: Horn
  { 0x21,0x61,0x0B,0x18,0x85,0xF0,0x81,0x07 }, // 10: Synthesizer
  { 0x23,0x01,0x83,0x11,0xFA,0xF0,0x17,0xF7 }, // 11: Harpsichord
  { 0x97,0xC1,0x20,0x07,0xFF,0xF4,0x22,0x22 }, // 12: Vibraphone
  { 0x61,0x00,0x0C,0x05,0xC2,0xF6,0x40,0x44 }, // 13: Synth Bass
  { 0x01,0x01,0x56,0x03,0x94,0xC2,0x03,0x12 }, // 14: Acoustic Bass
  { 0x21,0x01,0x89,0x03,0xF1,0xE4,0xF0,0x23 }, // 15: Electric Guitar
};

static const uint8_t opl2_mod_off[9] = { 0x00,0x01,0x02, 0x08,0x09,0x0A, 0x10,0x11,0x12 };
static const uint8_t opl2_car_off[9] = { 0x03,0x04,0x05, 0x0B,0x0C,0x0D, 0x13,0x14,0x15 };

static inline void opll_out(fast_opl_t *opl, uint16_t reg, uint8_t val) {
  if (opl) fast_opl_write(opl, reg, val);
  else     R_OPL_REG = (((uint32_t)(reg & 0x1FFu)) << 8) | (uint32_t)val;
}

static const uint8_t opll_rhy_patches[3][8] = {
  { 0x01,0x01,0x18,0x0F,0xDF,0xF8,0x6A,0x6D }, // Ch 6: Bass Drum (BD)
  { 0x01,0x01,0x00,0x00,0xC8,0xD8,0xA7,0x68 }, // Ch 7: Hi-Hat (mod) + Snare Drum (car)
  { 0x05,0x01,0x00,0x00,0xF8,0xAA,0x59,0x55 }, // Ch 8: Tom-Tom (mod) + Top Cymbal (car)
};

static void opll_apply_patch(vgm_opll_map_t *m, fast_opl_t *opl, int ch) {
  uint8_t mo = opl2_mod_off[ch];
  uint8_t co = opl2_car_off[ch];
  if ((m->rhythm & 0x20u) && ch >= 6) {
    // Authentic YM2413 OPLL rhythm mode: 0x36=BD vol, 0x37=HH(hi)/SD(lo), 0x38=TOM(hi)/CYM(lo)
    const uint8_t *p = opll_rhy_patches[ch - 6];
    int mod_vol = (ch == 6) ? (p[2] & 0x3F) : (((m->inst_vol[ch] >> 4) & 15) << 2);
    int car_vol = (m->inst_vol[ch] & 15) << 2;
    opll_out(opl, (uint16_t)(0x20 + mo), p[0]);
    opll_out(opl, (uint16_t)(0x20 + co), p[1]);
    opll_out(opl, (uint16_t)(0x40 + mo), (uint8_t)mod_vol);
    opll_out(opl, (uint16_t)(0x40 + co), (uint8_t)car_vol);
    opll_out(opl, (uint16_t)(0x60 + mo), p[4]);
    opll_out(opl, (uint16_t)(0x60 + co), p[5]);
    opll_out(opl, (uint16_t)(0x80 + mo), p[6]);
    opll_out(opl, (uint16_t)(0x80 + co), p[7]);
    opll_out(opl, (uint16_t)(0xE0 + mo), 0);
    opll_out(opl, (uint16_t)(0xE0 + co), 0);
    opll_out(opl, (uint16_t)(0xC0 + ch), (uint8_t)(0x30u | ((p[3] & 7u) << 1)));
    return;
  }
  int inst = (m->inst_vol[ch] >> 4) & 15;
  int vol  = m->inst_vol[ch] & 15;
  const uint8_t *p = (inst == 0) ? m->user_patch : opll_rom_patches[inst];

  opll_out(opl, (uint16_t)(0x20 + mo), p[0]);
  opll_out(opl, (uint16_t)(0x20 + co), p[1]);
  opll_out(opl, (uint16_t)(0x40 + mo), p[2]);
  opll_out(opl, (uint16_t)(0x40 + co), (uint8_t)((p[3] & 0xC0u) | (vol << 2)));
  opll_out(opl, (uint16_t)(0x60 + mo), p[4]);
  opll_out(opl, (uint16_t)(0x60 + co), p[5]);
  opll_out(opl, (uint16_t)(0x80 + mo), p[6]);
  opll_out(opl, (uint16_t)(0x80 + co), p[7]);
  opll_out(opl, (uint16_t)(0xE0 + mo), (p[3] & 0x08u) ? 1 : 0);
  opll_out(opl, (uint16_t)(0xE0 + co), (p[3] & 0x10u) ? 1 : 0);
  opll_out(opl, (uint16_t)(0xC0 + ch), (uint8_t)(0x30u | ((p[3] & 7u) << 1)));
}

void vgm_opll_init(vgm_opll_map_t *m, fast_opl_t *opl) {
  memset(m, 0, sizeof(*m));
  if (opl) fast_opl_reset(opl);
  opll_out(opl, 0x01, 0x20); // enable OPL2 waveform select for OPLL half-sine patches
  for (int c = 0; c < 9; c++) opll_apply_patch(m, opl, c);
}

void vgm_opll_write(vgm_opll_map_t *m, fast_opl_t *opl, uint8_t reg, uint8_t val) {
  if (reg < 8) {
    m->user_patch[reg] = val;
    for (int c = 0; c < 9; c++)
      if ((m->inst_vol[c] >> 4) == 0 && !((m->rhythm & 0x20u) && c >= 6)) opll_apply_patch(m, opl, c);
  } else if (reg == 0x0E) {
    uint8_t prev = m->rhythm;
    m->rhythm = val;
    if ((prev ^ val) & 0x20u) {
      for (int c = 6; c < 9; c++) opll_apply_patch(m, opl, c);
    }
    opll_out(opl, 0xBD, (uint8_t)(val & 0x3Fu));
  } else if (reg >= 0x10 && reg <= 0x18) {
    int c = reg - 0x10;
    m->fnum_lo[c] = val;
    uint16_t fn = (uint16_t)(((uint16_t)(m->fnum_hi[c] & 1u) << 8) | val) << 1;
    uint8_t blk = (m->fnum_hi[c] >> 1) & 7u;
    uint8_t kon = (m->fnum_hi[c] & 0x10u) ? 0x20u : 0u;
    opll_out(opl, (uint16_t)(0xA0 + c), (uint8_t)(fn & 0xFFu));
    opll_out(opl, (uint16_t)(0xB0 + c), (uint8_t)(kon | (blk << 2) | ((fn >> 8) & 3u)));
  } else if (reg >= 0x20 && reg <= 0x28) {
    int c = reg - 0x20;
    m->fnum_hi[c] = val;
    uint16_t fn = (uint16_t)(((uint16_t)(val & 1u) << 8) | m->fnum_lo[c]) << 1;
    uint8_t blk = (val >> 1) & 7u;
    uint8_t kon = (val & 0x10u) ? 0x20u : 0u;
    opll_out(opl, (uint16_t)(0xA0 + c), (uint8_t)(fn & 0xFFu));
    opll_out(opl, (uint16_t)(0xB0 + c), (uint8_t)(kon | (blk << 2) | ((fn >> 8) & 3u)));
    int vol = 15 - (m->inst_vol[c] & 15);
    m->vu[c] = kon ? (uint8_t)(vol * 17) : (uint8_t)(m->vu[c] >> 1);
  } else if (reg >= 0x30 && reg <= 0x38) {
    int c = reg - 0x30;
    m->inst_vol[c] = val;
    opll_apply_patch(m, opl, c);
    if (m->fnum_hi[c] & 0x10u) m->vu[c] = (uint8_t)((15 - (val & 15)) * 17);
  }
}

// ============================================================================
// 5. Game Boy DMG (2 Pulse + Wave + Noise + Stereo NR51)
// ============================================================================
static const uint8_t gb_duty[4] = { 0x01, 0x81, 0x87, 0x7E };

void vgm_gb_init(vgm_gb_t *g) {
  memset(g, 0, sizeof(*g));
  g->lfsr = 0x7FFFu;
  g->regs[0x15] = 0xFFu; // NR51 all L+R
  g->regs[0x16] = 0x80u; // NR52 power on
}

void vgm_gb_write(vgm_gb_t *g, uint8_t reg, uint8_t val) {
  if (reg >= 64) return;
  g->regs[reg] = val;
  // VGM GB reg offset: 0x00 = NR10 ($FF10) .. 0x16 = NR52 ($FF26), 0x20..0x2F = Wave RAM
  if (reg == 0x04 && (val & 0x80u)) { g->on[0] = 1; g->vol[0] = g->regs[0x02] >> 4; g->env_cnt[0] = 0; }
  if (reg == 0x09 && (val & 0x80u)) { g->on[1] = 1; g->vol[1] = g->regs[0x07] >> 4; g->env_cnt[1] = 0; }
  if (reg == 0x0E && (val & 0x80u)) { g->on[2] = (g->regs[0x0A] & 0x80u) != 0; }
  if (reg == 0x13 && (val & 0x80u)) { g->on[3] = 1; g->vol[3] = g->regs[0x11] >> 4; g->lfsr = 0x7FFFu; g->env_cnt[3] = 0; }
  if (reg == 0x02 && (val & 0xF8u) == 0) g->on[0] = 0;
  if (reg == 0x07 && (val & 0xF8u) == 0) g->on[1] = 0;
  if (reg == 0x0A && !(val & 0x80u)) g->on[2] = 0;
  if (reg == 0x11 && (val & 0xF8u) == 0) g->on[3] = 0;
}

__attribute__((noinline))
void vgm_gb_step(vgm_gb_t *g, int32_t *ol, int32_t *or_) {
  if (!(g->regs[0x16] & 0x80u)) return;
  // Envelope tick at 64 Hz (VGM_SR / 64 = 375 samples)
  g->frame_acc++;
  if (g->frame_acc >= (VGM_SR / 64u)) {
    g->frame_acc = 0;
    static const uint8_t env_reg[4] = { 0x02, 0x07, 0xFF, 0x11 };
    for (int c = 0; c < 4; c++) {
      if (c == 2 || !g->on[c]) continue;
      uint8_t er = g->regs[env_reg[c]];
      uint8_t per = er & 7u;
      if (per && ++g->env_cnt[c] >= per) {
        g->env_cnt[c] = 0;
        if (er & 8u) { if (g->vol[c] < 15) g->vol[c]++; }
        else         { if (g->vol[c] > 0) g->vol[c]--; }
      }
    }
  }

  int32_t ch_s[4] = { 0, 0, 0, 0 };
  // Ch 0 & Ch 1: Pulse
  for (int c = 0; c < 2; c++) {
    if (!g->on[c] || !g->vol[c]) { g->vu[c] = 0; continue; }
    int base = c ? 0x06 : 0x01;
    uint32_t fr = (uint32_t)g->regs[base + 2] | (((uint32_t)g->regs[base + 3] & 7u) << 8);
    uint32_t div = 2048u - fr;
    if (div < 1u) div = 1u;
    // Freq = 131072 / div Hz -> 8 duty steps: inc = (131072 * 8 / div) * 2^24 / 44100
    uint32_t inc = (uint32_t)((131072ull << 24) / ((uint64_t)div * VGM_SR));
    g->ph[c] += inc;
    int bit = (gb_duty[g->regs[base] >> 6] >> ((g->ph[c] >> 21) & 7u)) & 1;
    ch_s[c] = (bit ? 1 : -1) * (int32_t)g->vol[c] * 240;
    g->vu[c] = (uint8_t)(g->vol[c] * 17);
  }
  // Ch 2: Wave
  if (g->on[2] && (g->regs[0x0C] & 0x60u)) {
    uint32_t fr = (uint32_t)g->regs[0x0D] | (((uint32_t)g->regs[0x0E] & 7u) << 8);
    uint32_t div = 2048u - fr;
    if (div < 1u) div = 1u;
    uint32_t inc = (uint32_t)((65536ull << 24) / ((uint64_t)div * VGM_SR));
    g->ph[2] += inc;
    int idx = (int)((g->ph[2] >> 19) & 31u);
    uint8_t b = g->regs[0x20 + (idx >> 1)];
    int s4 = (idx & 1) ? (b & 15) : (b >> 4);
    int sh = ((g->regs[0x0C] >> 5) & 3u) - 1;
    ch_s[2] = ((s4 - 8) << 9) >> sh;
    g->vu[2] = (uint8_t)(220 >> sh);
  } else {
    g->vu[2] = 0;
  }
  // Ch 3: Noise
  if (g->on[3] && g->vol[3]) {
    uint8_t nr43 = g->regs[0x12];
    uint32_t s = nr43 >> 4;
    uint32_t r = nr43 & 7u;
    uint32_t div = (r ? (r * 16u) : 8u) << s;
    if (div < 8u) div = 8u;
    uint32_t inc = (uint32_t)((4194304ull << 16) / ((uint64_t)div * VGM_SR));
    g->ph[3] += inc;
    while (g->ph[3] >= 0x10000u) {
      g->ph[3] -= 0x10000u;
      uint16_t fb = (uint16_t)((g->lfsr ^ (g->lfsr >> 1)) & 1u);
      g->lfsr = (uint16_t)((g->lfsr >> 1) | (fb << 14));
      if (nr43 & 8u) g->lfsr = (uint16_t)((g->lfsr & ~0x40u) | (fb << 6));
    }
    ch_s[3] = ((g->lfsr & 1u) ? -1 : 1) * (int32_t)g->vol[3] * 240;
    g->vu[3] = (uint8_t)(g->vol[3] * 17);
  } else {
    g->vu[3] = 0;
  }

  uint8_t pan = g->regs[0x15];
  int32_t sl = 0, sr = 0;
  for (int c = 0; c < 4; c++) {
    if (pan & (0x10u << c)) sl += ch_s[c];
    if (pan & (0x01u << c)) sr += ch_s[c];
  }
  *ol += sl;
  *or_ += sr;
}

__attribute__((noinline))
void vgm_gb_render(vgm_gb_t *g, int32_t *bl, int32_t *br, int n) {
  if (n <= 0 || !(g->regs[0x16] & 0x80u)) return;
  // Precompute per-block phase increments once instead of 64-bit div per sample!
  uint32_t inc0 = 0, inc1 = 0, inc2 = 0, inc3 = 0;
  uint8_t d0 = gb_duty[g->regs[0x01] >> 6];
  uint8_t d1 = gb_duty[g->regs[0x06] >> 6];
  if (g->on[0] && g->vol[0]) {
    uint32_t fr = (uint32_t)g->regs[0x03] | (((uint32_t)g->regs[0x04] & 7u) << 8);
    uint32_t div = 2048u - fr; if (div < 1u) div = 1u;
    inc0 = (uint32_t)((131072ull << 24) / ((uint64_t)div * VGM_SR));
  }
  if (g->on[1] && g->vol[1]) {
    uint32_t fr = (uint32_t)g->regs[0x08] | (((uint32_t)g->regs[0x09] & 7u) << 8);
    uint32_t div = 2048u - fr; if (div < 1u) div = 1u;
    inc1 = (uint32_t)((131072ull << 24) / ((uint64_t)div * VGM_SR));
  }
  int w_on = g->on[2] && (g->regs[0x0C] & 0x60u);
  int w_sh = w_on ? (((g->regs[0x0C] >> 5) & 3u) - 1) : 0;
  if (w_on) {
    uint32_t fr = (uint32_t)g->regs[0x0D] | (((uint32_t)g->regs[0x0E] & 7u) << 8);
    uint32_t div = 2048u - fr; if (div < 1u) div = 1u;
    inc2 = (uint32_t)((65536ull << 24) / ((uint64_t)div * VGM_SR));
  }
  uint8_t nr43 = g->regs[0x12];
  if (g->on[3] && g->vol[3]) {
    uint32_t s = nr43 >> 4, r = nr43 & 7u;
    uint32_t div = (r ? (r * 16u) : 8u) << s; if (div < 8u) div = 8u;
    inc3 = (uint32_t)((4194304ull << 16) / ((uint64_t)div * VGM_SR));
  }
  uint8_t pan = g->regs[0x15];
  uint32_t ph0 = g->ph[0], ph1 = g->ph[1], ph2 = g->ph[2], ph3 = g->ph[3];
  uint16_t lfsr = g->lfsr;
  int32_t v0 = g->on[0] ? (int32_t)g->vol[0] * 240 : 0;
  int32_t v1 = g->on[1] ? (int32_t)g->vol[1] * 240 : 0;
  int32_t v3 = g->on[3] ? (int32_t)g->vol[3] * 240 : 0;

  for (int i = 0; i < n; i++) {
    if (++g->frame_acc >= (VGM_SR / 64u)) {
      g->frame_acc = 0;
      static const uint8_t env_reg[4] = { 0x02, 0x07, 0xFF, 0x11 };
      for (int c = 0; c < 4; c++) {
        if (c == 2 || !g->on[c]) continue;
        uint8_t er = g->regs[env_reg[c]];
        uint8_t per = er & 7u;
        if (per && ++g->env_cnt[c] >= per) {
          g->env_cnt[c] = 0;
          if (er & 8u) { if (g->vol[c] < 15) g->vol[c]++; }
          else         { if (g->vol[c] > 0) g->vol[c]--; }
        }
      }
      v0 = g->on[0] ? (int32_t)g->vol[0] * 240 : 0;
      v1 = g->on[1] ? (int32_t)g->vol[1] * 240 : 0;
      v3 = g->on[3] ? (int32_t)g->vol[3] * 240 : 0;
    }
    int32_t sl = 0, sr = 0;
    if (v0) {
      ph0 += inc0;
      int32_t s = ((d0 >> ((ph0 >> 21) & 7u)) & 1) ? v0 : -v0;
      if (pan & 0x10u) sl += s;
      if (pan & 0x01u) sr += s;
    }
    if (v1) {
      ph1 += inc1;
      int32_t s = ((d1 >> ((ph1 >> 21) & 7u)) & 1) ? v1 : -v1;
      if (pan & 0x20u) sl += s;
      if (pan & 0x02u) sr += s;
    }
    if (w_on) {
      ph2 += inc2;
      int idx = (int)((ph2 >> 19) & 31u);
      uint8_t b = g->regs[0x20 + (idx >> 1)];
      int s4 = (idx & 1) ? (b & 15) : (b >> 4);
      int32_t s = ((s4 - 8) << 9) >> w_sh;
      if (pan & 0x40u) sl += s;
      if (pan & 0x04u) sr += s;
    }
    if (v3) {
      ph3 += inc3;
      while (ph3 >= 0x10000u) {
        ph3 -= 0x10000u;
        uint16_t fb = (uint16_t)((lfsr ^ (lfsr >> 1)) & 1u);
        lfsr = (uint16_t)((lfsr >> 1) | (fb << 14));
        if (nr43 & 8u) lfsr = (uint16_t)((lfsr & ~0x40u) | (fb << 6));
      }
      int32_t s = (lfsr & 1u) ? -v3 : v3;
      if (pan & 0x80u) sl += s;
      if (pan & 0x08u) sr += s;
    }
    bl[i] += sl; br[i] += sr;
  }
  g->ph[0] = ph0; g->ph[1] = ph1; g->ph[2] = ph2; g->ph[3] = ph3;
  g->lfsr = lfsr;
  g->vu[0] = (uint8_t)(g->on[0] ? g->vol[0] * 17 : 0);
  g->vu[1] = (uint8_t)(g->on[1] ? g->vol[1] * 17 : 0);
  g->vu[2] = (uint8_t)(w_on ? (220 >> w_sh) : 0);
  g->vu[3] = (uint8_t)(g->on[3] ? g->vol[3] * 17 : 0);
}

// ============================================================================
// 6. NES APU RP2A03 (2 Pulse + Triangle + Noise + DMC direct)
// ============================================================================
static const uint16_t nes_noise_per[16] = {
  4, 8, 16, 32, 64, 96, 128, 160, 202, 254, 380, 508, 762, 1016, 2034, 4068
};
static const int8_t nes_tri32[32] = {
   15, 13, 11,  9,  7,  5,  3,  1, -1, -3, -5, -7, -9,-11,-13,-15,
  -15,-13,-11, -9, -7, -5, -3, -1,  1,  3,  5,  7,  9, 11, 13, 15
};

void vgm_nes_init(vgm_nes_t *n, uint32_t clock) {
  memset(n, 0, sizeof(*n));
  n->clock = clock ? clock : 1789773u;
  n->lfsr = 1u;
  n->regs[0x15] = 0x0Fu;
}

void vgm_nes_write(vgm_nes_t *n, uint8_t reg, uint8_t val) {
  if (reg >= 32) return;
  n->regs[reg] = val;
  if (reg == 0x11) n->dmc_out = (int16_t)(((int32_t)(val & 0x7Fu) - 64) * 64);
}

__attribute__((noinline))
void vgm_nes_step(vgm_nes_t *n, int32_t *ol, int32_t *or_) {
  uint8_t en = n->regs[0x15];
  int32_t sum = 0;

  // Pulse 1 & 2
  for (int c = 0; c < 2; c++) {
    int base = c * 4;
    uint32_t timer = (uint32_t)n->regs[base + 2] | (((uint32_t)n->regs[base + 3] & 7u) << 8);
    uint8_t vol = n->regs[base] & 15u;
    if (!(en & (1u << c)) || timer < 8u || vol == 0) { n->vu[c] = 0; continue; }
    uint32_t inc = (uint32_t)(((uint64_t)n->clock << 20) / ((uint64_t)(timer + 1u) * 2ull * VGM_SR));
    n->ph[c] += inc;
    int bit = (gb_duty[n->regs[base] >> 6] >> ((n->ph[c] >> 21) & 7u)) & 1;
    sum += (bit ? 1 : -1) * (int32_t)vol * 240;
    n->vu[c] = (uint8_t)(vol * 17);
  }
  // Triangle
  {
    uint32_t timer = (uint32_t)n->regs[0x0A] | (((uint32_t)n->regs[0x0B] & 7u) << 8);
    if ((en & 4u) && timer >= 2u && (n->regs[0x08] & 0x7Fu)) {
      uint32_t inc = (uint32_t)(((uint64_t)n->clock << 16) / ((uint64_t)(timer + 1u) * VGM_SR));
      n->ph[2] += inc;
      while (n->ph[2] >= 0x10000u) {
        n->ph[2] -= 0x10000u;
        n->tri_step = (uint8_t)((n->tri_step + 1u) & 31u);
      }
      sum += (int32_t)nes_tri32[n->tri_step] * 240;
      n->vu[2] = 200;
    } else {
      n->vu[2] = 0;
    }
  }
  // Noise
  {
    uint8_t vol = n->regs[0x0C] & 15u;
    if ((en & 8u) && vol) {
      uint32_t per = nes_noise_per[n->regs[0x0E] & 15u];
      uint32_t inc = (uint32_t)(((uint64_t)n->clock << 16) / ((uint64_t)per * VGM_SR));
      n->ph[3] += inc;
      while (n->ph[3] >= 0x10000u) {
        n->ph[3] -= 0x10000u;
        int sh = (n->regs[0x0E] & 0x80u) ? 6 : 1;
        uint16_t fb = (uint16_t)((n->lfsr ^ (n->lfsr >> sh)) & 1u);
        n->lfsr = (uint16_t)((n->lfsr >> 1) | (fb << 14));
      }
      sum += ((n->lfsr & 1u) ? -1 : 1) * (int32_t)vol * 200;
      n->vu[3] = (uint8_t)(vol * 17);
    } else {
      n->vu[3] = 0;
    }
  }
  // DMC direct
  sum += n->dmc_out;
  int32_t da = n->dmc_out < 0 ? -n->dmc_out : n->dmc_out;
  n->vu[4] = (uint8_t)(da > 4000 ? 255 : (da >> 4));

  *ol += sum;
  *or_ += sum;
}

__attribute__((noinline))
void vgm_nes_render(vgm_nes_t *n, int32_t *bl, int32_t *br, int cnt) {
  if (cnt <= 0) return;
  uint8_t en = n->regs[0x15];
  uint32_t inc0 = 0, inc1 = 0, inc2 = 0, inc3 = 0;
  int32_t v0 = 0, v1 = 0, v3 = 0;
  uint8_t d0 = gb_duty[n->regs[0] >> 6];
  uint8_t d1 = gb_duty[n->regs[4] >> 6];

  uint32_t t0 = (uint32_t)n->regs[2] | (((uint32_t)n->regs[3] & 7u) << 8);
  uint8_t vol0 = n->regs[0] & 15u;
  if ((en & 1u) && t0 >= 8u && vol0) {
    inc0 = (uint32_t)(((uint64_t)n->clock << 20) / ((uint64_t)(t0 + 1u) * 2ull * VGM_SR));
    v0 = (int32_t)vol0 * 240;
    n->vu[0] = (uint8_t)(vol0 * 17);
  } else n->vu[0] = 0;

  uint32_t t1 = (uint32_t)n->regs[6] | (((uint32_t)n->regs[7] & 7u) << 8);
  uint8_t vol1 = n->regs[4] & 15u;
  if ((en & 2u) && t1 >= 8u && vol1) {
    inc1 = (uint32_t)(((uint64_t)n->clock << 20) / ((uint64_t)(t1 + 1u) * 2ull * VGM_SR));
    v1 = (int32_t)vol1 * 240;
    n->vu[1] = (uint8_t)(vol1 * 17);
  } else n->vu[1] = 0;

  uint32_t t2 = (uint32_t)n->regs[0x0A] | (((uint32_t)n->regs[0x0B] & 7u) << 8);
  int tri_on = (en & 4u) && t2 >= 2u && (n->regs[0x08] & 0x7Fu);
  if (tri_on) {
    inc2 = (uint32_t)(((uint64_t)n->clock << 16) / ((uint64_t)(t2 + 1u) * VGM_SR));
    n->vu[2] = 200;
  } else n->vu[2] = 0;

  uint8_t vol3 = n->regs[0x0C] & 15u;
  int nsh = (n->regs[0x0E] & 0x80u) ? 6 : 1;
  if ((en & 8u) && vol3) {
    uint32_t per = nes_noise_per[n->regs[0x0E] & 15u];
    inc3 = (uint32_t)(((uint64_t)n->clock << 16) / ((uint64_t)per * VGM_SR));
    v3 = (int32_t)vol3 * 200;
    n->vu[3] = (uint8_t)(vol3 * 17);
  } else n->vu[3] = 0;

  int32_t dmc = n->dmc_out;
  int32_t da = dmc < 0 ? -dmc : dmc;
  n->vu[4] = (uint8_t)(da > 4000 ? 255 : (da >> 4));

  uint32_t ph0 = n->ph[0], ph1 = n->ph[1], ph2 = n->ph[2], ph3 = n->ph[3];
  uint8_t ts = n->tri_step;
  uint16_t lfsr = n->lfsr;
  for (int i = 0; i < cnt; i++) {
    int32_t sum = dmc;
    if (v0) { ph0 += inc0; sum += ((d0 >> ((ph0 >> 21) & 7u)) & 1) ? v0 : -v0; }
    if (v1) { ph1 += inc1; sum += ((d1 >> ((ph1 >> 21) & 7u)) & 1) ? v1 : -v1; }
    if (tri_on) {
      ph2 += inc2;
      while (ph2 >= 0x10000u) { ph2 -= 0x10000u; ts = (uint8_t)((ts + 1u) & 31u); }
      sum += (int32_t)nes_tri32[ts] * 240;
    }
    if (v3) {
      ph3 += inc3;
      while (ph3 >= 0x10000u) {
        ph3 -= 0x10000u;
        uint16_t fb = (uint16_t)((lfsr ^ (lfsr >> nsh)) & 1u);
        lfsr = (uint16_t)((lfsr >> 1) | (fb << 14));
      }
      sum += (lfsr & 1u) ? -v3 : v3;
    }
    bl[i] += sum;
    br[i] += sum;
  }
  n->ph[0] = ph0; n->ph[1] = ph1; n->ph[2] = ph2; n->ph[3] = ph3;
  n->tri_step = ts; n->lfsr = lfsr;
}

// ============================================================================
// 7. Konami K051649 / K052539 (SCC / SCC+ 5-channel 32-byte wavetable)
// ============================================================================
static void scc_update_inc(vgm_scc_t *s, int ch) {
  uint32_t f = s->freq[ch];
  if (f < 9u) { s->inc[ch] = 0; return; }
  s->inc[ch] = (uint32_t)(((uint64_t)s->clock << 16) / ((uint64_t)(f + 1u) * VGM_SR));
}

void vgm_scc_init(vgm_scc_t *s, uint32_t clock) {
  memset(s, 0, sizeof(*s));
  s->clock = clock ? clock : 1789772u;
}

void vgm_scc_write(vgm_scc_t *s, uint8_t port, uint8_t reg, uint8_t val) {
  switch (port) {
    case 0: // SCC waveform RAM (0x00..0x7F; ch3 & ch4 share wave 3 unless SCC+)
      if (reg < 0x80u) {
        int ch = reg >> 5;
        int idx = reg & 31;
        s->wave[ch][idx] = (int8_t)val;
        if (ch == 3 && !s->scc_plus) s->wave[4][idx] = (int8_t)val;
      }
      break;
    case 1: // Frequency (0x00..0x09)
      if (reg < 10u) {
        int ch = reg >> 1;
        if ((reg & 1u) == 0)
          s->freq[ch] = (uint16_t)((s->freq[ch] & 0x0F00u) | val);
        else
          s->freq[ch] = (uint16_t)((s->freq[ch] & 0x00FFu) | ((uint16_t)(val & 0x0Fu) << 8));
        scc_update_inc(s, ch);
      }
      break;
    case 2: // Volume (0x00..0x04)
      if (reg < 5u) s->vol[reg] = val & 0x0Fu;
      break;
    case 3: // Channel enable mask
      s->keyon = val & 0x1Fu;
      break;
    case 4: // SCC+ independent 5-channel waveform RAM (0x00..0x9F)
      if (reg < 0xA0u) {
        s->scc_plus = 1;
        s->wave[reg >> 5][reg & 31] = (int8_t)val;
      }
      break;
    default:
      break;
  }
}

__attribute__((noinline))
void vgm_scc_step(vgm_scc_t *s, int32_t *ol, int32_t *or_) {
  int32_t sl = 0, sr = 0;
  for (int c = 0; c < 5; c++) {
    uint32_t inc = s->inc[c];
    if (!inc || !(s->keyon & (1u << c)) || !s->vol[c]) {
      s->vu[c] = 0;
      continue;
    }
    s->ph[c] += inc;
    int32_t v = (int32_t)s->wave[c][(s->ph[c] >> 16) & 31u] * (int32_t)s->vol[c];
    // Mild stereo spread using shifts only (zero extra multiplies)
    if (c == 0 || c == 4)      { sl += (v << 1) + (v >> 1); sr += (v << 1) - (v >> 2); }
    else if (c == 1 || c == 3) { sl += (v << 1) - (v >> 2); sr += (v << 1) + (v >> 1); }
    else                       { sl += (v << 1);            sr += (v << 1);            }
    s->vu[c] = (uint8_t)(s->vol[c] * 17);
  }
  *ol += sl;
  *or_ += sr;
}

__attribute__((noinline))
void vgm_scc_render(vgm_scc_t *s, int32_t *bl, int32_t *br, int n) {
  if (n <= 0) return;
  for (int c = 0; c < 5; c++) {
    uint32_t inc = s->inc[c];
    int32_t vol = s->vol[c];
    if (!inc || !(s->keyon & (1u << c)) || !vol) {
      s->vu[c] = 0;
      continue;
    }
    const int8_t *w = s->wave[c];
    uint32_t ph = s->ph[c];
    if (c == 0 || c == 4) {
      for (int i = 0; i < n; i++) {
        ph += inc;
        int32_t v = (int32_t)w[(ph >> 16) & 31u] * vol;
        bl[i] += (v << 1) + (v >> 1);
        br[i] += (v << 1) - (v >> 2);
      }
    } else if (c == 1 || c == 3) {
      for (int i = 0; i < n; i++) {
        ph += inc;
        int32_t v = (int32_t)w[(ph >> 16) & 31u] * vol;
        bl[i] += (v << 1) - (v >> 2);
        br[i] += (v << 1) + (v >> 1);
      }
    } else {
      for (int i = 0; i < n; i++) {
        ph += inc;
        int32_t v = ((int32_t)w[(ph >> 16) & 31u] * vol) << 1;
        bl[i] += v;
        br[i] += v;
      }
    }
    s->ph[c] = ph;
    s->vu[c] = (uint8_t)(vol * 17);
  }
}

// ============================================================================
// 8. Hudson HuC6280 / PC Engine (6-channel stereo 5-bit wavetable + noise)
// ============================================================================
static const uint16_t huc_vol_tab[32] = {
    0,   4,   5,   6,   7,   8,  10,  12,
   14,  17,  20,  24,  29,  35,  42,  50,
   60,  72,  86, 103, 123, 148, 177, 212,
  254, 304, 365, 437, 524, 628, 753, 902
};

void vgm_huc_init(vgm_huc_t *h, uint32_t clock) {
  memset(h, 0, sizeof(*h));
  h->clock = clock ? clock : 3579545u;
  h->step_q16 = (uint32_t)(((uint64_t)h->clock << 16) / VGM_SR);
  h->bal = 0xFFu;
  h->lfsr[0] = 1u;
  h->lfsr[1] = 1u;
  for (int i = 0; i < 6; i++) { h->pan[i] = 0xFFu; h->dda[i] = 16u; }
}

void vgm_huc_write(vgm_huc_t *h, uint8_t reg, uint8_t val) {
  int c = h->sel;
  switch (reg & 15u) {
    case 0: h->sel = val & 7u; break;
    case 1: h->bal = val; break;
    case 2: if (c < 6) h->freq[c] = (uint16_t)((h->freq[c] & 0x0F00u) | val); break;
    case 3: if (c < 6) h->freq[c] = (uint16_t)((h->freq[c] & 0x00FFu) | ((uint16_t)(val & 0x0Fu) << 8)); break;
    case 4:
      if (c < 6) {
        h->ctrl[c] = val;
        if ((val & 0xC0u) == 0x40u) { h->widx[c] = 0; h->wpos[c] = 0; }
      }
      break;
    case 5: if (c < 6) h->pan[c] = val; break;
    case 6:
      if (c < 6) {
        uint8_t s = val & 0x1Fu;
        if ((h->ctrl[c] & 0xC0u) == 0xC0u) {
          h->dda[c] = s;
        } else if ((h->ctrl[c] & 0x80u) == 0) {
          h->wave[c][h->widx[c] & 31u] = s;
          h->widx[c] = (uint8_t)((h->widx[c] + 1u) & 31u);
        }
      }
      break;
    case 7:
      if (c == 4 || c == 5) h->noise_ctrl[c - 4] = val;
      break;
    default:
      break;
  }
}

__attribute__((noinline))
void vgm_huc_step(vgm_huc_t *h, int32_t *ol, int32_t *or_) {
  h->acc += h->step_q16;
  int32_t ticks = (int32_t)(h->acc >> 16);
  h->acc &= 0xFFFFu;

  int gl = (h->bal >> 4) & 15;
  int gr = h->bal & 15;
  int32_t sl = 0, sr = 0;

  for (int c = 0; c < 6; c++) {
    uint8_t ctrl = h->ctrl[c];
    if (!(ctrl & 0x80u)) { h->vu[c] = 0; continue; }

    int32_t sample;
    if (ctrl & 0x40u) {
      sample = (int32_t)h->dda[c] - 16;
    } else if (c >= 4 && (h->noise_ctrl[c - 4] & 0x80u)) {
      int ni = c - 4;
      int32_t nper = (int32_t)((31 - (h->noise_ctrl[ni] & 31)) + 1) * 64;
      h->noise_cnt[ni] -= ticks;
      while (h->noise_cnt[ni] <= 0) {
        h->noise_cnt[ni] += nper;
        uint32_t l = h->lfsr[ni];
        uint32_t fb = ((l) ^ (l >> 1) ^ (l >> 11) ^ (l >> 12) ^ (l >> 17)) & 1u;
        h->lfsr[ni] = (l >> 1) | (fb << 17);
      }
      sample = (h->lfsr[ni] & 1u) ? 15 : -15;
    } else {
      int32_t per = h->freq[c] ? (int32_t)h->freq[c] : 4096;
      if (per < 4) per = 4;
      h->cnt[c] -= ticks;
      while (h->cnt[c] <= 0) {
        h->cnt[c] += per;
        h->wpos[c] = (uint8_t)((h->wpos[c] + 1u) & 31u);
      }
      sample = (int32_t)h->wave[c][h->wpos[c]] - 16;
    }

    int chv = ctrl & 31;
    int cl = (h->pan[c] >> 4) & 15;
    int cr = h->pan[c] & 15;
    int vl = chv + (cl - 15) * 2 + (gl - 15) * 2;
    int vr = chv + (cr - 15) * 2 + (gr - 15) * 2;
    if (vl > 0) sl += (sample * (int32_t)huc_vol_tab[vl > 31 ? 31 : vl]) >> 3;
    if (vr > 0) sr += (sample * (int32_t)huc_vol_tab[vr > 31 ? 31 : vr]) >> 3;
    int mv = vl > vr ? vl : vr;
    h->vu[c] = mv > 0 ? (uint8_t)((mv > 31 ? 31 : mv) * 8) : 0;
  }
  *ol += sl;
  *or_ += sr;
}

__attribute__((noinline))
void vgm_huc_render(vgm_huc_t *h, int32_t *bl, int32_t *br, int n) {
  if (n <= 0) return;
  int gl = (h->bal >> 4) & 15;
  int gr = h->bal & 15;
  uint32_t step = h->step_q16;
  uint32_t acc0 = h->acc;

  // Channel-outer, sample-inner fast block renderer (3.5x faster than per-sample vgm_huc_step!)
  for (int c = 0; c < 6; c++) {
    uint8_t ctrl = h->ctrl[c];
    if (!(ctrl & 0x80u)) { h->vu[c] = 0; continue; }

    int chv = ctrl & 31;
    int cl = (h->pan[c] >> 4) & 15;
    int cr = h->pan[c] & 15;
    int vl = chv + (cl - 15) * 2 + (gl - 15) * 2;
    int vr = chv + (cr - 15) * 2 + (gr - 15) * 2;
    int32_t ml = vl > 0 ? (int32_t)huc_vol_tab[vl > 31 ? 31 : vl] : 0;
    int32_t mr = vr > 0 ? (int32_t)huc_vol_tab[vr > 31 ? 31 : vr] : 0;
    int mv = vl > vr ? vl : vr;

    if (ctrl & 0x40u) {
      // DDA direct output: silent midpoint (dda==16) has 0 VU so muted 0xD0 channels don't freeze bars!
      int32_t sample = (int32_t)h->dda[c] - 16;
      int32_t sl = (sample * ml) >> 3;
      int32_t sr = (sample * mr) >> 3;
      if (sl | sr) {
        for (int i = 0; i < n; i++) { bl[i] += sl; br[i] += sr; }
      }
      int32_t da = sample < 0 ? -sample : sample;
      h->vu[c] = (mv > 0 && da > 0) ? (uint8_t)((da * (mv > 31 ? 31 : mv)) >> 1) : 0;
    } else if (c >= 4 && (h->noise_ctrl[c - 4] & 0x80u)) {
      int ni = c - 4;
      int32_t nper = (int32_t)((31 - (h->noise_ctrl[ni] & 31)) + 1) * 64;
      int32_t ncnt = h->noise_cnt[ni];
      uint32_t lfsr = h->lfsr[ni];
      uint32_t acc = acc0;
      int32_t sl_p = (15 * ml) >> 3, sr_p = (15 * mr) >> 3;
      for (int i = 0; i < n; i++) {
        acc += step;
        int32_t ticks = (int32_t)(acc >> 16);
        acc &= 0xFFFFu;
        ncnt -= ticks;
        while (ncnt <= 0) {
          ncnt += nper;
          uint32_t fb = ((lfsr) ^ (lfsr >> 1) ^ (lfsr >> 11) ^ (lfsr >> 12) ^ (lfsr >> 17)) & 1u;
          lfsr = (lfsr >> 1) | (fb << 17);
        }
        if (lfsr & 1u) { bl[i] += sl_p; br[i] += sr_p; }
        else           { bl[i] -= sl_p; br[i] -= sr_p; }
      }
      h->noise_cnt[ni] = ncnt;
      h->lfsr[ni] = lfsr;
      h->vu[c] = mv > 0 ? (uint8_t)((mv > 31 ? 31 : mv) * 8) : 0;
    } else {
      int32_t per = h->freq[c] ? (int32_t)h->freq[c] : 4096;
      if (per < 4) per = 4;
      int32_t cnt = h->cnt[c];
      uint8_t wpos = h->wpos[c];
      const uint8_t *w = h->wave[c];
      uint32_t acc = acc0;
      if (ml == mr) {
        if (ml) {
          for (int i = 0; i < n; i++) {
            acc += step;
            cnt -= (int32_t)(acc >> 16);
            acc &= 0xFFFFu;
            while (cnt <= 0) { cnt += per; wpos = (uint8_t)((wpos + 1u) & 31u); }
            int32_t s = (((int32_t)w[wpos] - 16) * ml) >> 3;
            bl[i] += s; br[i] += s;
          }
        } else {
          for (int i = 0; i < n; i++) {
            acc += step;
            cnt -= (int32_t)(acc >> 16);
            acc &= 0xFFFFu;
            while (cnt <= 0) { cnt += per; wpos = (uint8_t)((wpos + 1u) & 31u); }
          }
        }
      } else {
        for (int i = 0; i < n; i++) {
          acc += step;
          cnt -= (int32_t)(acc >> 16);
          acc &= 0xFFFFu;
          while (cnt <= 0) { cnt += per; wpos = (uint8_t)((wpos + 1u) & 31u); }
          int32_t sample = (int32_t)w[wpos] - 16;
          if (ml) bl[i] += (sample * ml) >> 3;
          if (mr) br[i] += (sample * mr) >> 3;
        }
      }
      h->cnt[c] = cnt;
      h->wpos[c] = wpos;
      h->vu[c] = mv > 0 ? (uint8_t)((mv > 31 ? 31 : mv) * 8) : 0;
    }
  }
  h->acc = (acc0 + step * (uint32_t)n) & 0xFFFFu;
}
