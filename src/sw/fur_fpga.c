// Furnace (.fur) multi-chip tracker engine for Cubic Player (Karabas Edition).
// Drives AY/YM2149 (incl. TurboSound), HW/SW OPL/OPL2/OPL3, YM2612/YM2203/YM2608/YM2610,
// SAA1099 (SAASound), SN76489, OPLL/VRC7, Game Boy, NES, SCC/SCC+, HuC6280, and PCM DAC.
#include <string.h>
#include <stdint.h>
#include <stddef.h>
#include "fur_fpga.h"
#include "fur_parse.h"
#include "dmf_parse.h"
#include "vgm_chips.h"
#include "saa1099.h"
#include "opl3/fast_opl.h"
#include "audio.h"
#include "mixer.h"
#include "player_info.h"
#include "analysis.h"
#include "mmio.h"

extern size_t libxmp_tinfl_decompress_mem_to_mem(
    void *pOut_buf, size_t out_buf_len,
    const void *pSrc_buf, size_t src_buf_len, int flags);

#define FUR_SR             24000u
#define FUR_BLK            32
#define FUR_MAX_CALL_PAIRS 256  // 512 48kHz samples (~10.6ms) per service() call -> smooth 30 FPS UI & zero underrun!

// ---- Pure-integer pitch tables (Q8 Hz at octave 9 + 64-step semitone fine ratio) ----
// C-9..B-9 in Hz * 256 (A-4 = 440.0 Hz -> A-9 = 14080.0 Hz * 256 = 3604480)
static const uint32_t fur_oct9_q8[12] = {
  2143237u, 2270681u, 2405704u, 2548755u, 2700313u, 2860883u,
  3031001u, 3211235u, 3402186u, 3604480u, 3818815u, 4045892u
};

// 2^(i / (12 * 64)) in Q16 (65536 .. 69375)
static const uint32_t fur_fine64_q16[64] = {
  65536,65595,65654,65714,65773,65833,65892,65952,
  66011,66071,66131,66191,66251,66310,66370,66430,
  66490,66550,66611,66671,66731,66791,66852,66912,
  66973,67033,67094,67154,67215,67276,67337,67397,
  67458,67519,67580,67641,67703,67764,67825,67886,
  67948,68009,68071,68132,68194,68255,68317,68379,
  68441,68503,68565,68627,68689,68751,68813,68875,
  68937,69000,69062,69125,69187,69250,69312,69375
};

// 64-entry sine table (-127..+127) for vibrato 04xy
static const int8_t fur_vib_sin[64] = {
    0,  12,  25,  37,  49,  60,  71,  81,  90,  98, 106, 112, 117, 122, 125, 126,
  127, 126, 125, 122, 117, 112, 106,  98,  90,  81,  71,  60,  49,  37,  25,  12,
    0, -12, -25, -37, -49, -60, -71, -81, -90, -98,-106,-112,-117,-122,-125,-126,
 -127,-126,-125,-122,-117,-112,-106, -98, -90, -81, -71, -60, -49, -37, -25, -12
};

// Convert Furnace note (0..179, C-0=60, A-4=117) + pitch_64 (1/64 semitone) -> Q8 Hz
static uint32_t fur_note_freq_q8_raw(int note, int pitch_64, uint32_t tuning_x100) {
  int total_64 = note * 64 + pitch_64;
  if (total_64 < 0) total_64 = 0;
  if (total_64 > 179 * 64 + 63) total_64 = 179 * 64 + 63;
  int n = total_64 >> 6;
  int frac = total_64 & 63;
  int oct = n / 12 - 5; // -5 .. +9
  int st  = n % 12;
  uint32_t f = fur_oct9_q8[st];
  if (frac) f = (uint32_t)(((uint64_t)f * (uint32_t)fur_fine64_q16[frac]) >> 16);
  int sh = 9 - oct;
  if (sh > 0) f >>= sh;
  else if (sh < 0) f <<= (-sh);
  if (tuning_x100 && tuning_x100 != 44000u) {
    f = (uint32_t)(((uint64_t)f * tuning_x100) / 44000u);
  }
  return f ? f : 1u;
}

// ---- Macro runner state (Sequence, ADSR, and LFO modes) ----
typedef struct {
  const fur_macro_t *m;
  uint16_t pos;
  uint16_t hold_cnt;
  uint8_t  delay;
  uint8_t  cnt;
  uint8_t  state;    // ADSR phase (0..5) or LFO dir (0=up, 1=down)
  uint8_t  active;
  uint8_t  released;
  int32_t  acc;      // Q8 accumulator for ADSR/LFO
  int32_t  val;
  uint8_t  has_val;
} fur_mac_st_t;

static void mac_init(fur_mac_st_t *ms, const fur_macro_t *m) {
  ms->m = m;
  ms->pos = 0;
  ms->hold_cnt = 0;
  ms->delay = (m && m->len > 0) ? m->delay : 0;
  ms->cnt = 0;
  ms->state = 0;
  ms->active = (m && m->len > 0 && m->val) ? 1 : 0;
  ms->released = 0;
  ms->acc = 0;
  ms->val = 0;
  ms->has_val = 0;
  if (!ms->active) return;
  if (m->type == 1 && m->len >= 9) {
    // ADSR starts at bottom
    ms->acc = m->val[0] << 8;
    ms->state = 0;
  } else if (m->type == 2 && m->len >= 14) {
    // LFO initial phase (0..1023)
    int32_t bot = m->val[0], top = m->val[1];
    int32_t wf = m->val[12];
    int32_t ph = m->val[13] & 1023;
    if (wf == 2) {
      ms->acc = ph * 64; // 0..65535 (0..255.99 Q8)
    } else if (wf == 1) {
      ms->acc = (bot << 8) + (((top - bot) * ph) >> 2);
    } else {
      if (ph < 512) {
        ms->acc = (bot << 8) + (((top - bot) * ph) >> 1);
        ms->state = 0;
      } else {
        ms->acc = (top << 8) - (((top - bot) * (ph - 512)) >> 1);
        ms->state = 1;
      }
    }
  }
}

static void mac_release(fur_mac_st_t *ms) {
  if (!ms->active || !ms->m || ms->released) return;
  ms->released = 1;
  if (ms->m->type == 1) {
    ms->state = 5; // ADSR release phase
  } else if (ms->m->type == 0 && ms->m->rel < ms->m->len) {
    ms->pos = ms->m->rel;
    ms->cnt = 0;
  }
}

static inline int32_t mac_approach(int32_t cur, int32_t dst, int32_t rate, int *hit) {
  if (rate <= 0) { *hit = (cur == dst); return cur; }
  if (cur < dst) {
    cur += rate;
    if (cur >= dst) { cur = dst; *hit = 1; } else { *hit = 0; }
  } else if (cur > dst) {
    cur -= rate;
    if (cur <= dst) { cur = dst; *hit = 1; } else { *hit = 0; }
  } else {
    *hit = 1;
  }
  return cur;
}

static void mac_tick(fur_mac_st_t *ms) {
  if (!ms->active || !ms->m || ms->m->len == 0) return;
  const fur_macro_t *m = ms->m;
  if (ms->delay > 0) { ms->delay--; return; }

  if (m->type == 1 && m->len >= 9) {
    // ADSR macro (unified Q8 accumulator, newIns.md:324-328)
    int32_t bot = m->val[0] << 8;
    int32_t top = m->val[1] << 8;
    int32_t atk = m->val[2];
    int32_t ht  = m->val[3];
    int32_t dec = m->val[4];
    int32_t sus = m->val[5] << 8;
    int32_t sht = m->val[6];
    int32_t d2  = m->val[7];
    int32_t rel = m->val[8];
    int hit = 0;
    switch (ms->state) {
      case 0: // Attack -> top
        ms->acc = mac_approach(ms->acc, top, atk, &hit);
        if (hit) {
          ms->hold_cnt = (uint16_t)(ht > 0 ? ht : 0);
          ms->state = (ht > 0) ? 1 : 2;
        }
        break;
      case 1: // Hold at top
        if (ms->hold_cnt > 0 && --ms->hold_cnt == 0) ms->state = 2;
        break;
      case 2: // Decay 1 -> sustain
        ms->acc = mac_approach(ms->acc, sus, dec, &hit);
        if (hit && dec > 0) {
          ms->hold_cnt = (uint16_t)(sht > 0 ? sht : 0);
          ms->state = (sht > 0) ? 3 : 4;
        }
        break;
      case 3: // Sustain hold
        if (ms->hold_cnt > 0 && --ms->hold_cnt == 0) ms->state = 4;
        break;
      case 4: // Decay 2 -> bottom
        if (d2 > 0) ms->acc = mac_approach(ms->acc, bot, d2, &hit);
        break;
      default: // Release -> bottom
        if (rel > 0) ms->acc = mac_approach(ms->acc, bot, rel, &hit);
        else ms->acc = bot;
        break;
    }
    ms->val = ms->acc >> 8;
    ms->has_val = 1;
    return;
  }

  if (m->type == 2 && m->len >= 14) {
    // LFO macro (unified Q8 accumulator, newIns.md:330-335)
    int32_t bot = m->val[0] << 8;
    int32_t top = m->val[1] << 8;
    int32_t spd = m->val[11];
    int32_t wf  = m->val[12];
    if (wf == 2) {
      ms->val = (ms->acc >= (128 << 8)) ? m->val[1] : m->val[0];
      ms->acc = (ms->acc + spd) & 0xFFFF;
    } else {
      ms->val = ms->acc >> 8;
      if (spd > 0 && top != bot) {
        int32_t lo = (bot < top) ? bot : top;
        int32_t hi = (bot < top) ? top : bot;
        if (wf == 1) { // saw
          if (bot < top) {
            ms->acc += spd;
            if (ms->acc > top) ms->acc = bot + (ms->acc - top);
          } else {
            ms->acc -= spd;
            if (ms->acc < top) ms->acc = bot - (top - ms->acc);
          }
        } else { // triangle
          int going_hi = (bot < top) ? (ms->state == 0) : (ms->state == 1);
          if (going_hi) {
            ms->acc += spd;
            if (ms->acc >= hi) { ms->acc = hi - (ms->acc - hi); ms->state ^= 1; }
          } else {
            ms->acc -= spd;
            if (ms->acc <= lo) { ms->acc = lo + (lo - ms->acc); ms->state ^= 1; }
          }
        }
        if (ms->acc < lo) ms->acc = lo;
        if (ms->acc > hi) ms->acc = hi;
      }
    }
    ms->has_val = 1;
    return;
  }

  // Sequence macro (type == 0)
  if (ms->pos >= m->len) ms->pos = (uint16_t)(m->len - 1);
  ms->val = m->val[ms->pos];
  ms->has_val = 1;

  if (++ms->cnt < (m->speed ? m->speed : 1)) return;
  ms->cnt = 0;

  uint16_t next = (uint16_t)(ms->pos + 1);
  if (!ms->released) {
    if (m->rel < m->len && next >= m->rel) {
      if (m->loop < m->rel) next = m->loop;
      else next = ms->pos; // hold before release point
    } else if (next >= m->len) {
      if (m->loop < m->len) next = m->loop;
      else next = (uint16_t)(m->len - 1);
    }
  } else {
    if (next >= m->len) {
      if (m->loop < m->len && (m->rel >= m->len || m->loop >= m->rel)) next = m->loop;
      else next = (uint16_t)(m->len - 1);
    }
  }
  ms->pos = next;
}

// ---- Per-channel runtime state ----
typedef struct {
  uint8_t  active;      // note currently sounding
  uint8_t  key_on_trig; // retrigger key-on on this tick
  uint8_t  key_off_trig;
  int16_t  base_note;   // 0..179
  int16_t  cur_note;    // after arp
  int16_t  target_note; // for 03xx portamento
  int32_t  pitch_64;    // fine pitch in 1/64 semitones
  int32_t  pitch_mac_acc; // relative pitch macro accumulator (mode==1)
  int16_t  fine_64;     // E5xx fine pitch
  int16_t  slide_64;    // 01/02/03 speed in 1/64 semitones/tick
  uint8_t  slide_mode;  // 0=none, 1=up, 2=down, 3=porta
  uint8_t  vib_speed, vib_depth, vib_pos;
  uint8_t  arp_x, arp_y, arp_step;
  uint8_t  legato;
  int16_t  ins;         // 0..255 or -1
  int32_t  vol_q8;      // channel volume in Q8 (chip native range << 8)
  int16_t  max_vol;
  int16_t  vol_slide_q8; // persistent Q8 vol slide per tick (0A/F3/F4/FA)
  uint8_t  pan_l, pan_r; // 0..15
  uint8_t  cut_ticks;    // ECxx
  uint8_t  retrig_ticks, retrig_cnt; // 0Cxx
  uint8_t  delay_ticks;  // EDxx
  fur_cell_t delay_cell;

  // Chip-specific runtime state
  uint8_t  ay_mode;      // bit0=tone, bit1=noise, bit2=env
  uint8_t  ay_env_shape;
  uint16_t ay_env_per;
  uint8_t  ay_auto_num, ay_auto_den;
  uint8_t  ay_noise;
  uint8_t  duty;
  int16_t  wave_idx;
  int16_t  loaded_wave;  // last uploaded wave index (-1 = none)
  uint8_t  dac_mode;     // YM2612 ch5 DAC or PCE DDA sample mode
  uint8_t  saa_mode;     // bit0=tone, bit1=noise
  uint8_t  sn_noise_mode;// bit0=white(1)/periodic(0), bit1=ch2-linked(1)/preset(0)
  uint8_t  sn_noise_reg; // last written SN76489 noise control byte

  // Register dirty-cache (avoids redundant FM/OPL/OPLL register floods!)
  int16_t  cache_ins;
  int16_t  cache_vol;
  uint8_t  cache_pan;
  uint8_t  cache_alg_fb;
  uint16_t cache_fnum;
  uint8_t  cache_b0;
  int16_t  cache_op_tl[4];

  // Live FM effect overrides (-1 = use instrument default; reset on instrument load)
  int8_t   fm_fb;
  int8_t   fm_alg;
  int8_t   fm_opll_preset;
  int8_t   fm_tl[4];
  int8_t   fm_ar[4];
  int8_t   fm_dr[4];
  int8_t   fm_sl[4];
  int8_t   fm_rr[4];
  int8_t   fm_mult[4];
  uint8_t  fm_dirty;

  // Live macro-modulated output vol & pan (for software PCM / PCE DDA)
  int16_t  cur_vol;
  uint8_t  cur_pan_l, cur_pan_r;

  // PCM sample voice (for Amiga / PCM / YM2612 DAC / PCE DDA)
  const fur_sample_t *smp;
  uint32_t smp_pos_q12;
  uint32_t smp_inc_q12;
  uint8_t  smp_active;

  // Macro states
  fur_mac_st_t mac[FMAC_COUNT];

  // Telemetry for Cubic Player UI
  uint8_t  vu;
  uint8_t  last_fx, last_val, fx_kind;
} fur_ch_t;

// ---- Engine globals ----
extern uint8_t shared_arena2[];
#define F_song (*(fur_song_t *)(void *)shared_arena2)
static fur_arena_t  F_arena;
#define F_ch   ((fur_ch_t *)(void *)(shared_arena2 + 45056u))

// Chip backends
static vgm_ay_t     F_ay[4];
static uint8_t      F_ay_cnt;
static uint8_t      F_ay_mixer[4];
static uint8_t      F_ay_last_env[4];

static vgm_ym2612_t F_opn[2];
static uint8_t      F_opn_cnt;
static uint8_t      F_opn_is2203[2];
static uint8_t      F_opn_ext3_kon[2];

static fast_opl_t   F_opl_sw;
static uint8_t      F_opl_active;
static uint8_t      F_opl_is_opl3;
static uint8_t      F_opl_hw;
static uint8_t      F_opl_rhy;
static uint32_t     F_hw_opl_kon_on, F_hw_opl_kon_off;
static uint8_t      F_hw_opl_rhy_on, F_hw_opl_rhy_off;

static vgm_opll_map_t F_opll;
static fast_opl_t   F_opll_chip;
static uint8_t      F_opll_active;
static uint8_t      F_opll_user_valid;
static uint8_t      F_opll_user_regs[8];

static saa1099_t    F_saa[2];
static uint8_t      F_saa_cnt;
static uint8_t      F_saa_fenable[2];
static uint8_t      F_saa_nenable[2];

static vgm_sn_t     F_sn[2];
static uint8_t      F_sn_cnt;

static vgm_gb_t     F_gb;
static uint8_t      F_gb_active;

static vgm_nes_t    F_nes;
static uint8_t      F_nes_active;

static vgm_scc_t    F_scc;
static uint8_t      F_scc_active;

static vgm_huc_t    F_huc;
static uint8_t      F_huc_active;

static uint8_t      F_pcm_active;

static inline uint32_t fur_note_freq_q8(int note, int pitch_64) {
  return fur_note_freq_q8_raw(note, pitch_64, F_song.tuning_x100);
}

// Sequencer & audio state
static int      F_active = 0, F_ended = 0, F_paused = 0, F_vol = 64;
static uint32_t F_file_size = 0;
static char     F_title[64], F_err[48];
static uint16_t F_cur_ord = 0, F_cur_row = 0;
static uint16_t F_tick_cnt = 0, F_cur_speed = 6, F_speed_idx = 0;
static uint32_t F_hz_x100 = 6000u;
static uint32_t F_samp_per_tick_q8 = 400u << 8;
static uint32_t F_tick_acc_q8 = 0;
static uint32_t F_played_ticks = 0, F_total_ticks = 0;
static int      F_loops_done = 0;

static int16_t  F_prev_l = 0, F_prev_r = 0;
static int32_t  F_last_l = 0, F_last_r = 0, F_peak_l = 0, F_peak_r = 0;
static uint8_t  F_vu[FMT_CHANNELS];
static uint32_t F_scope_ph[FUR_MAX_CH];

static void fur_set_err(const char *s) {
  int i = 0;
  for (; s && s[i] && i < (int)sizeof(F_err) - 1; i++) F_err[i] = s[i];
  F_err[i] = 0;
}

static void fur_update_tick_rate(void) {
  uint32_t hz = F_hz_x100;
  if (hz < 1000u) hz = 5000u;
  if (hz > 40000u) hz = 6000u;
  // Virtual tempo scaling: effective_hz = hz * vtempo_n / vtempo_d
  if (F_song.vtempo_n > 0 && F_song.vtempo_d > 0 && F_song.vtempo_n != F_song.vtempo_d) {
    hz = (uint32_t)(((uint64_t)hz * F_song.vtempo_n) / F_song.vtempo_d);
    if (hz < 1000u) hz = 1000u;
    if (hz > 40000u) hz = 40000u;
  }
  // Samples per tick at FUR_SR (24000 Hz) in Q8
  F_samp_per_tick_q8 = (uint32_t)(((uint64_t)FUR_SR * 100u << 8) / hz);
  if (F_samp_per_tick_q8 < (16u << 8)) F_samp_per_tick_q8 = 16u << 8;
}

// ---- Hardware / Software OPL3 write helper (exact vgm_fpga.c HW OPL3 MMIO protocol!) ----
#ifndef HOST
static inline void fur_hw_opl_wait_idle(void) {
  (void)R_OPL_STAT;
  (void)R_OPL_STAT;
  uint32_t t0 = R_US;
  while ((R_OPL_STAT & 0x10000u) && (uint32_t)(R_US - t0) < 50000u) {}
}

static inline void fur_hw_opl_reset(void) {
  R_OPL_RUN = 0;
  R_OPL_REG = 0x80000000u;
  F_hw_opl_kon_on = 0;
  F_hw_opl_kon_off = 0;
  F_hw_opl_rhy_on = 0;
  F_hw_opl_rhy_off = 0;
  uint32_t t0 = R_US;
  while (!(R_OPL_STAT & 0x20000u) && (uint32_t)(R_US - t0) < 2000u) {}
}

// Step 1 silent OPL3 sample (no_fifo=1) so EG latches pending keyoff before a zero-wait retrigger
static inline void fur_hw_opl_latch_keyoff(void) {
  fur_hw_opl_wait_idle();
  R_OPL_RUN = 0x10001u;
  fur_hw_opl_wait_idle();
  F_hw_opl_kon_off = 0;
  F_hw_opl_rhy_off = 0;
}
#endif

static void fur_opl_write(int bank, uint8_t reg, uint8_t val) {
  if (F_opl_hw) {
#ifndef HOST
    uint8_t hi = (uint8_t)(bank & 1);
    if ((reg & 0xF0u) == 0xB0u && reg != 0xBDu && (reg & 0x0Fu) < 9u) {
      uint32_t bit = 1u << (hi * 9 + (reg & 0x0Fu));
      if (val & 0x20u) {
        if (F_hw_opl_kon_off & bit) fur_hw_opl_latch_keyoff();
        F_hw_opl_kon_on |= bit;
      } else {
        if (F_hw_opl_kon_on & bit) F_hw_opl_kon_off |= bit;
        F_hw_opl_kon_on &= ~bit;
      }
    } else if (!hi && reg == 0xBDu) {
      uint8_t rbits = val & 0x1Fu;
      uint8_t off_bits = (uint8_t)(F_hw_opl_rhy_on & ~rbits);
      if (off_bits) F_hw_opl_rhy_off |= off_bits;
      if (rbits & F_hw_opl_rhy_off) fur_hw_opl_latch_keyoff();
      F_hw_opl_rhy_on = rbits;
    }
    fur_hw_opl_wait_idle();
    R_OPL_REG = ((uint32_t)hi << 16) | ((uint32_t)reg << 8) | (uint32_t)val;
#endif
  } else {
    fast_opl_write(&F_opl_sw, (uint16_t)(((bank & 1) << 8) | reg), val);
  }
}

// OPL 2-op channel slot offsets (modulator, carrier) for channels 0..8 in each bank
static const uint8_t opl_mod_off[9] = { 0x00, 0x01, 0x02, 0x08, 0x09, 0x0A, 0x10, 0x11, 0x12 };
static const uint8_t opl_car_off[9] = { 0x03, 0x04, 0x05, 0x0B, 0x0C, 0x0D, 0x13, 0x14, 0x15 };

static void fur_fm_reset_ovr(fur_ch_t *ch) {
  ch->fm_fb = -1;
  ch->fm_alg = -1;
  ch->fm_opll_preset = -1;
  for (int o = 0; o < 4; o++) {
    ch->fm_tl[o] = -1;
    ch->fm_ar[o] = -1;
    ch->fm_dr[o] = -1;
    ch->fm_sl[o] = -1;
    ch->fm_rr[o] = -1;
    ch->fm_mult[o] = -1;
  }
  ch->fm_dirty = 1;
}

static void fur_fm_apply_ovr(fur_fm_t *fm, const fur_ch_t *ch) {
  if (ch->fm_fb >= 0) fm->fb = (uint8_t)(ch->fm_fb & 7);
  if (ch->fm_alg >= 0) fm->alg = (uint8_t)(ch->fm_alg & 7);
  if (ch->fm_opll_preset >= 0) fm->opll_preset = (uint8_t)(ch->fm_opll_preset & 15);
  for (int o = 0; o < 4; o++) {
    if (ch->fm_tl[o] >= 0)   fm->op[o].tl   = (uint8_t)ch->fm_tl[o];
    if (ch->fm_ar[o] >= 0)   fm->op[o].ar   = (uint8_t)ch->fm_ar[o];
    if (ch->fm_dr[o] >= 0)   fm->op[o].dr   = (uint8_t)ch->fm_dr[o];
    if (ch->fm_sl[o] >= 0)   fm->op[o].sl   = (uint8_t)ch->fm_sl[o];
    if (ch->fm_rr[o] >= 0)   fm->op[o].rr   = (uint8_t)ch->fm_rr[o];
    if (ch->fm_mult[o] >= 0) fm->op[o].mult = (uint8_t)ch->fm_mult[o];
  }
}

static void fur_opl_load_patch(int ch18, const fur_fm_t *fm, int vol63, uint8_t pan_l, uint8_t pan_r,
                               const int32_t op_tl_ovr[4]) {
  int bank = (ch18 >= 9) ? 1 : 0;
  int c = ch18 % 9;
  uint8_t m_off = opl_mod_off[c];
  uint8_t c_off = opl_car_off[c];
  int atten = 63 - (vol63 < 0 ? 0 : (vol63 > 63 ? 63 : vol63));

  for (int o = 0; o < 2; o++) {
    const fur_fm_op_t *op = &fm->op[o];
    uint8_t off = (o == 0) ? m_off : c_off;
    int is_car = (o == 1) || (fm->alg & 1);
    int tl = (op_tl_ovr && op_tl_ovr[o] >= 0) ? op_tl_ovr[o] : (int)op->tl;
    if (is_car) tl += atten;
    if (tl > 63) tl = 63;
    if (tl < 0) tl = 0;
    uint8_t r20 = (uint8_t)(((op->am & 1) << 7) | ((op->vib & 1) << 6) |
                            (((op->egt | op->sus) & 1) << 5) | ((op->ksr & 1) << 4) | (op->mult & 15));
    uint8_t r40 = (uint8_t)(((op->ksl & 3) << 6) | (tl & 63));
    uint8_t r60 = (uint8_t)(((op->ar & 15) << 4) | (op->dr & 15));
    uint8_t r80 = (uint8_t)(((op->sl & 15) << 4) | (op->rr & 15));
    uint8_t re0 = (uint8_t)(op->ws & (F_opl_is_opl3 ? 7 : 3));
    fur_opl_write(bank, (uint8_t)(0x20 + off), r20);
    fur_opl_write(bank, (uint8_t)(0x40 + off), r40);
    fur_opl_write(bank, (uint8_t)(0x60 + off), r60);
    fur_opl_write(bank, (uint8_t)(0x80 + off), r80);
    fur_opl_write(bank, (uint8_t)(0xE0 + off), re0);
  }
  uint8_t pan_bits = F_opl_is_opl3 ? (uint8_t)((pan_l ? 0x10 : 0) | (pan_r ? 0x20 : 0)) : 0x30;
  if (pan_bits == 0) pan_bits = 0x30;
  fur_opl_write(bank, (uint8_t)(0xC0 + c), (uint8_t)(pan_bits | ((fm->fb & 7) << 1) | (fm->alg & 1)));
}

// ---- OPN / OPN2 (YM2612 / YM2203 / YM2608 / YM2610) patch writer ----
static const uint8_t opn_car_mask[8] = { 0x08, 0x08, 0x08, 0x08, 0x0C, 0x0E, 0x0E, 0x0F };
// Furnace / DefleMask linear detune (0..6 -> -3..+3, 3=center 0) -> YM2612 HW reg 0x30 DT bits
static const uint8_t fur_dt_hw[8] = { 7, 6, 5, 0, 1, 2, 3, 0 };

static void fur_opn_load_patch(vgm_ym2612_t *y, int ch6, const fur_fm_t *fm, int vol127,
                               uint8_t pan_l, uint8_t pan_r, const int32_t op_tl_ovr[4]) {
  int port = (ch6 >= 3) ? 1 : 0;
  int c = ch6 % 3;
  int atten = 127 - (vol127 < 0 ? 0 : (vol127 > 127 ? 127 : vol127));
  uint8_t cmask = opn_car_mask[fm->alg & 7];

  for (int o = 0; o < 4; o++) {
    const fur_fm_op_t *op = &fm->op[o];
    int slot_off = o * 4 + c; // Furnace op order (S1,S3,S2,S4) == YM2612 reg order (+0,+4,+8,+12)!
    int tl = (op_tl_ovr[o] >= 0) ? op_tl_ovr[o] : (int)op->tl;
    if (cmask & (1u << o)) tl += atten;
    if (tl > 127) tl = 127;
    if (tl < 0) tl = 0;
    vgm_ym2612_write(y, port, (uint8_t)(0x30 + slot_off), (uint8_t)((fur_dt_hw[op->dt & 7] << 4) | (op->mult & 15)));
    vgm_ym2612_write(y, port, (uint8_t)(0x40 + slot_off), (uint8_t)(tl & 127));
    vgm_ym2612_write(y, port, (uint8_t)(0x50 + slot_off), (uint8_t)(((op->rs & 3) << 6) | (op->ar & 31)));
    vgm_ym2612_write(y, port, (uint8_t)(0x60 + slot_off), (uint8_t)(((op->am & 1) << 7) | (op->dr & 31)));
    vgm_ym2612_write(y, port, (uint8_t)(0x70 + slot_off), (uint8_t)(op->d2r & 31));
    vgm_ym2612_write(y, port, (uint8_t)(0x80 + slot_off), (uint8_t)(((op->sl & 15) << 4) | (op->rr & 15)));
    vgm_ym2612_write(y, port, (uint8_t)(0x90 + slot_off), (uint8_t)(op->ssg & 15));
  }
  vgm_ym2612_write(y, port, (uint8_t)(0xB0 + c), (uint8_t)(((fm->fb & 7) << 3) | (fm->alg & 7)));
  uint8_t pan = (uint8_t)((pan_l ? 0x80 : 0) | (pan_r ? 0x40 : 0));
  if (!pan) pan = 0xC0;
  vgm_ym2612_write(y, port, (uint8_t)(0xB4 + c), (uint8_t)(pan | ((fm->ams & 3) << 4) | (fm->fms & 7)));
}

// ---- Max volume helper per chip & subchannel ----
static int16_t fur_chip_max_vol(const fur_chip_t *chip, uint8_t sub) {
  switch (chip->kind) {
    case FCHIP_AY: case FCHIP_SN: case FCHIP_SAA: case FCHIP_GB:
    case FCHIP_NES: case FCHIP_SCC: case FCHIP_OPLL:
      return 15;
    case FCHIP_PCE:
      return 31;
    case FCHIP_OPL: case FCHIP_OPL3:
      return 63;
    case FCHIP_YM2612:
      return 127;
    case FCHIP_YM2203:
      return (sub < (chip->is_ext ? 6 : 3)) ? 127 : 15;
    case FCHIP_YM2608:
      return (sub < (chip->is_ext ? 9 : 6)) ? 127 : 15;
    case FCHIP_YM2610:
      return (sub < (chip->is_ext ? 7 : 4)) ? 127 : 15;
    case FCHIP_PCM:
      return 64;
    default:
      return 15;
  }
}

// ---- Trigger note / instrument / effects on a single channel ----
static void fur_apply_cell(int gch, const fur_cell_t *cell) {
  fur_ch_t *ch = &F_ch[gch];
  const fur_chip_t *chip = &F_song.chips[F_song.ch_chip[gch]];

  // Check for note delay (EDxx) before applying note
  for (int k = 0; k < cell->nfx; k++) {
    if (cell->fx[k] == 0xED && cell->val[k] > 0 && ch->delay_ticks == 0) {
      ch->delay_ticks = cell->val[k];
      ch->delay_cell = *cell;
      ch->delay_cell.fx[k] = 0xFF; // prevent re-delay
      return;
    }
  }

  // Pre-scan for portamento (03xx) and legato (EAxx)
  int has_porta = 0;
  for (int k = 0; k < cell->nfx; k++) {
    if (cell->fx[k] == 0x03) has_porta = 1;
    else if (cell->fx[k] == 0xEA) ch->legato = (cell->val[k] != 0);
  }

  // Instrument change
  if (cell->ins < 255 && cell->ins < F_song.nins) {
    if (ch->ins != cell->ins) fur_fm_reset_ovr(ch);
    ch->ins = cell->ins;
    const fur_inst_t *ins = F_song.ins[ch->ins];
    if (ins) {
      if (ins->init_wave >= 0) ch->wave_idx = ins->init_wave;
      uint8_t ym_dac_sub = chip->is_ext ? 8 : 5;
      if (chip->kind == FCHIP_YM2612 && F_song.ch_sub[gch] == ym_dac_sub) {
        if (ins->type == 4 || (ins->sm_flags & 3)) ch->dac_mode = 1;
        else if (ins->type == 1 && F_song.version >= 35u) ch->dac_mode = 0;
      } else if (chip->kind == FCHIP_PCE) {
        if (F_song.version >= 35u) {
          ch->dac_mode = (ins->sm_flags & 2) ? 1 : 0;
          if (ch->dac_mode) F_pcm_active = 1;
          else ch->smp_active = 0;
        }
      } else if (chip->kind == FCHIP_NES && F_song.ch_sub[gch] == 4) {
        ch->dac_mode = 1;
        F_pcm_active = 1;
      }
    }
  }

  // Volume column
  if (cell->vol < 255) {
    int v = cell->vol;
    if (v > ch->max_vol) v = ch->max_vol;
    ch->vol_q8 = v << 8;
  }

  // Note handling
  if (cell->note == FUR_NOTE_OFF) {
    ch->active = 0;
    ch->key_off_trig = 1;
    ch->smp_active = 0;
    ch->slide_mode = 0;
    ch->vol_slide_q8 = 0;
  } else if (cell->note == FUR_NOTE_REL || cell->note == FUR_NOTE_MACRO_REL) {
    for (int m = 0; m < FMAC_COUNT; m++) mac_release(&ch->mac[m]);
    if (cell->note == FUR_NOTE_REL) {
      ch->key_off_trig = 1;
      // On PSG/wave chips without hardware EG release, === cuts the note unless vol macro has a release tail
      int is_fm = (chip->kind == FCHIP_YM2612 || chip->kind == FCHIP_YM2203 ||
                   chip->kind == FCHIP_YM2608 || chip->kind == FCHIP_YM2610 ||
                   chip->kind == FCHIP_OPL || chip->kind == FCHIP_OPL3 || chip->kind == FCHIP_OPLL);
      if (!is_fm) {
        const fur_macro_t *vm = ch->mac[FMAC_VOL].m;
        int has_rel_tail = (vm && ch->mac[FMAC_VOL].active &&
                            ((vm->type == 1) || (vm->type == 0 && vm->rel < vm->len)));
        if (!has_rel_tail) {
          ch->active = 0;
          ch->smp_active = 0;
        }
      }
    }
  } else if (cell->note < 180) {
    if ((has_porta || ch->legato) && ch->active) {
      ch->target_note = cell->note;
      if (ch->legato && !has_porta) ch->base_note = cell->note;
    } else {
      ch->base_note = cell->note;
      ch->cur_note = cell->note;
      ch->target_note = cell->note;
      ch->pitch_64 = 0;
      ch->pitch_mac_acc = 0;
      ch->active = 1;
      ch->key_on_trig = 1;
      ch->vib_pos = 0;
      ch->arp_step = 0;
      ch->retrig_cnt = 0;
      // Init macros from current instrument
      const fur_inst_t *ins = (ch->ins >= 0 && ch->ins < F_song.nins) ? F_song.ins[ch->ins] : NULL;
      for (int m = 0; m < FMAC_COUNT; m++) {
        mac_init(&ch->mac[m], ins ? &ins->mac[m] : NULL);
      }
      // Pre-scan 0x17 (YM2612 DAC / PCE DDA mode switch) so same-row sample triggers work
      for (int k = 0; k < cell->nfx; k++) {
        if (cell->fx[k] == 0x17u && (chip->kind == FCHIP_YM2612 || chip->kind == FCHIP_PCE)) {
          ch->dac_mode = (cell->val[k] != 0);
        }
      }
      // Sample trigger if PCM / YM2612 DAC / PCE DDA channel (with SM sample map + DMF legacy fallback!)
      if (chip->kind == FCHIP_PCM || ch->dac_mode) {
        int sidx = ins ? ins->init_sample : -1;
        if (ins && (ins->sm_flags & 1) && ins->sm_map_smp && ins->sm_map_len > 0) {
          int midx = (ins->sm_map_len == 120) ? ((int)cell->note - 60) : (int)cell->note;
          if (midx >= 0 && midx < (int)ins->sm_map_len) {
            sidx = ins->sm_map_smp[midx];
            if (ins->sm_map_note) ch->base_note = ch->cur_note = ins->sm_map_note[midx];
          }
        }
        if (sidx < 0 && F_song.nsamples > 0) {
          // DefleMask legacy sample mode: C..B selects sample 0..11 at C-4 rate
          int sn = (int)cell->note % 12;
          sidx = (sn < (int)F_song.nsamples) ? sn : ((int)cell->note % (int)F_song.nsamples);
          ch->base_note = ch->cur_note = 108;
        }
        if (sidx >= 0 && sidx < F_song.nsamples && F_song.samples[sidx] && F_song.samples[sidx]->len > 0) {
          ch->smp = F_song.samples[sidx];
          ch->smp_pos_q12 = 0;
          ch->smp_active = 1;
          F_pcm_active = 1;
        } else {
          ch->smp_active = 0;
        }
      } else {
        ch->smp_active = 0;
      }
    }
  }

  // Reset per-row transient effects (note: 0A/F3/F4/FA vol slides persist in Furnace until 00!)
  ch->arp_x = ch->arp_y = 0;
  ch->retrig_ticks = 0;
  ch->cut_ticks = 0;
  if (!has_porta) {
    if (ch->slide_mode == 3) ch->slide_mode = 0;
  }

  // Apply effects (note: Furnace FM op order for 4-op OPN is 0=OP1, 2=OP2, 1=OP3, 3=OP4; for 2-op OPL/OPLL is 0=OP1, 1=OP2)
  int is_2op_fm = (chip->kind == FCHIP_OPL || chip->kind == FCHIP_OPL3 || chip->kind == FCHIP_OPLL);
  int is_4op_fm = (chip->kind == FCHIP_YM2612 || chip->kind == FCHIP_YM2203 ||
                   chip->kind == FCHIP_YM2608 || chip->kind == FCHIP_YM2610);
  ch->last_fx = 0; ch->last_val = 0; ch->fx_kind = FMT_FX_NONE;
  for (int k = 0; k < cell->nfx; k++) {
    uint8_t fx = cell->fx[k];
    uint8_t fv = cell->val[k];
    if (fx == 0xFF) continue;
    ch->last_fx = fx; ch->last_val = fv;
    switch (fx) {
      case 0x00: // Arpeggio
        ch->arp_x = (fv >> 4) & 0x0F;
        ch->arp_y = fv & 0x0F;
        if (fv) ch->fx_kind = FMT_FX_ARPEGGIO;
        break;
      case 0x01: // Pitch slide up
        ch->slide_mode = fv ? 1 : 0;
        ch->slide_64 = (int16_t)(fv * 2);
        if (fv) ch->fx_kind = FMT_FX_PORTA_UP;
        break;
      case 0x02: // Pitch slide down
        ch->slide_mode = fv ? 2 : 0;
        ch->slide_64 = (int16_t)(fv * 2);
        if (fv) ch->fx_kind = FMT_FX_PORTA_DN;
        break;
      case 0x03: // Tone portamento
        ch->slide_mode = fv ? 3 : 0;
        if (fv) ch->slide_64 = (int16_t)(fv * 2);
        if (fv) ch->fx_kind = FMT_FX_PORTA_NOTE;
        break;
      case 0x04: // Vibrato
        ch->vib_speed = (fv >> 4) & 0x0F;
        ch->vib_depth = fv & 0x0F;
        if (fv) ch->fx_kind = FMT_FX_VIBRATO;
        break;
      case 0x08: // Panning XY
        ch->pan_l = (fv >> 4) & 0x0F;
        ch->pan_r = fv & 0x0F;
        ch->fx_kind = FMT_FX_PAN;
        break;
      case 0x80: // Linear panning
        ch->pan_l = (uint8_t)(15 - (fv >> 4));
        ch->pan_r = (uint8_t)(fv >> 4);
        ch->fx_kind = FMT_FX_PAN;
        break;
      case 0x09: case 0x0F: // Set speed 1
        if (fv > 0) {
          F_song.speeds[0] = (uint16_t)(fv * ((uint16_t)F_song.time_base + 1u));
          F_cur_speed = F_song.speeds[0];
          ch->fx_kind = FMT_FX_SPEED;
        }
        break;
      case 0x0A: // Volume slide (Furnace: 64 * nibble in Q8 vol units per tick; 00 stops)
        if (fv == 0) { ch->vol_slide_q8 = 0; }
        else if (fv >> 4) { ch->vol_slide_q8 = (int16_t)((fv >> 4) * 64); ch->fx_kind = FMT_FX_VOLSL_UP; }
        else { ch->vol_slide_q8 = (int16_t)(-(int)(fv & 0x0F) * 64); ch->fx_kind = FMT_FX_VOLSL_DN; }
        break;
      case 0xF3: // Fine volume slide up (1/64 of 0Axy -> fv in Q8 vol units per tick; 00 stops)
        ch->vol_slide_q8 = (int16_t)fv;
        if (fv) ch->fx_kind = FMT_FX_VOLSL_UP;
        break;
      case 0xF4: // Fine volume slide down
        ch->vol_slide_q8 = (int16_t)(-(int)fv);
        if (fv) ch->fx_kind = FMT_FX_VOLSL_DN;
        break;
      case 0xFA: // Fast volume slide (4x of 0Axy -> 256 * nibble in Q8 vol units per tick)
        if (fv == 0) { ch->vol_slide_q8 = 0; }
        else if (fv & 0x0F) { ch->vol_slide_q8 = (int16_t)(-(int)(fv & 0x0F) * 256); ch->fx_kind = FMT_FX_VOLSL_DN; }
        else { ch->vol_slide_q8 = (int16_t)((fv >> 4) * 256); ch->fx_kind = FMT_FX_VOLSL_UP; }
        break;
      case 0x0C: // Retrigger
        ch->retrig_ticks = fv;
        ch->retrig_cnt = 0;
        if (fv) ch->fx_kind = FMT_FX_RETRIG;
        break;
      case 0xE1: // Note slide up
        ch->slide_mode = (fv & 0x0F) ? 3 : 0;
        ch->slide_64 = (int16_t)(((fv >> 4) ? (fv >> 4) : 1) * 16);
        ch->target_note = (int16_t)(ch->base_note + (fv & 0x0F));
        break;
      case 0xE2: // Note slide down
        ch->slide_mode = (fv & 0x0F) ? 3 : 0;
        ch->slide_64 = (int16_t)(((fv >> 4) ? (fv >> 4) : 1) * 16);
        ch->target_note = (int16_t)(ch->base_note - (fv & 0x0F));
        break;
      case 0xE5: // Fine pitch
        ch->fine_64 = (int16_t)(((int)fv - 0x80) / 2);
        break;
      case 0xEC: // Note cut
        ch->cut_ticks = fv ? fv : 1;
        ch->fx_kind = FMT_FX_CUT;
        break;
      case 0xF0: // Set tick rate (BPM/Hz)
        if (fv >= 10) {
          F_hz_x100 = (uint32_t)fv * 100u;
          fur_update_tick_rate();
        }
        break;
      // Chip-specific & FM operator effects (exact Furnace sysDef.cpp tables!)
      case 0x10:
        if (chip->kind == FCHIP_GB || chip->kind == FCHIP_PCE || chip->kind == FCHIP_SCC) ch->wave_idx = fv;
        else if (chip->kind == FCHIP_SAA) ch->saa_mode = fv;
        else if (chip->kind == FCHIP_OPLL) { ch->fm_opll_preset = (int8_t)(fv & 15); ch->fm_dirty = 1; }
        break;
      case 0x11:
        if (is_2op_fm || is_4op_fm) { ch->fm_fb = (int8_t)(fv & 7); ch->fm_dirty = 1; }
        break;
      case 0x12: case 0x13: case 0x14: case 0x15:
        if (fx == 0x12 && (chip->kind == FCHIP_NES || chip->kind == FCHIP_GB)) {
          ch->duty = fv & 3;
        } else if (is_2op_fm) {
          int oi = fx - 0x12;
          if (oi < 2) { ch->fm_tl[oi] = (int8_t)(fv & 63); ch->fm_dirty = 1; }
        } else if (is_4op_fm) {
          static const uint8_t m4[4] = { 0, 2, 1, 3 };
          ch->fm_tl[m4[fx - 0x12]] = (int8_t)(fv & 127);
          ch->fm_dirty = 1;
        }
        break;
      case 0x16:
        if (is_2op_fm || is_4op_fm) {
          int op1 = (fv >> 4) & 15;
          int mv = fv & 15;
          if (op1 >= 1 && op1 <= 4) {
            static const uint8_t m4[4] = { 0, 2, 1, 3 };
            int oi = is_2op_fm ? (op1 - 1) : (int)m4[op1 - 1];
            if (oi < (is_2op_fm ? 2 : 4)) { ch->fm_mult[oi] = (int8_t)mv; ch->fm_dirty = 1; }
          }
        }
        break;
      case 0x17:
        if (chip->kind == FCHIP_YM2612 || chip->kind == FCHIP_PCE) ch->dac_mode = (fv != 0);
        break;
      case 0x19: case 0x1A: case 0x1B: case 0x1C: case 0x1D:
        if (is_2op_fm || is_4op_fm) {
          int v = fv & (is_2op_fm ? 15 : 31);
          if (fx == 0x19) { for (int o = 0; o < 4; o++) ch->fm_ar[o] = (int8_t)v; }
          else {
            static const uint8_t m4[4] = { 0, 2, 1, 3 };
            int oi = is_2op_fm ? (fx - 0x1A) : (int)m4[fx - 0x1A];
            if (oi < (is_2op_fm ? 2 : 4)) ch->fm_ar[oi] = (int8_t)v;
          }
          ch->fm_dirty = 1;
        }
        break;
      case 0x51: // SL: x=op (0=all, 1..4), y=val
      case 0x52: // RR: x=op (0=all, 1..4), y=val
        if (is_2op_fm || is_4op_fm) {
          int op1 = (fv >> 4) & 15;
          int yv = fv & 15;
          int8_t *arr = (fx == 0x51) ? ch->fm_sl : ch->fm_rr;
          if (op1 == 0) { for (int o = 0; o < 4; o++) arr[o] = (int8_t)yv; }
          else if (op1 <= 4) {
            static const uint8_t m4[4] = { 0, 2, 1, 3 };
            int oi = is_2op_fm ? (op1 - 1) : (int)m4[op1 - 1];
            if (oi < (is_2op_fm ? 2 : 4)) arr[oi] = (int8_t)yv;
          }
          ch->fm_dirty = 1;
        }
        break;
      case 0x56: case 0x57: case 0x58: case 0x59: case 0x5A: // DR (all / op 1..4)
        if (is_2op_fm || is_4op_fm) {
          int v = fv & (is_2op_fm ? 15 : 31);
          if (fx == 0x56) { for (int o = 0; o < 4; o++) ch->fm_dr[o] = (int8_t)v; }
          else {
            static const uint8_t m4[4] = { 0, 2, 1, 3 };
            int oi = is_2op_fm ? (fx - 0x57) : (int)m4[fx - 0x57];
            if (oi < (is_2op_fm ? 2 : 4)) ch->fm_dr[oi] = (int8_t)v;
          }
          ch->fm_dirty = 1;
        }
        break;
      case 0x61:
        if (is_4op_fm) { ch->fm_alg = (int8_t)(fv & 7); ch->fm_dirty = 1; }
        break;
      case 0x20:
        if (chip->kind == FCHIP_AY || chip->kind == FCHIP_YM2203 ||
            chip->kind == FCHIP_YM2608 || chip->kind == FCHIP_YM2610) {
          ch->ay_mode = fv & 7;
        } else if (chip->kind == FCHIP_SN) {
          // SN76489 20xy: x=noise type (0=periodic, 1=white), y=freq mode (0=preset, 1=ch2 linked)
          ch->sn_noise_mode = (uint8_t)(((fv & 0xF0u) ? 1u : 0u) | ((fv & 0x0Fu) ? 2u : 0u));
        }
        break;
      case 0x21:
        ch->ay_noise = fv & 31;
        break;
      case 0x22:
        ch->ay_env_shape = (fv >> 4) & 15;
        break;
      case 0x23:
        ch->ay_env_per = (uint16_t)((ch->ay_env_per & 0xFF00u) | fv);
        break;
      case 0x24:
        ch->ay_env_per = (uint16_t)((ch->ay_env_per & 0x00FFu) | ((uint16_t)fv << 8));
        break;
      case 0x29:
        ch->ay_auto_num = (fv >> 4) & 15;
        ch->ay_auto_den = fv & 15;
        break;
    }
  }
}

// ---- Commit per-channel synthesized state to its hardware/software chip backend ----
static void fur_commit_channel(int gch) {
  fur_ch_t *ch = &F_ch[gch];
  const fur_chip_t *chip = &F_song.chips[F_song.ch_chip[gch]];
  uint8_t sub = F_song.ch_sub[gch];
  if (chip->kind == FCHIP_NONE) return;

  const fur_inst_t *ins = (ch->ins >= 0 && ch->ins < F_song.nins) ? F_song.ins[ch->ins] : NULL;

  // Compute effective note & pitch (macros + arp + vibrato + slides + fine)
  int note = ch->base_note;
  if (ch->mac[FMAC_ARP].has_val) {
    int32_t av = ch->mac[FMAC_ARP].val;
    if (av & 0x40000000) note = (int)(av & 0xFF) + 60; // fixed note mode
    else note += (int)av;
  }
  if (ch->arp_x || ch->arp_y) {
    int s = ch->arp_step % 3;
    if (s == 1) note += ch->arp_x;
    else if (s == 2) note += ch->arp_y;
    ch->arp_step++;
  }
  int pitch_64 = ch->pitch_64 + ch->fine_64;
  if (ch->mac[FMAC_PITCH].has_val) {
    pitch_64 += (ch->mac[FMAC_PITCH].m && ch->mac[FMAC_PITCH].m->mode == 1)
                    ? (int)ch->pitch_mac_acc
                    : (int)ch->mac[FMAC_PITCH].val;
  }
  if (ch->vib_depth > 0) {
    pitch_64 += ((int)fur_vib_sin[ch->vib_pos & 63] * (int)ch->vib_depth) >> 5;
  }
  if (note < 0) note = 0;
  if (note > 179) note = 179;
  ch->cur_note = (int16_t)note;
  uint32_t freq_q8 = fur_note_freq_q8(note, pitch_64);

  // Compute effective volume (channel vol * macro vol / max_vol)
  int vol = (int)(ch->vol_q8 >> 8);
  if (vol < 0) vol = 0;
  if (vol > ch->max_vol) vol = ch->max_vol;
  if (ch->mac[FMAC_VOL].has_val) {
    int mv = (int)ch->mac[FMAC_VOL].val;
    if (mv < 0) mv = 0;
    if (mv > ch->max_vol) mv = ch->max_vol;
    vol = (vol * mv + (ch->max_vol >> 1)) / (ch->max_vol ? ch->max_vol : 1);
  }
  if (!ch->active) vol = 0;

  // Panning macro override
  uint8_t pan_l = ch->pan_l, pan_r = ch->pan_r;
  if (ch->mac[FMAC_PANL].has_val) {
    if (chip->kind == FCHIP_YM2612 || chip->kind == FCHIP_YM2203 || chip->kind == FCHIP_OPL3 || chip->kind == FCHIP_GB) {
      int p = (int)ch->mac[FMAC_PANL].val;
      pan_l = (p & 1) ? 15 : 0;
      pan_r = (p & 2) ? 15 : 0;
    } else {
      pan_l = (uint8_t)(ch->mac[FMAC_PANL].val & 15);
    }
  }
  if (ch->mac[FMAC_PANR].has_val) pan_r = (uint8_t)(ch->mac[FMAC_PANR].val & 15);

  ch->cur_vol = (int16_t)vol;
  ch->cur_pan_l = pan_l;
  ch->cur_pan_r = pan_r;
  ch->vu = (uint8_t)(ch->max_vol > 0 ? ((vol * 255) / ch->max_vol) : 0);

  // ---- Dispatch to chip backend ----
  int is_ay_ssg = 0;
  int ay_idx = chip->backend_idx;
  int ay_sub = sub;
  uint32_t ay_clk = chip->clock;

  if (chip->kind == FCHIP_AY) {
    is_ay_ssg = 1;
  } else if (chip->kind == FCHIP_YM2203 && sub >= (chip->is_ext ? 6 : 3)) {
    is_ay_ssg = 1; ay_idx = chip->ssg_idx; ay_sub = sub - (chip->is_ext ? 6 : 3);
    ay_clk = chip->clock / 2u; // YM2203 SSG runs at clock/2
  } else if (chip->kind == FCHIP_YM2608 && sub >= (chip->is_ext ? 9 : 6) && sub < (chip->is_ext ? 12 : 9)) {
    is_ay_ssg = 1; ay_idx = chip->ssg_idx; ay_sub = sub - (chip->is_ext ? 9 : 6);
    ay_clk = chip->clock / 4u;
  } else if (chip->kind == FCHIP_YM2610 && sub >= (chip->is_ext ? 7 : 4) && sub < (chip->is_ext ? 10 : 7)) {
    is_ay_ssg = 1; ay_idx = chip->ssg_idx; ay_sub = sub - (chip->is_ext ? 7 : 4);
    ay_clk = chip->clock / 4u;
  }

  if (is_ay_ssg && ay_idx < 4 && ay_sub < 3) {
    vgm_ay_t *ay = &F_ay[ay_idx];
    uint8_t mode = ch->mac[FMAC_EX1].has_val ? (uint8_t)(ch->mac[FMAC_EX1].val & 7) : ch->ay_mode;
    if (!ch->active) {
      vgm_ay_write(ay, (uint8_t)(8 + ay_sub), 0);
      F_ay_mixer[ay_idx] |= (uint8_t)((1u << ay_sub) | (8u << ay_sub));
      vgm_ay_write(ay, 7, F_ay_mixer[ay_idx]);
    } else {
      uint32_t per = (uint32_t)(((uint64_t)ay_clk << 4) / freq_q8);
      if (per < 1) per = 1;
      if (per > 4095) per = 4095;
      vgm_ay_write(ay, (uint8_t)(ay_sub * 2), (uint8_t)(per & 0xFF));
      vgm_ay_write(ay, (uint8_t)(ay_sub * 2 + 1), (uint8_t)((per >> 8) & 0x0F));
      if (mode & 1) F_ay_mixer[ay_idx] &= (uint8_t)~(1u << ay_sub);
      else          F_ay_mixer[ay_idx] |= (uint8_t)(1u << ay_sub);
      if (mode & 2) F_ay_mixer[ay_idx] &= (uint8_t)~(8u << ay_sub);
      else          F_ay_mixer[ay_idx] |= (uint8_t)(8u << ay_sub);
      vgm_ay_write(ay, 7, F_ay_mixer[ay_idx]);

      if (mode & 2) {
        uint8_t nval = ch->mac[FMAC_DUTY].has_val ? (uint8_t)(31 - (ch->mac[FMAC_DUTY].val & 31)) : (uint8_t)(31 - (ch->ay_noise & 31));
        vgm_ay_write(ay, 6, nval & 31);
      }
      uint8_t vreg = (uint8_t)(vol & 15);
      if (mode & 4) {
        vreg |= 0x10;
        uint8_t esh = ch->mac[FMAC_EX2].has_val ? (uint8_t)(ch->mac[FMAC_EX2].val & 15) : ch->ay_env_shape;
        uint16_t eper = ch->ay_env_per;
        uint8_t anum = ch->ay_auto_num, aden = ch->ay_auto_den;
        if (ch->mac[FMAC_EX3].has_val) {
          int32_t aev = ch->mac[FMAC_EX3].val;
          anum = (uint8_t)((aev >> 4) & 15);
          aden = (uint8_t)(aev & 15);
        }
        if (anum > 0 && aden > 0) {
          eper = (uint16_t)((per * aden) / anum);
          if (eper == 0) eper = 1;
        }
        vgm_ay_write(ay, 11, (uint8_t)(eper & 0xFF));
        vgm_ay_write(ay, 12, (uint8_t)((eper >> 8) & 0xFF));
        if (ch->key_on_trig || esh != F_ay_last_env[ay_idx]) {
          vgm_ay_write(ay, 13, esh & 15);
          F_ay_last_env[ay_idx] = esh & 15;
        }
      }
      vgm_ay_write(ay, (uint8_t)(8 + ay_sub), vreg);
    }
    ch->key_on_trig = 0; ch->key_off_trig = 0;
    return;
  }

  // ---- OPN / OPN2 FM channels (YM2612 / YM2203 / YM2608 / YM2610, standard + Extended Ch3!) ----
  if ((chip->kind == FCHIP_YM2612 || chip->kind == FCHIP_YM2203 ||
       chip->kind == FCHIP_YM2608 || chip->kind == FCHIP_YM2610) && chip->backend_idx < 2) {
    vgm_ym2612_t *y = &F_opn[chip->backend_idx];
    int fm_ch = -1;
    int ext3_op = -1; // 0=OP1, 1=OP2, 2=OP3, 3=OP4 when Extended Ch3
    if (chip->kind == FCHIP_YM2612) {
      if (chip->is_ext) {
        if (sub < 2) fm_ch = sub;
        else if (sub >= 2 && sub <= 5) { fm_ch = 2; ext3_op = sub - 2; }
        else if (sub >= 6 && sub < 9) fm_ch = sub - 3; // FM ch 3,4,5 (ch5 = DAC!)
      } else {
        if (sub < 6) fm_ch = sub;
      }
    } else if (chip->kind == FCHIP_YM2203) {
      if (chip->is_ext) {
        if (sub < 2) fm_ch = sub;
        else if (sub >= 2 && sub <= 5) { fm_ch = 2; ext3_op = sub - 2; }
      } else {
        if (sub < 3) fm_ch = sub;
      }
    } else if (chip->kind == FCHIP_YM2608) {
      if (chip->is_ext) {
        if (sub < 2) fm_ch = sub;
        else if (sub >= 2 && sub <= 5) { fm_ch = 2; ext3_op = sub - 2; }
        else if (sub >= 6 && sub < 9) fm_ch = sub - 3;
      } else {
        if (sub < 6) fm_ch = sub;
      }
    } else if (chip->kind == FCHIP_YM2610) {
      if (chip->is_ext) {
        if (sub == 0) fm_ch = 1;
        else if (sub >= 1 && sub <= 4) { fm_ch = 2; ext3_op = sub - 1; }
        else if (sub >= 5 && sub < 7) fm_ch = (sub - 5) + 4;
      } else {
        if (sub < 4) fm_ch = (sub < 2) ? (sub + 1) : (sub + 2); // slots 1,2,4,5
      }
    }

    if (fm_ch >= 0) {
      // YM2612 Ch5 DAC mode: mix directly at full 24 kHz in fur_render_pcm_sample() (no 16x block hold!)
      if (chip->kind == FCHIP_YM2612 && fm_ch == 5 && ch->dac_mode) {
        vgm_ym2612_write(y, 0, 0x2B, 0x00);
        if (ch->key_on_trig || ch->key_off_trig) vgm_ym2612_write(y, 0, 0x28, 6); // mute FM ch5
        if (ch->smp && ch->smp_active && ch->smp->c4_rate > 0) {
          uint32_t c4_q8 = fur_note_freq_q8(108, 0);
          uint32_t rate = (uint32_t)(((uint64_t)ch->smp->c4_rate * freq_q8) / c4_q8);
          ch->smp_inc_q12 = (uint32_t)(((uint64_t)rate << 12) / FUR_SR);
        }
        ch->key_on_trig = 0; ch->key_off_trig = 0;
        return;
      }
      if (chip->kind == FCHIP_YM2612 && fm_ch == 5 && !ch->dac_mode) {
        vgm_ym2612_write(y, 0, 0x2B, 0x00);
      }

      uint32_t eff_clk = F_opn_is2203[chip->backend_idx] ? (chip->clock * 2u) : chip->clock;
      int blk = (note / 12) - 4;
      if (blk < 0) blk = 0;
      if (blk > 7) blk = 7;
      uint32_t fn = (uint32_t)(((uint64_t)freq_q8 * 144u << (12 - blk)) / eff_clk);
      while (fn >= 2048u && blk < 7) { blk++; fn >>= 1; }
      while (fn > 0 && fn < 512u && blk > 0) { blk--; fn <<= 1; }
      if (fn > 2047u) fn = 2047u;

      if (ext3_op >= 0) {
        // Extended Ch3: 4 independent operators on FM ch 2 (vgm_ym2612 0x27=0x40)
        // ext3_op: 0=OP1(reg+0,0xA9,0x10), 1=OP2(reg+8,0xAA,0x20), 2=OP3(reg+4,0xA8,0x40), 3=OP4(reg+12,0xA2,0x80)
        static const uint8_t e3_ins_o[4]  = { 0, 2, 1, 3 };
        static const uint8_t e3_freg_lo[4] = { 0xA9, 0xAA, 0xA8, 0xA2 };
        static const uint8_t e3_freg_hi[4] = { 0xAD, 0xAE, 0xAC, 0xA6 };
        uint8_t kbit = (uint8_t)(0x10u << ext3_op);
        if (ch->key_off_trig || ch->key_on_trig) {
          F_opn_ext3_kon[chip->backend_idx] &= (uint8_t)~kbit;
          vgm_ym2612_write(y, 0, 0x28, (uint8_t)(F_opn_ext3_kon[chip->backend_idx] | 2u));
        }
        if (ins) {
          uint8_t alg_v = ch->mac[FMAC_ALG].has_val ? (uint8_t)(ch->mac[FMAC_ALG].val & 7)
                        : (ch->fm_alg >= 0 ? (uint8_t)(ch->fm_alg & 7) : (ins->fm.alg & 7));
          uint8_t fb_v  = ch->mac[FMAC_FB].has_val  ? (uint8_t)(ch->mac[FMAC_FB].val & 7)
                        : (ch->fm_fb >= 0 ? (uint8_t)(ch->fm_fb & 7) : (ins->fm.fb & 7));
          int io = e3_ins_o[ext3_op];
          int eff_v = vol;
          int32_t tl_ovr = ch->mac[FMAC_OP0_TL + io].has_val ? ch->mac[FMAC_OP0_TL + io].val : -1;
          uint8_t pbyte = (uint8_t)((pan_l ? 0x80 : 0) | (pan_r ? 0x40 : 0));
          uint8_t afbyte = (uint8_t)((fb_v << 3) | alg_v);
          if (ch->key_on_trig || ch->fm_dirty || ch->ins != ch->cache_ins || eff_v != ch->cache_vol ||
              pbyte != ch->cache_pan || afbyte != ch->cache_alg_fb || tl_ovr != (int32_t)ch->cache_op_tl[io]) {
            fur_fm_t fm = ins->fm;
            fur_fm_apply_ovr(&fm, ch);
            fm.alg = alg_v; fm.fb = fb_v;
            const fur_fm_op_t *op = &fm.op[io];
            int slot_off = io * 4 + 2;
            int atten = 127 - (eff_v < 0 ? 0 : (eff_v > 127 ? 127 : eff_v));
            int tl = (tl_ovr >= 0) ? tl_ovr : (int)op->tl;
            tl += atten;
            if (tl > 127) tl = 127;
            if (tl < 0) tl = 0;
            vgm_ym2612_write(y, 0, (uint8_t)(0x30 + slot_off), (uint8_t)((fur_dt_hw[op->dt & 7] << 4) | (op->mult & 15)));
            vgm_ym2612_write(y, 0, (uint8_t)(0x40 + slot_off), (uint8_t)(tl & 127));
            vgm_ym2612_write(y, 0, (uint8_t)(0x50 + slot_off), (uint8_t)(((op->rs & 3) << 6) | (op->ar & 31)));
            vgm_ym2612_write(y, 0, (uint8_t)(0x60 + slot_off), (uint8_t)(((op->am & 1) << 7) | (op->dr & 31)));
            vgm_ym2612_write(y, 0, (uint8_t)(0x70 + slot_off), (uint8_t)(op->d2r & 31));
            vgm_ym2612_write(y, 0, (uint8_t)(0x80 + slot_off), (uint8_t)(((op->sl & 15) << 4) | (op->rr & 15)));
            vgm_ym2612_write(y, 0, (uint8_t)(0x90 + slot_off), (uint8_t)(op->ssg & 15));
            if (ext3_op == 0 || ch->key_on_trig) {
              vgm_ym2612_write(y, 0, 0xB2, afbyte);
              vgm_ym2612_write(y, 0, 0xB6, (uint8_t)((pbyte ? pbyte : 0xC0) | ((fm.ams & 3) << 4) | (fm.fms & 7)));
            }
            ch->cache_ins = ch->ins;
            ch->cache_vol = (int16_t)eff_v;
            ch->cache_pan = pbyte;
            ch->cache_alg_fb = afbyte;
            ch->cache_op_tl[io] = (int16_t)tl_ovr;
            ch->fm_dirty = 0;
          }
        }
        if (ch->active) {
          uint16_t fb_pack = (uint16_t)(((blk & 7) << 11) | (fn & 0x7FFu));
          if (ch->key_on_trig || fb_pack != ch->cache_fnum) {
            vgm_ym2612_write(y, 0, e3_freg_hi[ext3_op], (uint8_t)(((blk & 7) << 3) | ((fn >> 8) & 7)));
            vgm_ym2612_write(y, 0, e3_freg_lo[ext3_op], (uint8_t)(fn & 0xFF));
            ch->cache_fnum = fb_pack;
          }
          if (ch->key_on_trig) {
            F_opn_ext3_kon[chip->backend_idx] |= kbit;
            vgm_ym2612_write(y, 0, 0x28, (uint8_t)(F_opn_ext3_kon[chip->backend_idx] | 2u));
          }
        }
        ch->key_on_trig = 0; ch->key_off_trig = 0;
        return;
      }

      uint8_t kon_ch = (uint8_t)((fm_ch >= 3) ? (fm_ch + 1) : fm_ch); // 0,1,2, 4,5,6
      if (ch->key_off_trig || ch->key_on_trig) {
        vgm_ym2612_write(y, 0, 0x28, kon_ch); // key off
      }
      if (ins) {
        uint8_t alg_v = ch->mac[FMAC_ALG].has_val ? (uint8_t)(ch->mac[FMAC_ALG].val & 7)
                      : (ch->fm_alg >= 0 ? (uint8_t)(ch->fm_alg & 7) : (ins->fm.alg & 7));
        uint8_t fb_v  = ch->mac[FMAC_FB].has_val  ? (uint8_t)(ch->mac[FMAC_FB].val & 7)
                      : (ch->fm_fb >= 0 ? (uint8_t)(ch->fm_fb & 7) : (ins->fm.fb & 7));
        int32_t tl_ovr[4] = { -1, -1, -1, -1 };
        int tl_dirty = 0;
        for (int o = 0; o < 4; o++) {
          if (ch->mac[FMAC_OP0_TL + o].has_val) tl_ovr[o] = ch->mac[FMAC_OP0_TL + o].val;
          if (tl_ovr[o] != (int32_t)ch->cache_op_tl[o]) tl_dirty = 1;
        }
        int eff_v = vol;
        uint8_t pbyte = (uint8_t)((pan_l ? 0x80 : 0) | (pan_r ? 0x40 : 0));
        uint8_t afbyte = (uint8_t)((fb_v << 3) | alg_v);
        if (ch->key_on_trig || ch->fm_dirty || ch->ins != ch->cache_ins || eff_v != ch->cache_vol ||
            pbyte != ch->cache_pan || afbyte != ch->cache_alg_fb || tl_dirty) {
          fur_fm_t fm = ins->fm;
          fur_fm_apply_ovr(&fm, ch);
          fm.alg = alg_v; fm.fb = fb_v;
          fur_opn_load_patch(y, fm_ch, &fm, eff_v, pan_l, pan_r, tl_ovr);
          ch->cache_ins = ch->ins;
          ch->cache_vol = (int16_t)eff_v;
          ch->cache_pan = pbyte;
          ch->cache_alg_fb = afbyte;
          for (int o = 0; o < 4; o++) ch->cache_op_tl[o] = (int16_t)tl_ovr[o];
          ch->fm_dirty = 0;
        }
      }
      if (ch->active) {
        uint16_t fb_pack = (uint16_t)(((blk & 7) << 11) | (fn & 0x7FFu));
        if (ch->key_on_trig || fb_pack != ch->cache_fnum) {
          int port = (fm_ch >= 3) ? 1 : 0;
          int c = fm_ch % 3;
          vgm_ym2612_write(y, port, (uint8_t)(0xA4 + c), (uint8_t)(((blk & 7) << 3) | ((fn >> 8) & 7)));
          vgm_ym2612_write(y, port, (uint8_t)(0xA0 + c), (uint8_t)(fn & 0xFF));
          ch->cache_fnum = fb_pack;
        }
        if (ch->key_on_trig) {
          uint8_t op_mask = 0xF0;
          if (ins) {
            op_mask = (uint8_t)((ins->fm.op[0].enabled ? 0x10 : 0) |
                                (ins->fm.op[2].enabled ? 0x20 : 0) |
                                (ins->fm.op[1].enabled ? 0x40 : 0) |
                                (ins->fm.op[3].enabled ? 0x80 : 0));
            if (!op_mask) op_mask = 0xF0;
          }
          vgm_ym2612_write(y, 0, 0x28, (uint8_t)(op_mask | kon_ch));
        }
      }
    }
    ch->key_on_trig = 0; ch->key_off_trig = 0;
    return;
  }

  // ---- OPL / OPL2 / OPL3 (dirty-cached, FM effects + O1..O4 TL macros + HW OPL3 keyoff-latched) ----
  if ((chip->kind == FCHIP_OPL || chip->kind == FCHIP_OPL3) && F_opl_active) {
    int max_fm = chip->is_drums ? (F_opl_is_opl3 ? 15 : 6) : (F_opl_is_opl3 ? 18 : 9);
    if (sub < max_fm) {
      int bank = (sub >= 9) ? 1 : 0;
      int c = sub % 9;
      int blk = (note / 12) - 4;
      if (blk < 0) blk = 0;
      if (blk > 7) blk = 7;
      uint32_t fn = (uint32_t)(((uint64_t)freq_q8 << (12 - blk)) / 49716u);
      while (fn >= 1024u && blk < 7) { blk++; fn >>= 1; }
      while (fn > 0 && fn < 256u && blk > 0) { blk--; fn <<= 1; }
      if (fn > 1023u) fn = 1023u;

      uint8_t b0_off = (uint8_t)(((blk & 7) << 2) | ((fn >> 8) & 3));
      uint8_t b0_new = (uint8_t)((ch->active ? 0x20 : 0x00) | b0_off);
      uint16_t fn_lo = (uint16_t)(fn & 0xFFu);

      if (ch->key_off_trig || ch->key_on_trig) {
        fur_opl_write(bank, (uint8_t)(0xB0 + c), b0_off);
        ch->cache_b0 = b0_off;
      }
      if (ins) {
        uint8_t alg_v = ch->mac[FMAC_ALG].has_val ? (uint8_t)(ch->mac[FMAC_ALG].val & 1)
                      : (ch->fm_alg >= 0 ? (uint8_t)(ch->fm_alg & 1) : (ins->fm.alg & 1));
        uint8_t fb_v  = ch->mac[FMAC_FB].has_val  ? (uint8_t)(ch->mac[FMAC_FB].val & 7)
                      : (ch->fm_fb >= 0 ? (uint8_t)(ch->fm_fb & 7) : (ins->fm.fb & 7));
        uint8_t afbyte = (uint8_t)((fb_v << 3) | alg_v);
        int32_t tl_ovr[4] = { -1, -1, -1, -1 };
        int tl_dirty = 0;
        for (int o = 0; o < 2; o++) {
          if (ch->mac[FMAC_OP0_TL + o].has_val) tl_ovr[o] = ch->mac[FMAC_OP0_TL + o].val;
          if (tl_ovr[o] != (int32_t)ch->cache_op_tl[o]) tl_dirty = 1;
        }
        int eff_v = vol;
        uint8_t pbyte = (uint8_t)((pan_l ? 0x10 : 0) | (pan_r ? 0x20 : 0));
        if (ch->key_on_trig || ch->fm_dirty || ch->ins != ch->cache_ins || eff_v != ch->cache_vol ||
            pbyte != ch->cache_pan || afbyte != ch->cache_alg_fb || tl_dirty) {
          fur_fm_t fm = ins->fm;
          fur_fm_apply_ovr(&fm, ch);
          fm.alg = alg_v; fm.fb = fb_v;
          fur_opl_load_patch(sub, &fm, eff_v, pan_l, pan_r, tl_ovr);
          ch->cache_ins = ch->ins;
          ch->cache_vol = (int16_t)eff_v;
          ch->cache_pan = pbyte;
          ch->cache_alg_fb = afbyte;
          for (int o = 0; o < 2; o++) ch->cache_op_tl[o] = (int16_t)tl_ovr[o];
          ch->fm_dirty = 0;
        }
      }
      if (ch->key_on_trig || fn_lo != ch->cache_fnum) {
        fur_opl_write(bank, (uint8_t)(0xA0 + c), (uint8_t)fn_lo);
        ch->cache_fnum = fn_lo;
      }
      if (ch->key_on_trig || b0_new != ch->cache_b0) {
        fur_opl_write(bank, (uint8_t)(0xB0 + c), b0_new);
        ch->cache_b0 = b0_new;
      }
    } else if (chip->is_drums && sub < max_fm + 5) {
      // OPL Rhythm channels: BD(4), SD(3), TOM(2), TC(1), HH(0)
      int dbit = 4 - (sub - max_fm);
      if (ch->key_on_trig) {
        F_opl_rhy &= (uint8_t)~(1u << dbit);
        fur_opl_write(0, 0xBD, (uint8_t)(0x20 | F_opl_rhy));
        F_opl_rhy |= (uint8_t)(1u << dbit);
        fur_opl_write(0, 0xBD, (uint8_t)(0x20 | F_opl_rhy));
      } else if ((ch->key_off_trig || !ch->active) && (F_opl_rhy & (1u << dbit))) {
        F_opl_rhy &= (uint8_t)~(1u << dbit);
        fur_opl_write(0, 0xBD, (uint8_t)(0x20 | F_opl_rhy));
      }
    }
    ch->key_on_trig = 0; ch->key_off_trig = 0;
    return;
  }

  // ---- OPLL / VRC7 (dirty-cached user patch + FM effects + channel regs) ----
  if (chip->kind == FCHIP_OPLL && F_opll_active && sub < 9) {
    int blk = (note / 12) - 4;
    if (blk < 0) blk = 0;
    if (blk > 7) blk = 7;
    uint32_t fn = (uint32_t)(((uint64_t)freq_q8 << (11 - blk)) / 49716u);
    while (fn >= 512u && blk < 7) { blk++; fn >>= 1; }
    while (fn > 0 && fn < 128u && blk > 0) { blk--; fn <<= 1; }
    if (fn > 511u) fn = 511u;

    uint8_t preset = (ch->fm_opll_preset >= 0) ? (uint8_t)(ch->fm_opll_preset & 15)
                   : (ins ? (uint8_t)(ins->fm.opll_preset & 15) : 1u);
    if (preset == 0 && ins && (ch->key_on_trig || ch->fm_dirty || !F_opll_user_valid)) {
      // Program OPLL custom user patch registers 0x00..0x07 ONLY on key-on / FM override,
      // avoiding per-tick SDRAM struct copies and triggering opll_apply_patch ONCE!
      fur_fm_t fm = ins->fm;
      fur_fm_apply_ovr(&fm, ch);
      const fur_fm_op_t *m = &fm.op[0];
      const fur_fm_op_t *c = &fm.op[1];
      int mtl = ch->mac[FMAC_OP0_TL].has_val ? (int)ch->mac[FMAC_OP0_TL].val : (int)m->tl;
      uint8_t ur[8];
      ur[0] = (uint8_t)(((m->am&1)<<7)|((m->vib&1)<<6)|(((m->egt|m->sus)&1)<<5)|((m->ksr&1)<<4)|(m->mult&15));
      ur[1] = (uint8_t)(((c->am&1)<<7)|((c->vib&1)<<6)|(((c->egt|c->sus)&1)<<5)|((c->ksr&1)<<4)|(c->mult&15));
      ur[2] = (uint8_t)(((m->ksl&3)<<6)|(mtl&63));
      ur[3] = (uint8_t)(((c->ksl&3)<<6)|((c->ws&1)<<4)|((m->ws&1)<<3)|(fm.fb&7));
      ur[4] = (uint8_t)(((m->ar&15)<<4)|(m->dr&15));
      ur[5] = (uint8_t)(((c->ar&15)<<4)|(c->dr&15));
      ur[6] = (uint8_t)(((m->sl&15)<<4)|(m->rr&15));
      ur[7] = (uint8_t)(((c->sl&15)<<4)|(c->rr&15));
      if (!F_opll_user_valid || memcmp(F_opll_user_regs, ur, 8) != 0) {
        memcpy(F_opll_user_regs, ur, 8);
        memcpy(F_opll.user_patch, ur, 8);
        F_opll_user_valid = 1;
        vgm_opll_write(&F_opll, &F_opll_chip, 7, ur[7]); // applies all 8 bytes in 1 pass!
      }
    }
    ch->fm_dirty = 0;
    uint8_t att = (uint8_t)(15 - (vol & 15));
    uint8_t r30 = (uint8_t)((preset << 4) | att);
    uint8_t r10 = (uint8_t)(fn & 0xFF);
    uint8_t r20_off = (uint8_t)(((blk & 7) << 1) | ((fn >> 8) & 1));
    uint8_t r20_new = (uint8_t)((ch->active ? 0x10 : 0x00) | r20_off);

    if (ch->key_off_trig || ch->key_on_trig) {
      vgm_opll_write(&F_opll, &F_opll_chip, (uint8_t)(0x20 + sub), r20_off);
      ch->cache_b0 = r20_off;
    }
    if (ch->key_on_trig || r30 != (uint8_t)ch->cache_vol) {
      vgm_opll_write(&F_opll, &F_opll_chip, (uint8_t)(0x30 + sub), r30);
      ch->cache_vol = r30;
    }
    if (ch->key_on_trig || r10 != (uint8_t)ch->cache_fnum) {
      vgm_opll_write(&F_opll, &F_opll_chip, (uint8_t)(0x10 + sub), r10);
      ch->cache_fnum = r10;
    }
    if (ch->key_on_trig || r20_new != ch->cache_b0) {
      vgm_opll_write(&F_opll, &F_opll_chip, (uint8_t)(0x20 + sub), r20_new);
      ch->cache_b0 = r20_new;
    }
    ch->key_on_trig = 0; ch->key_off_trig = 0;
    return;
  }

  // ---- Philips SAA1099 ----
  if (chip->kind == FCHIP_SAA && chip->backend_idx < 2 && sub < 6) {
    saa1099_t *saa = &F_saa[chip->backend_idx];
    uint8_t mode = ch->mac[FMAC_EX1].has_val ? (uint8_t)(ch->mac[FMAC_EX1].val & 3) : ch->saa_mode;
    if (!ch->active || vol == 0) {
      saa1099_write(saa, sub, 0);
      F_saa_fenable[chip->backend_idx] &= (uint8_t)~(1u << sub);
      F_saa_nenable[chip->backend_idx] &= (uint8_t)~(1u << sub);
      saa1099_write(saa, 0x14, F_saa_fenable[chip->backend_idx]);
      saa1099_write(saa, 0x15, F_saa_nenable[chip->backend_idx]);
    } else {
      // Exact SAA1099 octave (0..7) + offset (0..255): freq = clock / ((511 - off) << (9 - oct))
      int oct = (note / 12) - 4;
      if (oct < 0) oct = 0;
      if (oct > 7) oct = 7;
      uint32_t div = (uint32_t)(((uint64_t)chip->clock << 8) / ((uint64_t)freq_q8 << (9 - oct)));
      while (div > 511u && oct > 0) { oct--; div >>= 1; }
      while (div < 256u && oct < 7) { oct++; div <<= 1; }
      int off = 511 - (int)div;
      if (off < 0) off = 0;
      if (off > 255) off = 255;

      int vl = (vol * (int)pan_l + 7) / 15;
      int vr = (vol * (int)pan_r + 7) / 15;
      saa1099_write(saa, sub, (uint8_t)(((vr & 15) << 4) | (vl & 15)));
      saa1099_write(saa, (uint8_t)(0x08 + sub), (uint8_t)off);
      uint8_t oreg = (uint8_t)(0x10 + (sub >> 1));
      uint8_t oval = saa->regs[oreg];
      if (sub & 1) oval = (uint8_t)((oval & 0x0F) | ((oct & 7) << 4));
      else         oval = (uint8_t)((oval & 0xF0) | (oct & 7));
      saa1099_write(saa, oreg, oval);

      if (mode & 1) F_saa_fenable[chip->backend_idx] |= (uint8_t)(1u << sub);
      else          F_saa_fenable[chip->backend_idx] &= (uint8_t)~(1u << sub);
      if (mode & 2) F_saa_nenable[chip->backend_idx] |= (uint8_t)(1u << sub);
      else          F_saa_nenable[chip->backend_idx] &= (uint8_t)~(1u << sub);
      saa1099_write(saa, 0x14, F_saa_fenable[chip->backend_idx]);
      saa1099_write(saa, 0x15, F_saa_nenable[chip->backend_idx]);
    }
    ch->key_on_trig = 0; ch->key_off_trig = 0;
    return;
  }

  // ---- SN76489 / Sega PSG / TI-99/4A SN94624 (exact Furnace sms.cpp dividers & Ch2-linked noise!) ----
  if (chip->kind == FCHIP_SN && chip->backend_idx < 2 && sub < 4) {
    vgm_sn_t *sn = &F_sn[chip->backend_idx];
    uint8_t att = ch->active ? (uint8_t)(15 - (vol & 15)) : 15;
    if (ch->key_on_trig || (int16_t)att != ch->cache_vol) {
      vgm_sn_write(sn, (uint8_t)(0x90 | (sub << 5) | att));
      ch->cache_vol = (int16_t)att;
    }
    if (ch->active) {
      // Effective Sega-equivalent clock (TI SN94624 / SN76494 has divider=2 instead of 16 -> 8x clock)
      uint32_t eff_clk = (chip->chip_sub == 8 || chip->chip_sub == 9) ? (chip->clock * 8u) : chip->clock;
      if (sub < 3) {
        // Furnace sms.cpp: toneDivider=64 (Sega) / 8 (TI) with base=2*f_ours -> per = eff_clk / (128 * f_ours)
        uint32_t per = (uint32_t)(((uint64_t)eff_clk << 1) / freq_q8);
        if (per < 1) per = 1;
        if (per > 1023) per = 1023;
        if (ch->key_on_trig || per != ch->cache_fnum) {
          vgm_sn_write(sn, (uint8_t)(0x80 | (sub << 5) | (per & 0x0F)));
          vgm_sn_write(sn, (uint8_t)((per >> 4) & 0x3F));
          ch->cache_fnum = (uint16_t)per;
        }
      } else {
        // Noise channel (sms.cpp:309-340): bit0=white, bit1=use Tone2 period!
        uint8_t nmode = ch->mac[FMAC_DUTY].has_val ? (uint8_t)(ch->mac[FMAC_DUTY].val & 3) : ch->sn_noise_mode;
        uint8_t nreg;
        if (nmode & 2) {
          nreg = (uint8_t)((nmode & 1) ? 0xE7 : 0xE3);
          if (ch->key_on_trig || nreg != ch->sn_noise_reg) {
            vgm_sn_write(sn, nreg);
            ch->sn_noise_reg = nreg;
          }
          // Only drive Tone2 period from noise note when Tone2 channel itself is silent!
          int ch2_active = (gch > 0 && F_song.ch_chip[gch - 1] == F_song.ch_chip[gch] && F_ch[gch - 1].active);
          if (!ch2_active) {
            int is_ti = (chip->chip_sub != 0 && chip->chip_sub != 3);
            uint64_t num = is_ti ? ((uint64_t)eff_clk * 32ull) : ((uint64_t)eff_clk * 2ull);
            uint64_t den = is_ti ? ((uint64_t)freq_q8 * 15ull) : (uint64_t)freq_q8;
            uint32_t per = (uint32_t)(num / (den ? den : 1ull));
            if (per < 1) per = 1;
            if (per > 1023) per = 1023;
            if (ch->key_on_trig || per != ch->cache_fnum) {
              vgm_sn_write(sn, (uint8_t)(0xC0 | (per & 0x0F)));
              vgm_sn_write(sn, (uint8_t)((per >> 4) & 0x3F));
              ch->cache_fnum = (uint16_t)per;
            }
          }
        } else {
          uint8_t nval = (uint8_t)(note % 12);
          uint8_t nrate = (nval < 3) ? (uint8_t)(2 - nval) : 0;
          nreg = (uint8_t)(0xE0 | ((nmode & 1) << 2) | nrate);
          if (ch->key_on_trig || nreg != ch->sn_noise_reg) {
            vgm_sn_write(sn, nreg);
            ch->sn_noise_reg = nreg;
          }
        }
      }
    }
    ch->key_on_trig = 0; ch->key_off_trig = 0;
    return;
  }

  // ---- Game Boy DMG (dirty-cached + smooth volume macro updates without phase reset) ----
  if (chip->kind == FCHIP_GB && F_gb_active && sub < 4) {
    if (sub < 2) {
      int base = (sub == 0) ? 0x01 : 0x06; // NR11 / NR21
      uint8_t duty = ch->mac[FMAC_DUTY].has_val ? (uint8_t)(ch->mac[FMAC_DUTY].val & 3) : ch->duty;
      if (!ch->active || vol == 0) {
        if (ch->cache_vol != 0) {
          vgm_gb_write(&F_gb, (uint8_t)(base + 1), 0x00);
          ch->cache_vol = 0;
        }
      } else {
        uint32_t div = 33554432u / freq_q8;
        int reg = 2048 - (int)div;
        if (reg < 0) reg = 0;
        if (reg > 2047) reg = 2047;
        uint8_t nr1 = (uint8_t)(duty << 6);
        uint8_t nr2 = (uint8_t)((vol & 15) << 4);
        if (ch->key_on_trig || nr1 != ch->cache_alg_fb) {
          vgm_gb_write(&F_gb, (uint8_t)base, nr1);
          ch->cache_alg_fb = nr1;
        }
        if (ch->key_on_trig) {
          vgm_gb_write(&F_gb, (uint8_t)(base + 1), nr2);
          vgm_gb_write(&F_gb, (uint8_t)(base + 2), (uint8_t)(reg & 0xFF));
          vgm_gb_write(&F_gb, (uint8_t)(base + 3), (uint8_t)(0x80 | ((reg >> 8) & 7)));
          ch->cache_vol = (int16_t)(vol & 15);
          ch->cache_fnum = (uint16_t)reg;
        } else {
          if ((vol & 15) != ch->cache_vol) {
            F_gb.regs[base + 1] = nr2;
            F_gb.vol[sub] = (uint8_t)(vol & 15);
            F_gb.on[sub] = 1;
            ch->cache_vol = (int16_t)(vol & 15);
          }
          if ((uint16_t)reg != ch->cache_fnum) {
            vgm_gb_write(&F_gb, (uint8_t)(base + 2), (uint8_t)(reg & 0xFF));
            vgm_gb_write(&F_gb, (uint8_t)(base + 3), (uint8_t)((reg >> 8) & 7));
            ch->cache_fnum = (uint16_t)reg;
          }
        }
      }
    } else if (sub == 2) {
      // GB Wave channel
      if (ch->mac[FMAC_WAVE].has_val) ch->wave_idx = (int16_t)ch->mac[FMAC_WAVE].val;
      if (ch->wave_idx != ch->loaded_wave &&
          ch->wave_idx >= 0 && ch->wave_idx < F_song.nwaves && F_song.waves[ch->wave_idx]) {
        const fur_wave_t *wv = F_song.waves[ch->wave_idx];
        vgm_gb_write(&F_gb, 0x0A, 0x00); // DAC off while loading wave RAM
        for (int i = 0; i < 16; i++) {
          int i0 = (i * 2 * wv->width) / 32;
          int i1 = ((i * 2 + 1) * wv->width) / 32;
          uint8_t s0 = (uint8_t)((wv->data[i0] * 15) / (wv->height ? wv->height : 1));
          uint8_t s1 = (uint8_t)((wv->data[i1] * 15) / (wv->height ? wv->height : 1));
          vgm_gb_write(&F_gb, (uint8_t)(0x20 + i), (uint8_t)((s0 << 4) | (s1 & 15)));
        }
        vgm_gb_write(&F_gb, 0x0A, 0x80);
        ch->loaded_wave = ch->wave_idx;
      }
      if (!ch->active || vol == 0) {
        if (ch->cache_vol != 0) {
          vgm_gb_write(&F_gb, 0x0C, 0x00);
          ch->cache_vol = 0;
        }
      } else {
        uint8_t lv = (vol >= 12) ? 0x20 : (vol >= 6 ? 0x40 : 0x60);
        uint32_t div = 16777216u / freq_q8;
        int reg = 2048 - (int)div;
        if (reg < 0) reg = 0;
        if (reg > 2047) reg = 2047;
        if (ch->key_on_trig || ch->cache_vol == 0) vgm_gb_write(&F_gb, 0x0A, 0x80);
        if (ch->key_on_trig || lv != (uint8_t)ch->cache_vol) {
          vgm_gb_write(&F_gb, 0x0C, lv);
          ch->cache_vol = (int16_t)lv;
        }
        if (ch->key_on_trig || (uint16_t)reg != ch->cache_fnum) {
          vgm_gb_write(&F_gb, 0x0D, (uint8_t)(reg & 0xFF));
          vgm_gb_write(&F_gb, 0x0E, (uint8_t)((ch->key_on_trig ? 0x80 : 0x00) | ((reg >> 8) & 7)));
          ch->cache_fnum = (uint16_t)reg;
        }
      }
    } else {
      // GB Noise channel
      if (!ch->active || vol == 0) {
        if (ch->cache_vol != 0) {
          vgm_gb_write(&F_gb, 0x11, 0x00);
          ch->cache_vol = 0;
        }
      } else {
        uint8_t sh = (uint8_t)(note < 120 ? (15 - (note - 60) / 4) : 0);
        if (sh > 13) sh = 13;
        uint8_t width = ch->mac[FMAC_DUTY].has_val ? (uint8_t)((ch->mac[FMAC_DUTY].val & 1) << 3) : 0;
        uint8_t nr43 = (uint8_t)((sh << 4) | width | 3);
        uint8_t nr42 = (uint8_t)((vol & 15) << 4);
        if (ch->key_on_trig) {
          vgm_gb_write(&F_gb, 0x11, nr42);
          vgm_gb_write(&F_gb, 0x12, nr43);
          vgm_gb_write(&F_gb, 0x13, 0x80);
          ch->cache_vol = (int16_t)(vol & 15);
          ch->cache_fnum = nr43;
        } else {
          if ((vol & 15) != ch->cache_vol) {
            F_gb.regs[0x11] = nr42;
            F_gb.vol[3] = (uint8_t)(vol & 15);
            F_gb.on[3] = 1;
            ch->cache_vol = (int16_t)(vol & 15);
          }
          if (nr43 != (uint8_t)ch->cache_fnum) {
            vgm_gb_write(&F_gb, 0x12, nr43);
            ch->cache_fnum = nr43;
          }
        }
      }
    }
    ch->key_on_trig = 0; ch->key_off_trig = 0;
    return;
  }

  // ---- NES APU (2A03: dirty-cached, no 60Hz $4003/$4007 phase-reset clicks + DPCM ch4) ----
  if (chip->kind == FCHIP_NES && F_nes_active && sub < 5) {
    if (sub < 2) {
      uint8_t base = (uint8_t)(sub * 4);
      uint8_t duty = ch->mac[FMAC_DUTY].has_val ? (uint8_t)(ch->mac[FMAC_DUTY].val & 3) : ch->duty;
      if (!ch->active || vol == 0) {
        if (ch->cache_vol != 0) {
          vgm_nes_write(&F_nes, base, 0x30);
          ch->cache_vol = 0;
        }
      } else {
        uint32_t div = (uint32_t)(((uint64_t)chip->clock << 4) / freq_q8);
        if (div > 0) div--;
        if (div < 8) div = 8;
        if (div > 2047) div = 2047;
        uint8_t r0 = (uint8_t)((duty << 6) | 0x30 | (vol & 15));
        if (ch->key_on_trig || r0 != (uint8_t)ch->cache_vol) {
          vgm_nes_write(&F_nes, base, r0);
          ch->cache_vol = (int16_t)r0;
        }
        if (ch->key_on_trig || (uint8_t)(div & 0xFF) != (uint8_t)(ch->cache_fnum & 0xFF)) {
          vgm_nes_write(&F_nes, (uint8_t)(base + 2), (uint8_t)(div & 0xFF));
        }
        if (ch->key_on_trig || ((div >> 8) & 7u) != ((ch->cache_fnum >> 8) & 7u)) {
          vgm_nes_write(&F_nes, (uint8_t)(base + 3), (uint8_t)((div >> 8) & 7));
        }
        ch->cache_fnum = (uint16_t)div;
      }
    } else if (sub == 2) {
      if (!ch->active || vol == 0) {
        if (ch->cache_vol != 0) {
          vgm_nes_write(&F_nes, 0x08, 0x00);
          ch->cache_vol = 0;
        }
      } else {
        uint32_t div = (uint32_t)(((uint64_t)chip->clock << 3) / freq_q8);
        if (div > 0) div--;
        if (div < 2) div = 2;
        if (div > 2047) div = 2047;
        if (ch->key_on_trig || ch->cache_vol == 0) {
          vgm_nes_write(&F_nes, 0x08, 0xFF);
          ch->cache_vol = 1;
        }
        if (ch->key_on_trig || (uint16_t)div != ch->cache_fnum) {
          vgm_nes_write(&F_nes, 0x0A, (uint8_t)(div & 0xFF));
          vgm_nes_write(&F_nes, 0x0B, (uint8_t)((div >> 8) & 7));
          ch->cache_fnum = (uint16_t)div;
        }
      }
    } else if (sub == 3) {
      if (!ch->active || vol == 0) {
        if (ch->cache_vol != 0) {
          vgm_nes_write(&F_nes, 0x0C, 0x30);
          ch->cache_vol = 0;
        }
      } else {
        uint8_t mode = ch->mac[FMAC_DUTY].has_val ? (uint8_t)((ch->mac[FMAC_DUTY].val & 1) << 7) : 0;
        int np = 15 - ((note - 60) & 15);
        if (np < 0) np = 0;
        if (np > 15) np = 15;
        uint8_t r0 = (uint8_t)(0x30 | (vol & 15));
        uint8_t r2 = (uint8_t)(mode | np);
        if (ch->key_on_trig || r0 != (uint8_t)ch->cache_vol) {
          vgm_nes_write(&F_nes, 0x0C, r0);
          ch->cache_vol = (int16_t)r0;
        }
        if (ch->key_on_trig || r2 != (uint8_t)ch->cache_fnum) {
          vgm_nes_write(&F_nes, 0x0E, r2);
          ch->cache_fnum = r2;
        }
        if (ch->key_on_trig) vgm_nes_write(&F_nes, 0x0F, 0x08);
      }
    } else if (sub == 4) {
      // NES DPCM sample channel (rendered via fur_render_pcm_sample)
      if (ch->smp && ch->smp_active && ch->smp->c4_rate > 0) {
        uint32_t c4_q8 = fur_note_freq_q8(108, 0);
        uint32_t rate = (uint32_t)(((uint64_t)ch->smp->c4_rate * freq_q8) / c4_q8);
        ch->smp_inc_q12 = (uint32_t)(((uint64_t)rate << 12) / FUR_SR);
      }
    }
    ch->key_on_trig = 0; ch->key_off_trig = 0;
    return;
  }

  // ---- Konami SCC / SCC+ ----
  if (chip->kind == FCHIP_SCC && F_scc_active && sub < 5) {
    if (ch->mac[FMAC_WAVE].has_val) ch->wave_idx = (int16_t)ch->mac[FMAC_WAVE].val;
    if (ch->wave_idx != ch->loaded_wave &&
        ch->wave_idx >= 0 && ch->wave_idx < F_song.nwaves && F_song.waves[ch->wave_idx]) {
      const fur_wave_t *wv = F_song.waves[ch->wave_idx];
      uint8_t port = (sub == 4 && chip->sys_id == 0xB4) ? 4 : 0;
      uint8_t base = (port == 4) ? 0x80 : (uint8_t)(sub * 32);
      if (port == 0 && sub == 4) base = 3 * 32; // SCC shares ch3/4 wave
      for (int i = 0; i < 32; i++) {
        int idx = (i * wv->width) / 32;
        int s = ((int)wv->data[idx] * 255) / (wv->height ? wv->height : 1) - 128;
        vgm_scc_write(&F_scc, port, (uint8_t)(base + i), (uint8_t)(int8_t)s);
      }
      ch->loaded_wave = ch->wave_idx;
    }
    uint32_t div = (uint32_t)(((uint64_t)chip->clock << 3) / freq_q8);
    if (div > 0) div--;
    if (div < 1) div = 1;
    if (div > 4095) div = 4095;
    vgm_scc_write(&F_scc, 1, (uint8_t)(sub * 2), (uint8_t)(div & 0xFF));
    vgm_scc_write(&F_scc, 1, (uint8_t)(sub * 2 + 1), (uint8_t)((div >> 8) & 15));
    vgm_scc_write(&F_scc, 2, sub, ch->active ? (uint8_t)(vol & 15) : 0);
    if (ch->active && vol > 0) F_scc.keyon |= (uint8_t)(1u << sub);
    else F_scc.keyon &= (uint8_t)~(1u << sub);
    vgm_scc_write(&F_scc, 3, 0, F_scc.keyon);
    ch->key_on_trig = 0; ch->key_off_trig = 0;
    return;
  }

  // ---- PC Engine (HuC6280): Wavetable + Noise + DDA PCM Sample mode! ----
  if (chip->kind == FCHIP_PCE && F_huc_active && sub < 6) {
    vgm_huc_write(&F_huc, 0, sub);
    if (ch->dac_mode) {
      // Silence HuC wavetable osc; PCM renders via fur_render_pcm_sample() with live vol/pan
      vgm_huc_write(&F_huc, 4, 0x00);
      if (ch->smp && ch->smp_active && ch->smp->c4_rate > 0) {
        uint32_t c4_q8 = fur_note_freq_q8(108, 0);
        uint32_t rate = (uint32_t)(((uint64_t)ch->smp->c4_rate * freq_q8) / c4_q8);
        ch->smp_inc_q12 = (uint32_t)(((uint64_t)rate << 12) / FUR_SR);
      }
      ch->key_on_trig = 0; ch->key_off_trig = 0;
      return;
    }
    if (ch->mac[FMAC_WAVE].has_val) ch->wave_idx = (int16_t)ch->mac[FMAC_WAVE].val;
    if (ch->wave_idx != ch->loaded_wave &&
        ch->wave_idx >= 0 && ch->wave_idx < F_song.nwaves && F_song.waves[ch->wave_idx]) {
      const fur_wave_t *wv = F_song.waves[ch->wave_idx];
      vgm_huc_write(&F_huc, 4, 0x40); // reset wave index only when wave actually changes!
      vgm_huc_write(&F_huc, 4, 0x00);
      for (int i = 0; i < 32; i++) {
        int idx = (i * wv->width) / 32;
        uint8_t s = (uint8_t)((wv->data[idx] * 31) / (wv->height ? wv->height : 1));
        vgm_huc_write(&F_huc, 6, s & 31);
      }
      ch->loaded_wave = ch->wave_idx;
    }
    // HuC6280 noise enable on ch4/ch5 via duty macro (code=2)
    if (sub == 4 || sub == 5) {
      int noise_on = (ch->mac[FMAC_DUTY].has_val && (ch->mac[FMAC_DUTY].val & 1));
      if (noise_on && ch->active) {
        int nf = (note - 60) & 31;
        if (nf < 0) nf = 0;
        if (nf > 31) nf = 31;
        vgm_huc_write(&F_huc, 7, (uint8_t)(0x80 | nf));
      } else {
        vgm_huc_write(&F_huc, 7, 0x00);
      }
    }
    // Exact pce.cpp pitch: 7.16MHz / (64 * fbase) = 3.58MHz / (64 * f_ours)
    uint32_t div = (uint32_t)(((uint64_t)chip->clock << 2) / freq_q8);
    if (div < 1) div = 1;
    if (div > 4095) div = 4095;
    vgm_huc_write(&F_huc, 2, (uint8_t)(div & 0xFF));
    vgm_huc_write(&F_huc, 3, (uint8_t)((div >> 8) & 15));
    vgm_huc_write(&F_huc, 5, (uint8_t)(((pan_l & 15) << 4) | (pan_r & 15)));
    vgm_huc_write(&F_huc, 4, (uint8_t)((ch->active && vol > 0 ? 0x80 : 0x00) | (vol & 31)));
    ch->key_on_trig = 0; ch->key_off_trig = 0;
    return;
  }

  // ---- Generic PCM / Amiga channel ----
  if (chip->kind == FCHIP_PCM) {
    if (ch->smp && ch->smp_active && ch->smp->c4_rate > 0) {
      uint32_t c4_q8 = fur_note_freq_q8(108, 0);
      uint32_t rate = (uint32_t)(((uint64_t)ch->smp->c4_rate * freq_q8) / c4_q8);
      ch->smp_inc_q12 = (uint32_t)(((uint64_t)rate << 12) / FUR_SR);
    }
    ch->key_on_trig = 0; ch->key_off_trig = 0;
  }
}

// ---- Advance Furnace sequencer by 1 tick ----
static void fur_tick(void) {
  if (F_tick_cnt == 0) {
    // Process new row across all channels
    int jump_ord = -1, break_row = -1;
    for (int gch = 0; gch < F_song.nch; gch++) {
      uint8_t pidx = F_song.orders[gch][F_cur_ord];
      fur_cell_t *pat = F_song.pats[gch][pidx];
      if (!pat) continue;
      const fur_cell_t *cell = &pat[F_cur_row];
      fur_apply_cell(gch, cell);
      for (int k = 0; k < cell->nfx; k++) {
        if (cell->fx[k] == 0x0B) jump_ord = cell->val[k];
        else if (cell->fx[k] == 0x0D) break_row = cell->val[k];
      }
    }

    // Advance order/row for NEXT row boundary
    F_cur_speed = F_song.speeds[F_speed_idx % F_song.speed_len];
    if (F_cur_speed == 0) F_cur_speed = 6;
    F_speed_idx = (uint16_t)((F_speed_idx + 1) % F_song.speed_len);

    if (jump_ord >= 0) {
      if (jump_ord <= (int)F_cur_ord) F_loops_done++;
      F_cur_ord = (jump_ord < F_song.orders_len) ? (uint16_t)jump_ord : 0;
      F_cur_row = (break_row >= 0 && break_row < F_song.pat_len) ? (uint16_t)break_row : 0;
    } else if (break_row >= 0) {
      F_cur_row = (break_row < F_song.pat_len) ? (uint16_t)break_row : 0;
      if (++F_cur_ord >= F_song.orders_len) { F_cur_ord = 0; F_loops_done++; }
    } else {
      if (++F_cur_row >= F_song.pat_len) {
        F_cur_row = 0;
        if (++F_cur_ord >= F_song.orders_len) { F_cur_ord = 0; F_loops_done++; }
      }
    }
  } else {
    // Non-row ticks: handle delayed notes, note cut, retrigger, slides, vibrato, vol slide
    for (int gch = 0; gch < F_song.nch; gch++) {
      fur_ch_t *ch = &F_ch[gch];
      if (ch->delay_ticks > 0 && --ch->delay_ticks == 0) {
        fur_apply_cell(gch, &ch->delay_cell);
      }
      if (ch->cut_ticks > 0 && --ch->cut_ticks == 0) {
        ch->active = 0;
        ch->key_off_trig = 1;
      }
      if (ch->retrig_ticks > 0 && ++ch->retrig_cnt >= ch->retrig_ticks) {
        ch->retrig_cnt = 0;
        if (ch->active) ch->key_on_trig = 1;
      }
      if (ch->slide_mode == 1) ch->pitch_64 += ch->slide_64;
      else if (ch->slide_mode == 2) ch->pitch_64 -= ch->slide_64;
      else if (ch->slide_mode == 3) {
        int32_t diff = ((int32_t)ch->target_note - (int32_t)ch->base_note) * 64 - ch->pitch_64;
        if (diff > 0) {
          if (diff <= ch->slide_64) { ch->base_note = ch->target_note; ch->pitch_64 = 0; }
          else ch->pitch_64 += ch->slide_64;
        } else if (diff < 0) {
          if (-diff <= ch->slide_64) { ch->base_note = ch->target_note; ch->pitch_64 = 0; }
          else ch->pitch_64 -= ch->slide_64;
        }
      }
      if (ch->vib_depth > 0) ch->vib_pos = (uint8_t)((ch->vib_pos + ch->vib_speed) & 63);
    }
  }

  // Persistent Q8 volume slides apply on every tick (exact Furnace playback.cpp!)
  for (int gch = 0; gch < F_song.nch; gch++) {
    fur_ch_t *ch = &F_ch[gch];
    if (ch->vol_slide_q8 != 0) {
      int32_t v = ch->vol_q8 + (int32_t)ch->vol_slide_q8;
      int32_t vmax = (int32_t)ch->max_vol << 8;
      if (v < 0) v = 0;
      if (v > vmax) v = vmax;
      ch->vol_q8 = v;
    }
  }

  // Advance macros & commit all channels to their chips
  for (int gch = 0; gch < F_song.nch; gch++) {
    fur_ch_t *ch = &F_ch[gch];
    for (int m = 0; m < FMAC_COUNT; m++) mac_tick(&ch->mac[m]);
    if (ch->mac[FMAC_PITCH].has_val && ch->mac[FMAC_PITCH].m && ch->mac[FMAC_PITCH].m->mode == 1) {
      ch->pitch_mac_acc += ch->mac[FMAC_PITCH].val;
      if (ch->pitch_mac_acc > 16384) ch->pitch_mac_acc = 16384;
      if (ch->pitch_mac_acc < -16384) ch->pitch_mac_acc = -16384;
    }
    fur_commit_channel(gch);
    if (gch < FMT_CHANNELS) F_vu[gch] = ch->vu;
  }

  F_played_ticks++;
  if (++F_tick_cnt >= F_cur_speed) F_tick_cnt = 0;
  if (F_loops_done >= 2) { F_active = 0; F_ended = 1; }
}

// ---- Render software PCM sample step (2-point linear interpolation for Amiga / PCE DDA / YM2612 DAC / NES DPCM) ----
static void fur_render_pcm_sample(int32_t *bl, int32_t *br, int n) {
  for (int gch = 0; gch < F_song.nch; gch++) {
    fur_ch_t *ch = &F_ch[gch];
    if (!ch->smp_active || !ch->smp || !ch->smp->raw || ch->smp->len == 0) continue;
    const fur_chip_t *chip = &F_song.chips[F_song.ch_chip[gch]];
    int is_ym_dac = (chip->kind == FCHIP_YM2612 && ch->dac_mode);
    int is_pce = (chip->kind == FCHIP_PCE);
    const fur_sample_t *s = ch->smp;
    uint32_t slen = s->len;
    uint32_t end_q12 = slen << 12;
    uint32_t lp_s = (s->loop_start >= 0 && (uint32_t)s->loop_start < slen) ? ((uint32_t)s->loop_start << 12) : 0;
    uint32_t lp_e = (s->loop_end > s->loop_start && (uint32_t)s->loop_end <= slen) ? ((uint32_t)s->loop_end << 12) : end_q12;
    uint32_t lp_si = lp_s >> 12;
    uint32_t lp_ei = lp_e >> 12;
    int has_loop = (s->loop_start >= 0 && lp_e > lp_s);

    int32_t v_l = 0, v_r = 0;
    if (!is_ym_dac) {
      int32_t mv = ch->max_vol ? ch->max_vol : 64;
      int32_t v64 = ((int32_t)ch->cur_vol * 64) / mv;
      v_l = (v64 * (int32_t)ch->cur_pan_l) >> 4;
      v_r = (v64 * (int32_t)ch->cur_pan_r) >> 4;
    }
    int mix_sh = is_pce ? 9 : 8;

    uint32_t pos = ch->smp_pos_q12;
    uint32_t inc = ch->smp_inc_q12;
    for (int i = 0; i < n; i++) {
      if (pos >= end_q12) {
        if (has_loop) pos = lp_s;
        else { ch->smp_active = 0; break; }
      }
      uint32_t idx = pos >> 12;
      uint32_t idx1 = idx + 1u;
      if (has_loop && idx1 >= lp_ei) idx1 = lp_si;
      else if (idx1 >= slen) idx1 = slen - 1u;
      int32_t frac = (int32_t)((pos >> 4) & 255u);
      int32_t s0, s1;
      if (s->depth == 16) {
        s0 = (int32_t)fur_s16(s->raw + idx * 2u);
        s1 = (int32_t)fur_s16(s->raw + idx1 * 2u);
      } else {
        s0 = (int32_t)(int8_t)s->raw[idx] << 8;
        s1 = (int32_t)(int8_t)s->raw[idx1] << 8;
      }
      int32_t sv = s0 + (((s1 - s0) * frac) >> 8);

      if (is_ym_dac) {
        int32_t s_vol = sv >> 2;
        if (ch->cur_pan_l) bl[i] += s_vol;
        if (ch->cur_pan_r) br[i] += s_vol;
      } else {
        bl[i] += (sv * v_l) >> mix_sh;
        br[i] += (sv * v_r) >> mix_sh;
      }
      pos += inc;
      if (has_loop && pos >= lp_e) pos = lp_s;
    }
    ch->smp_pos_q12 = pos;
  }
}

// ---- Main service loop (24 kHz internal -> 2x linear upsampling directly to DAC FIFO, zero biquad overhead!) ----
void fur_fpga_service(void) {
  if (!F_active || F_paused) return;
  int free_sp = audio_free();
  int pairs_left = free_sp >> 1;
  if (pairs_left <= 0) return;
  if (pairs_left > FUR_MAX_CALL_PAIRS) pairs_left = FUR_MAX_CALL_PAIRS;

  int32_t bl[FUR_BLK], br[FUR_BLK];
  int32_t vol = F_vol;
  int16_t pl = F_prev_l, pr = F_prev_r;
  int32_t pk_l = F_peak_l, pk_r = F_peak_r;
  int32_t last_l = F_last_l, last_r = F_last_r;
  int total_out = 0;

  while (pairs_left > 0 && F_active) {
    // Advance ticks due
    while (F_tick_acc_q8 < (1u << 8) && F_active) {
      fur_tick();
      F_tick_acc_q8 += F_samp_per_tick_q8;
    }
    if (!F_active) break;

    int avail = (int)(F_tick_acc_q8 >> 8);
    int n = pairs_left < FUR_BLK ? pairs_left : FUR_BLK;
    if (n > avail) n = avail;
    if (n <= 0) n = 1;

    memset(bl, 0, (size_t)n * sizeof(int32_t));
    memset(br, 0, (size_t)n * sizeof(int32_t));

    if (F_pcm_active) fur_render_pcm_sample(bl, br, n);
    for (int i = 0; i < F_ay_cnt; i++)  vgm_ay_render(&F_ay[i], bl, br, n);
    for (int i = 0; i < F_sn_cnt; i++)  vgm_sn_render(&F_sn[i], bl, br, n);
    for (int i = 0; i < F_opn_cnt; i++) vgm_ym2612_render(&F_opn[i], bl, br, n);
    for (int i = 0; i < F_saa_cnt; i++) saa1099_render(&F_saa[i], bl, br, n);
    if (F_gb_active)  vgm_gb_render(&F_gb, bl, br, n);
    if (F_nes_active) vgm_nes_render(&F_nes, bl, br, n);
    if (F_scc_active) vgm_scc_render(&F_scc, bl, br, n);
    if (F_huc_active) vgm_huc_render(&F_huc, bl, br, n);
    if (F_opll_active) fast_opl_render(&F_opll_chip, bl, br, n);
    if (F_opl_active) {
      if (F_opl_hw) {
#ifndef HOST
        // Exact vgm_fpga.c HW OPL3 overlapped render protocol (2x pipeline dummy reads!)
        fur_hw_opl_wait_idle();
        R_OPL_RUN = 0x10002u; // kick sample 0 (2x 48 kHz = 1x 24 kHz, no_fifo=1)
        for (int i = 0; i < n; i++) {
          (void)R_OPL_STAT;
          (void)R_OPL_STAT;
          for (int w = 0; w < 512 && (R_OPL_STAT & 0x10000u); w++) {}
          uint32_t lr = R_OPL_SAMPLE;
          if (i + 1 < n) R_OPL_RUN = 0x10002u;
          bl[i] += (int16_t)(lr >> 16);
          br[i] += (int16_t)(lr & 0xFFFFu);
        }
        F_hw_opl_kon_off = 0;
        F_hw_opl_rhy_off = 0;
#endif
      } else {
        fast_opl_render(&F_opl_sw, bl, br, n);
      }
    }

    for (int i = 0; i < n; i++) {
      int32_t sl = (bl[i] * vol) >> 6;
      int32_t sr = (br[i] * vol) >> 6;
      // Soft-knee limiter above +-28000 prevents harsh digital clipping on dense multi-chip peaks
      if (sl > 28000) sl = 28000 + ((sl - 28000) >> 2);
      else if (sl < -28000) sl = -28000 + ((sl + 28000) >> 2);
      if (sr > 28000) sr = 28000 + ((sr - 28000) >> 2);
      else if (sr < -28000) sr = -28000 + ((sr + 28000) >> 2);
      if (sl > 32767) sl = 32767; else if (sl < -32768) sl = -32768;
      if (sr > 32767) sr = 32767; else if (sr < -32768) sr = -32768;

      int16_t cl = (int16_t)sl, cr = (int16_t)sr;
      int16_t ml = (int16_t)(((int32_t)pl + cl) >> 1);
      int16_t mr = (int16_t)(((int32_t)pr + cr) >> 1);
      pl = cl; pr = cr;

#ifndef HOST
      MMIO(0x70) = ((uint32_t)(uint16_t)ml << 16) | (uint32_t)(uint16_t)mr;
      MMIO(0x70) = ((uint32_t)(uint16_t)cl << 16) | (uint32_t)(uint16_t)cr;
#else
      mixer_write(ml, mr);
      mixer_write(cl, cr);
#endif

      int32_t al = cl < 0 ? -cl : cl;
      int32_t ar = cr < 0 ? -cr : cr;
      if (al > pk_l) pk_l = al;
      if (ar > pk_r) pk_r = ar;
      last_l = cl; last_r = cr;
    }

    total_out += n << 1;
    F_tick_acc_q8 -= ((uint32_t)n << 8);
    pairs_left -= n;
  }

  F_prev_l = pl; F_prev_r = pr;
  F_peak_l = pk_l; F_peak_r = pk_r;
  F_last_l = last_l; F_last_r = last_r;
#ifndef HOST
  if (total_out > 0) {
    audio_note_written(total_out);
    info_audio((int16_t)(pk_l > 32767 ? 32767 : pk_l), (int16_t)(pk_r > 32767 ? 32767 : pk_r));
  }
#endif
}

// ---- Start Furnace (.fur) playback ----
int fur_fpga_start(const play_src_t *src, uint32_t size, play_progress_t progress) {
  fur_fpga_stop();
  F_err[0] = 0;
  F_title[0] = 0;
  F_file_size = size;
  if (!src || size < 32u) { fur_set_err("FUR: file too small"); return -1; }
  if (size > FUR_FILE_MAX) { fur_set_err("FUR: over 2 MB"); return -1; }

  const uint8_t *raw = NULL;
  if (src->f) {
    uint32_t t0 = R_US;
    while (!(R_SDRAM & 1)) {
      if ((uint32_t)(R_US - t0) > 200000u) { fur_set_err("FUR: SDRAM not ready"); return -1; }
    }
    uint8_t *dst = (uint8_t *)(uintptr_t)SDRAM_BASE;
    uint32_t off = 0;
    while (off < size) {
      uint32_t n = size - off;
      if (n > 4096u) n = 4096u;
      UINT got = 0;
      if (src_read((play_src_t *)src, off, dst + off, n, &got) != 0 || got == 0) {
        fur_set_err("FUR: read error");
        return -1;
      }
      off += got;
      if (progress && ((off >> 15) != ((off - got) >> 15) || off == size)) progress(off, size);
    }
    raw = dst;
  } else {
    raw = src->mem;
  }

  // Inflate zlib if compressed, else use uncompressed buffer directly (Furnace .fur or DefleMask .dmf)
  const uint8_t *fur_buf = raw;
  uint32_t fur_len = size;
  int is_dmf = (size >= 16u && memcmp(raw, ".DelekDefleMask.", 16) == 0);
  if (!is_dmf && memcmp(raw, "-Furnace module-", 16) != 0) {
    uint8_t *inf = (uint8_t *)(uintptr_t)FUR_INFLATE_ADDR;
    size_t out_sz = libxmp_tinfl_decompress_mem_to_mem(inf, FUR_INFLATE_CAP, raw, size, 1);
    if (out_sz == (size_t)-1 || out_sz < 24) {
      fur_set_err("FUR/DMF: invalid module");
      return -1;
    }
    if (memcmp(inf, ".DelekDefleMask.", 16) == 0) is_dmf = 1;
    else if (memcmp(inf, "-Furnace module-", 16) != 0) {
      fur_set_err("FUR/DMF: invalid module");
      return -1;
    }
    fur_buf = inf;
    fur_len = (uint32_t)out_sz;
  }

  // Parse into SDRAM arena
  F_arena.base = (uint8_t *)(uintptr_t)FUR_ARENA_ADDR;
  F_arena.cap  = FUR_ARENA_CAP;
  F_arena.pos  = 0;

  int rc = is_dmf ? dmf_parse_song(fur_buf, fur_len, &F_song, &F_arena)
                  : fur_parse_song(fur_buf, fur_len, &F_song, &F_arena);
  if (rc != 0) {
    if (rc == -7) fur_set_err(is_dmf ? "DMF: unsupported chip" : "FUR: unsupported chip");
    else fur_set_err(is_dmf ? "DMF: parse error" : "FUR: parse error");
    return -1;
  }

  // Format title "Author - Title"
  {
    int o = 0;
    if (F_song.author[0]) {
      for (int i = 0; F_song.author[i] && o < (int)sizeof(F_title) - 1; i++) F_title[o++] = F_song.author[i];
    }
    if (F_song.title[0]) {
      if (o > 0 && o + 3 < (int)sizeof(F_title)) { F_title[o++] = ' '; F_title[o++] = '-'; F_title[o++] = ' '; }
      for (int i = 0; F_song.title[i] && o < (int)sizeof(F_title) - 1; i++) F_title[o++] = F_song.title[i];
    }
    F_title[o] = 0;
  }

  // Initialize chip backends
  F_ay_cnt = 0; F_opn_cnt = 0; F_saa_cnt = 0; F_sn_cnt = 0;
  F_opl_active = 0; F_opl_is_opl3 = 0; F_opl_hw = 0; F_opl_rhy = 0;
  F_opll_active = 0; F_gb_active = 0; F_nes_active = 0;
  F_scc_active = 0; F_huc_active = 0; F_pcm_active = 0;

  for (int i = 0; i < F_song.nchips; i++) {
    fur_chip_t *c = &F_song.chips[i];
    switch (c->kind) {
      case FCHIP_AY:
        if (F_ay_cnt < 4) {
          c->backend_idx = F_ay_cnt;
          vgm_ay_init(&F_ay[F_ay_cnt], c->clock);
          F_ay_mixer[F_ay_cnt] = 0x3F;
          F_ay_last_env[F_ay_cnt] = 0xFF;
          F_ay_cnt++;
        } else c->kind = FCHIP_NONE;
        break;
      case FCHIP_SN:
        if (F_sn_cnt < 2) {
          c->backend_idx = F_sn_cnt;
          uint32_t eff_clk = (c->chip_sub == 8 || c->chip_sub == 9) ? (c->clock * 8u) : c->clock;
          int is_ti15 = (c->chip_sub == 1 || c->chip_sub == 2 || c->chip_sub == 8 || c->chip_sub == 9);
          vgm_sn_init(&F_sn[F_sn_cnt], eff_clk, is_ti15 ? 0x0003u : 0x0009u, is_ti15 ? 15 : 16);
          F_sn_cnt++;
        } else c->kind = FCHIP_NONE;
        break;
      case FCHIP_YM2612:
      case FCHIP_YM2203:
      case FCHIP_YM2608:
      case FCHIP_YM2610:
        if (F_opn_cnt < 2) {
          c->backend_idx = F_opn_cnt;
          uint8_t is2203 = (c->kind == FCHIP_YM2203) ? 1 : 0;
          F_opn_is2203[F_opn_cnt] = is2203;
          F_opn_ext3_kon[F_opn_cnt] = 0;
          vgm_ym2612_init(&F_opn[F_opn_cnt], is2203 ? (c->clock * 2u) : c->clock);
          if (c->is_ext) vgm_ym2612_write(&F_opn[F_opn_cnt], 0, 0x27, 0x40);
          if (c->kind == FCHIP_YM2612) F_pcm_active = 1;
          F_opn_cnt++;
          if (c->kind != FCHIP_YM2612 && F_ay_cnt < 4) {
            c->ssg_idx = F_ay_cnt;
            uint32_t ssg_clk = (c->kind == FCHIP_YM2203) ? (c->clock / 2u) : (c->clock / 4u);
            vgm_ay_init(&F_ay[F_ay_cnt], ssg_clk);
            F_ay_mixer[F_ay_cnt] = 0x3F;
            F_ay_last_env[F_ay_cnt] = 0xFF;
            F_ay_cnt++;
          }
        } else c->kind = FCHIP_NONE;
        break;
      case FCHIP_OPL:
      case FCHIP_OPL3:
        if (!F_opl_active) {
          F_opl_active = 1;
          F_opl_is_opl3 = (c->kind == FCHIP_OPL3) ? 1 : 0;
#ifndef HOST
          F_opl_hw = (R_OPL_MAGIC == OPL3_HW_MAGIC) ? 1 : 0;
#endif
          if (F_opl_hw) {
#ifndef HOST
            fur_hw_opl_reset();
            R_OPL_CTL = 64u;
#endif
          } else {
            fast_opl_reset(&F_opl_sw);
          }
          fur_opl_write(0, 0x01, 0x20); // waveform select enable
          if (F_opl_is_opl3) fur_opl_write(1, 0x05, 0x01); // OPL3 mode
          if (c->is_drums) fur_opl_write(0, 0xBD, 0x20);
        } else c->kind = FCHIP_NONE;
        break;
      case FCHIP_OPLL:
        if (!F_opll_active) {
          F_opll_active = 1;
          F_opll_user_valid = 0;
          fast_opl_reset(&F_opll_chip);
          vgm_opll_init(&F_opll, &F_opll_chip);
        } else c->kind = FCHIP_NONE;
        break;
      case FCHIP_SAA:
        if (F_saa_cnt < 2) {
          c->backend_idx = F_saa_cnt;
          saa1099_init(&F_saa[F_saa_cnt], c->clock, FUR_SR, 1);
          saa1099_write(&F_saa[F_saa_cnt], 0x1C, 0x01); // sound enable
          F_saa_fenable[F_saa_cnt] = 0;
          F_saa_nenable[F_saa_cnt] = 0;
          F_saa_cnt++;
        } else c->kind = FCHIP_NONE;
        break;
      case FCHIP_GB:
        if (!F_gb_active) {
          F_gb_active = 1;
          vgm_gb_init(&F_gb);
          vgm_gb_write(&F_gb, 0x16, 0x80); // NR52 power on
          vgm_gb_write(&F_gb, 0x14, 0x77); // NR50 max vol
          vgm_gb_write(&F_gb, 0x15, 0xFF); // NR51 all L+R
        } else c->kind = FCHIP_NONE;
        break;
      case FCHIP_NES:
        if (!F_nes_active) {
          F_nes_active = 1;
          F_pcm_active = 1;
          vgm_nes_init(&F_nes, c->clock);
          vgm_nes_write(&F_nes, 0x15, 0x0F); // enable pulse1/2, tri, noise
        } else c->kind = FCHIP_NONE;
        break;
      case FCHIP_SCC:
        if (!F_scc_active) {
          F_scc_active = 1;
          vgm_scc_init(&F_scc, c->clock);
        } else c->kind = FCHIP_NONE;
        break;
      case FCHIP_PCE:
        if (!F_huc_active) {
          F_huc_active = 1;
          vgm_huc_init(&F_huc, c->clock);
          vgm_huc_write(&F_huc, 1, 0xFF); // global balance max L+R
        } else c->kind = FCHIP_NONE;
        break;
      case FCHIP_PCM:
        F_pcm_active = 1;
        break;
      default:
        break;
    }
  }

  // Initialize per-channel states
  memset(F_ch, 0, sizeof(fur_ch_t) * FUR_MAX_CH);
  memset(F_vu, 0, sizeof(F_vu));
  for (int gch = 0; gch < F_song.nch; gch++) {
    const fur_chip_t *chip = &F_song.chips[F_song.ch_chip[gch]];
    uint8_t sub = F_song.ch_sub[gch];
    F_ch[gch].ins = -1;
    F_ch[gch].max_vol = fur_chip_max_vol(chip, sub);
    F_ch[gch].vol_q8 = (int32_t)F_ch[gch].max_vol << 8;
    F_ch[gch].pan_l = 15;
    F_ch[gch].pan_r = 15;
    F_ch[gch].ay_mode = 1; // tone ON
    if (chip->kind == FCHIP_NES && sub == 4) F_ch[gch].dac_mode = 1;
    F_ch[gch].ay_env_shape = 0x08;
    F_ch[gch].ay_env_per = 1;
    F_ch[gch].saa_mode = 1; // tone ON
    F_ch[gch].sn_noise_mode = 1; // white noise preset default
    F_ch[gch].duty = 2; // 50% pulse default
    F_ch[gch].wave_idx = 0;
    F_ch[gch].loaded_wave = -1;
    F_ch[gch].sn_noise_reg = 0xFF;
    F_ch[gch].cache_ins = -2;
    F_ch[gch].cache_vol = -2;
    F_ch[gch].cache_pan = 0xFF;
    F_ch[gch].cache_alg_fb = 0xFF;
    F_ch[gch].cache_fnum = 0xFFFF;
    F_ch[gch].cache_b0 = 0xFF;
    for (int o = 0; o < 4; o++) F_ch[gch].cache_op_tl[o] = -2;
    fur_fm_reset_ovr(&F_ch[gch]);
  }

  // Sequencer reset & rough total ticks estimate
  F_cur_ord = 0; F_cur_row = 0;
  F_tick_cnt = 0; F_speed_idx = 0;
  F_cur_speed = F_song.speeds[0] ? F_song.speeds[0] : 6;
  F_hz_x100 = F_song.hz_x100;
  fur_update_tick_rate();
  F_tick_acc_q8 = 0;
  F_played_ticks = 0;
  F_loops_done = 0;
  {
    uint32_t avg_sp = 0;
    for (int i = 0; i < F_song.speed_len; i++) avg_sp += F_song.speeds[i];
    if (F_song.speed_len > 0) avg_sp /= F_song.speed_len;
    if (avg_sp == 0) avg_sp = 6;
    F_total_ticks = (uint32_t)F_song.orders_len * (uint32_t)F_song.pat_len * avg_sp;
  }

  F_prev_l = F_prev_r = 0;
  F_last_l = F_last_r = F_peak_l = F_peak_r = 0;
  F_paused = 0; F_ended = 0;
  F_active = 1;
  return 0;
}

void fur_fpga_stop(void) {
  F_active = 0;
  F_ended = 0;
  F_paused = 0;
#ifndef HOST
  if (F_opl_hw) {
    fur_hw_opl_reset();
    F_opl_hw = 0;
  }
#endif
  F_opl_active = 0;
}

int fur_fpga_active(void)   { return F_active; }
int fur_fpga_finished(void) { return F_ended; }
const char *fur_fpga_error(void) { return F_err; }
const char *fur_fpga_title(void) { return F_title; }

int fur_fpga_position(uint32_t *cur, uint32_t *total) {
  if (!F_active) return 0;
  uint32_t hz = F_hz_x100 / 100u;
  if (hz == 0) hz = 60u;
  *cur   = F_played_ticks / hz;
  *total = F_total_ticks / hz;
  return 2; // seconds
}

void fur_fpga_info(fmt_info_t *o) {
  o->channels = F_song.nch;
  o->samples  = F_song.nins;
  o->order    = F_cur_ord;
  o->pattern  = (F_song.nch > 0 && F_cur_ord < F_song.orders_len) ? F_song.orders[0][F_cur_ord] : 0;
  o->row      = F_cur_row;
  o->song_len = F_song.orders_len;
  o->speed    = F_cur_speed;
  o->bpm      = (int)((F_hz_x100 + 50u) / 100u);
  o->size     = F_file_size;
}

void fur_fpga_audio(fmt_audio_t *o) {
  o->level_l = F_last_l;
  o->level_r = F_last_r;
  o->peak_l  = F_peak_l;
  o->peak_r  = F_peak_r;
  analysis_bands(o->bands, FMT_BANDS);
  memcpy(o->vu, F_vu, sizeof(o->vu));
  o->volume  = F_vol;
  o->paused  = F_paused;
  F_peak_l = F_peak_r = 0;
}

int fur_fpga_get_volume(void) { return F_vol; }
int fur_fpga_set_volume(int v) {
  if (v < 0) v = 0;
  if (v > 64) v = 64;
  F_vol = v;
  return F_vol;
}
int fur_fpga_pause(int on) {
  if (on < 0) F_paused = !F_paused;
  else F_paused = on ? 1 : 0;
  return F_paused;
}

// ---- Live Pattern View / Instrument Names / Channel Telemetry for Cubic Player UI ----
int fur_fpga_pattern_dump(fmt_pat_cell_t *dst, int max_rows, int ch_off, int max_ch) {
  if (!F_active || !dst || max_rows <= 0 || max_ch <= 0) return 0;
  int rows = F_song.pat_len;
  if (rows > max_rows) rows = max_rows;
  memset(dst, 0, (size_t)rows * (size_t)max_ch * sizeof(fmt_pat_cell_t));
  for (int c = 0; c < max_ch; c++) {
    int gch = ch_off + c;
    if (gch < 0 || gch >= F_song.nch) continue;
    uint8_t pidx = F_song.orders[gch][F_cur_ord];
    const fur_cell_t *pat = F_song.pats[gch][pidx];
    if (!pat) continue;
    int mv = F_ch[gch].max_vol ? F_ch[gch].max_vol : 15;
    for (int r = 0; r < rows; r++) {
      const fur_cell_t *sc = &pat[r];
      fmt_pat_cell_t *dc = &dst[r * max_ch + c];
      if (sc->note == FUR_NOTE_OFF) dc->note = 255;
      else if (sc->note == FUR_NOTE_REL || sc->note == FUR_NOTE_MACRO_REL) dc->note = 254;
      else if (sc->note < 180) {
        int n = (int)sc->note - 60 + 1; // C-0 -> 1 .. B-9 -> 120
        if (n < 1) n = 1;
        if (n > 120) n = 120;
        dc->note = (uint8_t)n;
      }
      if (sc->ins < 255) dc->ins = (uint8_t)((sc->ins + 1) <= 99 ? (sc->ins + 1) : 99);
      if (sc->vol < 255) {
        int v64 = ((int)sc->vol * 64) / mv;
        if (v64 > 64) v64 = 64;
        dc->vol = (uint8_t)(v64 + 1);
      }
      if (sc->nfx > 0) {
        uint8_t fx = sc->fx[0];
        dc->eff = (fx < 10) ? (uint8_t)('0' + fx) : ((fx < 36) ? (uint8_t)('A' + (fx - 10)) : (uint8_t)'X');
        dc->par = sc->val[0];
      }
    }
  }
  return rows;
}

int fur_fpga_inst_name(int idx1, char *dst, int cap) {
  if (!dst || cap <= 0) return 0;
  dst[0] = 0;
  if (!F_active || idx1 < 1 || idx1 > F_song.nins) return 0;
  const fur_inst_t *ins = F_song.ins[idx1 - 1];
  if (!ins || !ins->name[0]) return 0;
  int i = 0;
  for (; ins->name[i] && i < cap - 1; i++) dst[i] = ins->name[i];
  dst[i] = 0;
  return 1;
}

int fur_fpga_chan_state(fmt_chan_state_t *out, int max_ch) {
  if (!F_active || !out || max_ch <= 0) return 0;
  int n = F_song.nch < max_ch ? F_song.nch : max_ch;
  for (int i = 0; i < n; i++) {
    const fur_ch_t *ch = &F_ch[i];
    out[i].active = (ch->active && ch->vu > 0) ? 1 : 0;
    int psum = (int)ch->pan_l + (int)ch->pan_r;
    out[i].pan = psum > 0 ? (uint8_t)((ch->pan_r * 255) / psum) : 128;
    out[i].vol = (uint8_t)(ch->vu >> 2);
    out[i].ins = (ch->ins >= 0 && ch->ins < 99) ? (uint8_t)(ch->ins + 1) : 0;
    out[i].fx_kind = ch->fx_kind;
    out[i].eff = ch->last_fx;
    out[i].par = ch->last_val;
    out[i].pad = 0;
  }
  return n;
}

int fur_fpga_chan_scope(int ch_idx, int16_t *dst, int n) {
  if (!F_active || !dst || n <= 0 || ch_idx < 0 || ch_idx >= F_song.nch) return 0;
  const fur_ch_t *ch = &F_ch[ch_idx];
  int32_t amp = (int32_t)ch->vu * 96;
  if (!ch->active || amp == 0) {
    memset(dst, 0, (size_t)n * sizeof(int16_t));
    return n;
  }
  uint32_t fq8 = fur_note_freq_q8(ch->cur_note, ch->pitch_64);
  uint32_t inc = fq8 * 349u; // (1<<24)/48000 = 349.5 -> fast 32-bit scope phase increment!
  uint32_t ph = F_scope_ph[ch_idx];
  for (int i = 0; i < n; i++) {
    dst[i] = (int16_t)((ph & 0x80000000u) ? amp : -amp);
    ph += inc;
  }
  F_scope_ph[ch_idx] = ph;
  return n;
}
