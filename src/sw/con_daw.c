// NextDAW (.daw) ZX Spectrum Next 9-Channel (3x AY-3-8912 TurboSound Next) Replayer
// for Cubic Player 1.0 (Karabas Edition).
//
// Format: "NextDAW F\x01" -> PATC (64 x 91 B patches) -> SEQ (clips & 6-byte notes, 96 ticks/bar)
//         -> 9 x TRAC (timeline clip placements, transpose, mute) -> PRJS (BPM, loop) -> END.
// Pure 32-bit integer synthesis on 3x vgm_ay_t (1.75 MHz ABC stereo) + 3x shadow Delay/Chorus AY.
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include "con_fpga.h"
#include "vgm_chips.h"

#define DAW_AY_CLOCK       1773400u
#define DAW_TONE_NUM       ((uint32_t)(((uint64_t)DAW_AY_CLOCK << 16) / (8ull * CON_SR)))
#define DAW_MAX_PATCHES    64
#define DAW_MAX_CLIPS      512
#define DAW_NUM_TRACKS     9
#define DAW_TICKS_PER_BAR  96u
#define DAW_DLY_RING       32u
#define DAW_DLY_MASK       (DAW_DLY_RING - 1u)

// AY-3-8912 12-bit tone periods @ 1.75 MHz (1750000 / 16 = 109375 Hz), note 57 = A4 (440 Hz)
static const uint16_t daw_period_tab[96] = {
  // Oct 0 (C0..B0) - clamped to 4095
  4095, 4095, 4095, 4095, 4095, 4095, 4095, 4095, 4095, 3977, 3754, 3543,
  // Oct 1 (C1..B1)
  3344, 3157, 2979, 2812, 2654, 2505, 2365, 2232, 2107, 1989, 1877, 1772,
  // Oct 2 (C2..B2)
  1672, 1578, 1490, 1406, 1327, 1253, 1182, 1116, 1053,  994,  938,  886,
  // Oct 3 (C3..B3)
   836,  789,  745,  703,  664,  626,  591,  558,  527,  497,  469,  443,
  // Oct 4 (C4..B4)
   418,  395,  372,  352,  332,  313,  296,  279,  263,  249,  235,  221,
  // Oct 5 (C5..B5)
   209,  197,  186,  176,  166,  157,  148,  139,  132,  124,  117,  111,
  // Oct 6 (C6..B6)
   105,   99,   93,   88,   83,   78,   74,   70,   66,   62,   59,   55,
  // Oct 7 (C7..B7)
    52,   49,   47,   44,   41,   39,   37,   35,   33,   31,   29,   28
};

// 32-step signed sine table (-64..+64) for musical vibrato
static const int8_t daw_vib_sin[32] = {
    0,  12,  24,  36,  45,  53,  59,  63,
   64,  63,  59,  53,  45,  36,  24,  12,
    0, -12, -24, -36, -45, -53, -59, -63,
  -64, -63, -59, -53, -45, -36, -24, -12
};

// ADSR duration tables (ticks for full 0..15 / 15..0 sweep on logarithmic 3 dB/step AY DAC):
//   Attack:  fast punchy attack for A=1..3 (2..4 ticks), slow swell for A=10 (64 ticks, Riser).
//   Dec/Rel: calibrated to ZXArt p10/p90 dynamics (Only You D=4/R=3 -> ~32t, Don't Go D=7/R=7 -> ~56t).
static const uint16_t daw_atk_ticks[16] = {
    1,   1,   2,   4,   6,  10,  15,  22,
   32,  46,  64,  88, 118, 156, 204, 260
};
static const uint16_t daw_dec_ticks[16] = {
    1,   8,  16,  24,  32,  40,  48,  56,
   66,  78,  92, 110, 132, 160, 196, 240
};

typedef struct {
  uint8_t  attack, decay, sustain, release;
  uint8_t  vib_delay, vib_speed, vib_depth, vib_ramp;
  uint8_t  dly_vol, dly_decay, dly_time;
  int8_t   dly_detune;
  uint8_t  slide_mode, slide_speed;
  int8_t   transpose, finetune, env_detune;
  uint8_t  flags;
  uint8_t  env_shape, env_div;
  uint8_t  arp_tab[16];
  uint8_t  arp_ls, arp_le, arp_mode, arp_spd;
  uint8_t  vol_tab[16];
  uint8_t  vol_ls, vol_le, vol_spd;
  uint8_t  noi_tab[16];
  uint8_t  noi_ls, noi_le, noi_spd;
  char     name[13];
} daw_patch_t;

typedef struct {
  uint32_t notes_off;
  uint8_t  bars;
  uint8_t  dpat;
  uint8_t  n_notes;
  uint8_t  pad;
} daw_clip_t;

typedef struct {
  uint16_t tp;
  uint8_t  vol;
  uint8_t  tone_on;
} daw_dly_slot_t;

typedef struct {
  uint32_t ents_off;
  uint16_t cl_idx;         // active clip on this track (0xFFFF none)
  uint16_t c_bar;
  int8_t   trk_tr;
  uint8_t  n_ents;
  uint8_t  active;         // 1 = voice producing sound
  uint8_t  gate;           // 1 = note held, 0 = released
  uint8_t  just_off;       // 1 = gate ended on previous tick (for back-to-back legato)
  uint8_t  patch_id;
  uint8_t  base_note;      // raw note + track_transpose + patch.transpose
  uint8_t  vel;            // 0..31
  uint16_t note_rem;       // remaining note duration in ticks
  // ADSR state (Q8: 0..3840)
  uint8_t  env_phase;      // 0=off, 1=atk, 2=dec, 3=sus, 4=rel
  int32_t  env_q8;
  // Pitch & slide
  int32_t  cur_tp_q8;
  int32_t  tgt_tp_q8;
  int32_t  slide_step_q8;
  // Tables
  uint8_t  arp_idx, arp_cnt, arp_dir;
  uint8_t  vol_idx, vol_cnt;
  uint8_t  noi_idx, noi_cnt;
  // Vibrato
  uint16_t vib_age;
  uint16_t vib_ph;         // Q4 index into daw_vib_sin
  // Hardware env retrigger flag
  uint8_t  env_retrig;
  // Active output snapshot
  uint16_t out_tp;
  uint8_t  out_vol;        // 0..15 or 0x10 (hw env)
  uint8_t  out_tone_on;
  uint8_t  out_noise_on;
  uint8_t  out_noise_per;
  uint8_t  vu;
  // Delay/Chorus ring buffer
  daw_dly_slot_t dly_ring[DAW_DLY_RING];
  uint8_t  dly_wr;
} daw_voice_t;

typedef struct {
  const uint8_t *raw;
  uint32_t       raw_len;
  uint8_t        n_patches;
  uint16_t       n_clips;
  uint8_t        bpm;
  uint16_t       loop_bar;
  uint16_t       end_bar;
  uint32_t       total_ticks;
  uint32_t       loop_tick;
  uint32_t       cur_tick;
  uint32_t       spt_q8;        // output samples per sequencer tick (Q8)
  uint32_t       samp_acc_q8;
  uint32_t       total_samps;
  uint32_t       song_samps;
  uint8_t        active;
  uint8_t        resolve;
  uint8_t        main_act[3], dly_act[3];
  uint8_t        last_env_shape[3];
  int32_t        dc_pl, dc_pr, dc_hl, dc_hr;

  daw_patch_t    patches[DAW_MAX_PATCHES];
  daw_clip_t     clips[DAW_MAX_CLIPS];
  daw_voice_t    voices[DAW_NUM_TRACKS];
  vgm_ay_t       ay[3];
  vgm_ay_t       dly_ay[3];
} daw_state_t;

static daw_state_t *D = NULL;

// Skip redundant AY register writes and use single 32-bit DIVU for tone/env periods.
static inline void daw_w(vgm_ay_t *a, uint8_t reg, uint8_t val) {
  if (a->regs[reg & 15u] != val) (vgm_ay_write)(a, reg, val);
}
static inline void daw_set_tone(vgm_ay_t *a, int sub, uint16_t tp) {
  if (tp < 1u) tp = 1u;
  uint8_t lo = (uint8_t)(tp & 0xFFu), hi = (uint8_t)((tp >> 8) & 0x0Fu);
  int r = sub * 2;
  if (a->regs[r] != lo || a->regs[r + 1] != hi) {
    a->regs[r] = lo;
    a->regs[r + 1] = hi;
    a->tinc[sub] = DAW_TONE_NUM / (uint32_t)tp;
  }
}
static inline void daw_set_env_per(vgm_ay_t *a, uint16_t ep) {
  if (ep < 1u) ep = 1u;
  uint8_t lo = (uint8_t)(ep & 0xFFu), hi = (uint8_t)((ep >> 8) & 0xFFu);
  if (a->regs[11] != lo || a->regs[12] != hi) {
    a->regs[11] = lo;
    a->regs[12] = hi;
    a->einc_ph = DAW_TONE_NUM / (uint32_t)ep;
  }
}
#define vgm_ay_write(a, r, v) daw_w((a), (r), (v))

static inline uint16_t daw_rd16(const uint8_t *p) {
  return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static inline uint16_t daw_note_to_tp(int note) {
  if (note < 0) note = 0;
  if (note > 95) note = 95;
  return daw_period_tab[note];
}

static void daw_trigger_note(int ch, uint8_t raw_note, uint16_t dur, uint8_t vel,
                             int8_t trk_trans, uint8_t patch_id) {
  daw_voice_t *v = &D->voices[ch];
  if (patch_id >= D->n_patches) patch_id = 0;
  const daw_patch_t *p = &D->patches[patch_id];

  int eff = (int)raw_note + (int)trk_trans + (int)p->transpose;
  if (eff < 0) eff = 0;
  if (eff > 95) eff = 95;

  int32_t tp = (int32_t)daw_note_to_tp(eff) + (int32_t)p->finetune;
  if (tp < 1) tp = 1;
  if (tp > 4095) tp = 4095;

  int was_active = v->active && v->env_phase != 0;
  int was_legato = was_active && (v->gate || v->just_off);
  v->patch_id  = patch_id;
  v->base_note = (uint8_t)eff;
  v->vel       = vel > 31 ? 31 : vel;
  v->note_rem  = dur ? dur : 1;
  v->gate      = 1;
  v->just_off  = 0;
  v->active    = 1;
  v->tgt_tp_q8 = tp << 8;

  // Slide mode: 1 = Always Portamento (while active), 2 = Legato Glide (overlapping / back-to-back notes)
  // r[13] (slide_speed): smaller = faster glide (1..2 = 1-2 ticks, 9 = ~9 ticks, 63 = slow)
  int do_glide = 0;
  if ((p->flags & 0x20u) && p->slide_speed != 0) {
    if (p->slide_mode == 1 && was_active) do_glide = 1;
    else if (p->slide_mode == 2 && was_legato) do_glide = 1;
  }
  if (!do_glide) {
    v->cur_tp_q8 = tp << 8;
    v->slide_step_q8 = 0;
  } else {
    int32_t adiff = v->tgt_tp_q8 - v->cur_tp_q8;
    if (adiff < 0) adiff = -adiff;
    int32_t ticks = (int32_t)p->slide_speed;
    if (p->slide_mode == 1) {
      // Mode 1 (Portamento): speed 1..63 maps to ~1..8 ticks (calibrated to MainMel=6, Lead1=10, StartLead3=63)
      ticks = (ticks >> 3) + 1;
    }
    if (ticks < 1) ticks = 1;
    int32_t st = (adiff + ticks - 1) / ticks;
    if (st < 32) st = 32;
    v->slide_step_q8 = st;
  }

  // Reset tables
  v->arp_idx = 0; v->arp_cnt = 0; v->arp_dir = 0;
  v->vol_idx = 0; v->vol_cnt = 0;
  v->noi_idx = 0; v->noi_cnt = 0;
  v->vib_age = 0; v->vib_ph  = 0;
  v->env_retrig = 1;

  // Initialize ADSR (preserve current level on legato glide to avoid rapid-note dips)
  if (p->attack == 0) {
    v->env_q8 = 15 << 8;
    if (p->decay == 0 || p->sustain >= 15) {
      v->env_q8 = (int32_t)p->sustain << 8;
      // Handle ADSR=(0,0,0,0) patches (used with VOL table or HW Env)
      if (p->attack == 0 && p->decay == 0 && p->sustain == 0 && p->release == 0) {
        v->env_q8 = 15 << 8;
      }
      v->env_phase = 3; // sustain
    } else {
      v->env_phase = 2; // decay
    }
  } else {
    // Do not drop an already-sounding envelope to zero on retrigger (avoids 0-volume holes on beat hits)
    if (!was_active) {
      v->env_q8 = (p->attack <= 4u) ? (5 << 8) : 0;
    } else if (v->env_q8 < (4 << 8) && p->attack <= 4u) {
      v->env_q8 = 4 << 8;
    }
    v->env_phase = 1; // attack
  }
}

static void daw_step_table(uint8_t *idx, uint8_t *cnt, uint8_t ls, uint8_t le, uint8_t spd) {
  if (spd == 0) spd = 1;
  if (++(*cnt) >= spd) {
    *cnt = 0;
    if (*idx >= le) {
      *idx = (ls <= le) ? ls : le;
    } else {
      (*idx)++;
    }
    if (*idx > 15) *idx = 15;
  }
}

static void daw_tick_sequencer(void) {
  uint32_t tick = D->cur_tick;
  uint32_t bar  = tick / DAW_TICKS_PER_BAR;
  uint32_t in_bar = tick - bar * DAW_TICKS_PER_BAR;

  // 1. Resolve active clip per track once per bar, then scan only that clip
  if (in_bar == 0u || D->resolve) {
    D->resolve = 0;
    for (int t = 0; t < DAW_NUM_TRACKS; t++) {
      daw_voice_t *v = &D->voices[t];
      v->cl_idx = 0xFFFFu;
      const uint8_t *ep = D->raw + v->ents_off;
      for (int e = 0; e < (int)v->n_ents; e++, ep += 5) {
        uint32_t c_bar = ep[0];
        if (c_bar > bar) continue;
        uint16_t cid = daw_rd16(ep + 3);
        if (cid >= D->n_clips) continue;
        if (bar >= c_bar + (uint32_t)D->clips[cid].bars) continue;
        if (v->cl_idx == 0xFFFFu || c_bar >= v->c_bar) {
          v->cl_idx = cid; v->c_bar = (uint16_t)c_bar; v->trk_tr = (int8_t)ep[1];
        }
      }
    }
  }
  for (int t = 0; t < DAW_NUM_TRACKS; t++) {
    daw_voice_t *v = &D->voices[t];
    if (v->cl_idx == 0xFFFFu) continue;
    const daw_clip_t *cl = &D->clips[v->cl_idx];
    uint32_t rel_tick = (bar - v->c_bar) * DAW_TICKS_PER_BAR + in_bar;
    const uint8_t *np = D->raw + cl->notes_off;
    for (int ni = 0; ni < (int)cl->n_notes; ni++, np += 6) {
      if (np[0] >= 0x80u) continue;
      if ((uint32_t)daw_rd16(np + 1) != rel_tick) continue;
      uint8_t po  = np[5];
      uint8_t pid = (po < D->n_patches) ? po : cl->dpat;
      daw_trigger_note(t, np[0], np[3], np[4], v->trk_tr, pid);
    }
  }

  // 2. Advance voice synthesis & collect AY registers for all 3 chips
  uint8_t mix_reg[3]   = { 0x3Fu, 0x3Fu, 0x3Fu };
  uint8_t noise_per[3] = { 0, 0, 0 };
  uint8_t noise_set[3] = { 0, 0, 0 };
  uint8_t dly_mix[3]   = { 0x3Fu, 0x3Fu, 0x3Fu };

  for (int ch = 0; ch < DAW_NUM_TRACKS; ch++) {
    daw_voice_t *v = &D->voices[ch];
    int chip = ch / 3;
    int sub  = ch % 3;
    const daw_patch_t *p = &D->patches[v->patch_id];

    // Note duration countdown -> Release
    v->just_off = 0;
    if (v->active && v->gate) {
      if (v->note_rem > 0) {
        v->note_rem--;
        if (v->note_rem == 0) {
          v->gate = 0;
          v->just_off = 1;
          if (v->env_phase != 0) v->env_phase = 4; // release
        }
      }
    }

    // ADSR update (exponential tick curve calibrated to ZXArt reference recordings)
    int adsr_zero = (p->attack == 0 && p->decay == 0 && p->sustain == 0 && p->release == 0);
    if (v->active) {
      if (v->env_phase == 1) { // Attack
        uint16_t at = daw_atk_ticks[p->attack & 15u];
        int32_t step = (15 << 8) / (int32_t)at;
        if (step < 8) step = 8;
        v->env_q8 += step;
        if (v->env_q8 >= (15 << 8)) {
          v->env_q8 = 15 << 8;
          v->env_phase = (p->decay == 0 || p->sustain >= 15) ? 3 : 2;
          if (v->env_phase == 3) v->env_q8 = (int32_t)p->sustain << 8;
        }
      } else if (v->env_phase == 2) { // Decay
        uint16_t dt = daw_dec_ticks[p->decay & 15u];
        int32_t step = (15 << 8) / (int32_t)dt;
        if (step < 6) step = 6;
        v->env_q8 -= step;
        int32_t sus_q8 = (int32_t)p->sustain << 8;
        if (v->env_q8 <= sus_q8) {
          v->env_q8 = sus_q8;
          v->env_phase = 3;
          if (p->sustain == 0 && !(p->flags & 0x80u) && !(p->flags & 0x02u)) {
            v->env_phase = 0;
            v->active = 0;
          }
        }
      } else if (v->env_phase == 4) { // Release
        if (p->release == 0 || adsr_zero) {
          v->env_q8 = 0;
          v->env_phase = 0;
          v->active = 0;
        } else {
          uint16_t rt = daw_dec_ticks[p->release & 15u];
          int32_t step = (15 << 8) / (int32_t)rt;
          if (step < 6) step = 6;
          v->env_q8 -= step;
          if (v->env_q8 <= 0) {
            v->env_q8 = 0;
            v->env_phase = 0;
            v->active = 0;
          }
        }
      }
    }

    if (!v->active) {
      v->out_vol = 0;
      v->out_tone_on = 0;
      v->out_noise_on = 0;
      v->vu = 0;
      vgm_ay_write(&D->ay[chip], (uint8_t)(8 + sub), 0);
    } else {
      // Slide / Glide (linear step towards tgt_tp_q8; smaller slide_speed = faster)
      if ((p->flags & 0x20u) && p->slide_mode != 0 && p->slide_speed != 0 && v->slide_step_q8 > 0) {
        int32_t diff = v->tgt_tp_q8 - v->cur_tp_q8;
        if (diff > 0) {
          v->cur_tp_q8 += v->slide_step_q8;
          if (v->cur_tp_q8 > v->tgt_tp_q8) v->cur_tp_q8 = v->tgt_tp_q8;
        } else if (diff < 0) {
          v->cur_tp_q8 -= v->slide_step_q8;
          if (v->cur_tp_q8 < v->tgt_tp_q8) v->cur_tp_q8 = v->tgt_tp_q8;
        }
      } else {
        v->cur_tp_q8 = v->tgt_tp_q8;
      }

      // Arpeggio table
      int32_t tp = v->cur_tp_q8 >> 8;
      if (p->flags & 0x04u) {
        int semi = (int)(p->arp_tab[v->arp_idx] & 0x7Fu) - 64;
        if (semi != 0) {
          tp = (int32_t)daw_note_to_tp((int)v->base_note + semi) + (int32_t)p->finetune;
        }
        daw_step_table(&v->arp_idx, &v->arp_cnt, p->arp_ls, p->arp_le, p->arp_spd);
      }

      // Vibrato
      if ((p->flags & 0x10u) && p->vib_depth > 0) {
        if (v->vib_age >= p->vib_delay) {
          int32_t sinv = daw_vib_sin[(v->vib_ph >> 4) & 31u];
          int32_t dep  = (int32_t)(p->vib_depth >> 4);
          int32_t ramp = (int32_t)(v->vib_age - p->vib_delay) + 1;
          if (p->vib_ramp > 1 && ramp < (int32_t)p->vib_ramp * 4) {
            dep = (dep * ramp) / ((int32_t)p->vib_ramp * 4);
          }
          int32_t delta = (tp * sinv * dep) >> 14;
          tp += delta;
          uint16_t spd = (uint16_t)((p->vib_speed + 1u) * 4u);
          v->vib_ph = (uint16_t)((v->vib_ph + spd) & 511u);
        }
        v->vib_age++;
      }

      if (tp < 1) tp = 1;
      if (tp > 4095) tp = 4095;

      // Volume + Tone gate from VOL table
      int32_t vol = (v->env_q8 + 128) >> 8;
      if (vol < 0) vol = 0;
      if (vol > 15) vol = 15;
      int tone_on = 1;
      if (p->flags & 0x02u) {
        uint8_t ve = p->vol_tab[v->vol_idx];
        if (ve & 0x80u) tone_on = 0;
        int32_t tv = (int32_t)(ve & 0x0Fu);
        vol = adsr_zero ? tv : ((vol * tv + 7) / 15);
        daw_step_table(&v->vol_idx, &v->vol_cnt, p->vol_ls, p->vol_le, p->vol_spd);
      } else if ((p->flags & 0x80u) && adsr_zero && p->vol_le > 0) {
        // Hardware-envelope guitar/stab patches (Gtr1/Gtr2) use vol_tab bit 7 to mute tone after attack
        uint8_t ve = p->vol_tab[v->vol_idx];
        if (ve & 0x80u) tone_on = 0;
        daw_step_table(&v->vol_idx, &v->vol_cnt, p->vol_ls, p->vol_le, p->vol_spd);
      }

      // Noise table
      int noise_on = 0;
      uint8_t nper = 0;
      if (p->flags & 0x08u) {
        uint8_t ne = p->noi_tab[v->noi_idx];
        if (!(ne & 0x80u)) {
          noise_on = 1;
          nper = ne & 0x1Fu;
        }
        daw_step_table(&v->noi_idx, &v->noi_cnt, p->noi_ls, p->noi_le, p->noi_spd);
      }

      // Apply velocity scaling (vel 0..31)
      if (v->vel < 31) vol = (vol * (int32_t)v->vel + 15) / 31;

      // Write AY chip registers (fast 32-bit DIVU tone/env period update)
      daw_set_tone(&D->ay[chip], sub, (uint16_t)tp);

      if (p->flags & 0x80u) {
        // Hardware envelope mode:
        // Sawtooth (0x08/0x0C) is 256 clocks/cycle -> tp>>4 matches tone; Triangle (0x0A/0x0E) is 512 -> tp>>5.
        uint8_t shape = p->env_shape ? p->env_shape : 0x08u;
        int is_tri = ((shape == 0x0Au) || (shape == 0x0Eu));
        int max_sh = is_tri ? 5 : 4;
        if (!tone_on && !noise_on && adsr_zero && v->vol_idx >= 3) {
          // Percussive HW-env guitar (Gtr1/Gtr2 VOL=0f 8f 8f...): keep true HW envelope for 3 ticks, then silence
          vgm_ay_write(&D->ay[chip], (uint8_t)(8 + sub), 0);
          v->out_vol = 0;
          v->vu = 0;
        } else {
          int sh = p->env_div;
          if (sh > max_sh) sh = max_sh;
          int32_t ep = (tp >> sh) + (int32_t)p->env_detune;
          if (ep < 1) ep = 1;
          if (ep > 65535) ep = 65535;
          daw_set_env_per(&D->ay[chip], (uint16_t)ep);
          if (v->env_retrig) {
            (vgm_ay_write)(&D->ay[chip], 13, shape);
            D->last_env_shape[chip] = shape;
            v->env_retrig = 0;
          }
          vgm_ay_write(&D->ay[chip], (uint8_t)(8 + sub), 0x10u);
          v->out_vol = 0x10u;
          v->vu = 220;
        }
      } else {
        vgm_ay_write(&D->ay[chip], (uint8_t)(8 + sub), (uint8_t)(vol & 0x0Fu));
        v->out_vol = (uint8_t)(vol & 0x0Fu);
        v->vu = (uint8_t)(vol * 17);
      }

      if (tone_on) mix_reg[chip] &= (uint8_t)~(1u << sub);
      if (noise_on) {
        mix_reg[chip] &= (uint8_t)~(8u << sub);
        noise_per[chip] = nper;
        noise_set[chip] = 1;
      }

      v->out_tp = (uint16_t)tp;
      v->out_tone_on = (uint8_t)tone_on;
      v->out_noise_on = (uint8_t)noise_on;
      v->out_noise_per = nper;
    }

    // Shadow Delay / Chorus AY channel (when patch has bit 6 = 0x40)
    // Record current frame into ring buffer (with feedback echo when dly_time >= 2 and dly_decay > 0)
    daw_dly_slot_t *wr = &v->dly_ring[v->dly_wr];
    wr->tp      = v->out_tp;
    wr->vol     = (v->out_vol == 0x10u) ? 12u : v->out_vol;
    wr->tone_on = v->out_tone_on && (v->active != 0);

    int dly_vol = 0;
    uint16_t dly_tp = 0;
    if (p->flags & 0x40u) {
      // NextDAW Delay/Doubler modes (verified against official ZXArt recordings):
      //   dly_time == 0 -> Sub-octave (-12 semitones, 0-tick lag)
      //   dly_time == 1 -> Octave-up  (+12 semitones, 0-tick lag)
      //   dly_time >= 2 -> Stereo Echo Delay (dly_time ticks lag, same octave, feedback via dly_decay)
      uint32_t dt = p->dly_time;
      uint32_t lag = (dt <= 1u) ? 0u : (dt >= DAW_DLY_RING ? (DAW_DLY_RING - 1u) : dt);
      uint32_t rd_i = (v->dly_wr - lag) & DAW_DLY_MASK;
      const daw_dly_slot_t *rd = &v->dly_ring[rd_i];
      if (rd->tone_on && rd->vol > 0 && p->dly_vol > 0) {
        int32_t tp2 = (int32_t)rd->tp;
        if (dt == 0u)      tp2 = (tp2 << 1) + (int32_t)p->dly_detune;
        else if (dt == 1u) tp2 = (tp2 >> 1) + (int32_t)p->dly_detune;
        else               tp2 = tp2 + (int32_t)p->dly_detune;
        if (tp2 < 1) tp2 = 1;
        if (tp2 > 4095) tp2 = 4095;
        dly_tp = (uint16_t)tp2;
        // Logarithmic AY volume attenuation: dly_vol=15 -> 0 dB, dly_vol=13 -> -6 dB (2 AY steps), etc.
        int32_t att = 15 - (int32_t)p->dly_vol;
        dly_vol = (int32_t)rd->vol - att;
        if (dly_vol < 0) dly_vol = 0;
        if (dly_vol > 15) dly_vol = 15;
        // Multi-tap feedback when main voice is quieter than the echo tail
        if (dt >= 2u && p->dly_decay > 0) {
          int fb_step = (int)p->dly_decay;
          if (fb_step > 4) fb_step = (fb_step + 1) >> 1;
          int fb = (int)rd->vol - fb_step;
          if (fb > (int)wr->vol && fb > 2) {
            wr->tp = rd->tp;
            wr->vol = (uint8_t)fb;
            wr->tone_on = 1;
          }
        }
      }
    }
    v->dly_wr = (uint8_t)((v->dly_wr + 1u) & DAW_DLY_MASK);

    // Map shadow channel with reversed L/R sub-index (2-sub) for stereo spread (Center -> Right)
    int dsub = (sub == 1) ? 2 : (2 - sub);
    if (dly_vol > 0) {
      daw_set_tone(&D->dly_ay[chip], dsub, dly_tp);
      vgm_ay_write(&D->dly_ay[chip], (uint8_t)(8 + dsub), (uint8_t)dly_vol);
      dly_mix[chip] &= (uint8_t)~(1u << dsub);
    } else {
      vgm_ay_write(&D->dly_ay[chip], (uint8_t)(8 + dsub), 0);
    }
  }

  for (int c = 0; c < 3; c++) {
    D->main_act[c] = 0; D->dly_act[c] = (uint8_t)(dly_mix[c] != 0x3Fu);
  }
  for (int ch = 0; ch < DAW_NUM_TRACKS; ch++)
    if (D->voices[ch].out_vol) D->main_act[ch / 3] = 1;
  for (int c = 0; c < 3; c++) {
    if (noise_set[c]) vgm_ay_write(&D->ay[c], 6, noise_per[c]);
    vgm_ay_write(&D->ay[c], 7, mix_reg[c]);
    vgm_ay_write(&D->dly_ay[c], 7, dly_mix[c]);
  }

  // Advance song tick & loop seamlessly
  D->cur_tick++;
  if (D->cur_tick >= D->total_ticks) {
    D->cur_tick = D->loop_tick;
    D->resolve = 1;
    if (D->cur_tick >= D->total_ticks) D->cur_tick = 0;
  }
}

static int daw_start(const uint8_t *raw, uint32_t size, char *title, int title_cap, char *err, int err_cap) {
  (void)err_cap;
  if (!raw || size < 64u || memcmp(raw, "NextDAW ", 8) != 0) {
    strcpy(err, "DAW: bad NextDAW header");
    return -1;
  }

  // Place state in zero-wait-state SRAM (con_ram 64 KB)
  if (sizeof(daw_state_t) > sizeof(con_ram)) {
    strcpy(err, "DAW: state overflow");
    return -1;
  }
  D = (daw_state_t *)(void *)con_ram;
  memset(D, 0, sizeof(*D));
  // Keep the song in fast SRAM when it fits (avoids SDRAM stalls in the tick loop)
  {
    uint32_t off = (uint32_t)((sizeof(daw_state_t) + 15u) & ~15u);
    if (off + size <= sizeof(con_ram)) {
      uint8_t *dst = con_ram + off;
      memcpy(dst, raw, size);
      raw = dst;
    }
  }
  D->raw = raw;
  D->raw_len = size;

  uint32_t pos = 10u;
  if (pos + 5u > size || memcmp(raw + pos, "PATC", 4) != 0) {
    strcpy(err, "DAW: missing PATC");
    return -1;
  }
  pos += 4u;
  uint8_t n_pat = raw[pos++];
  if (n_pat == 0 || n_pat > DAW_MAX_PATCHES || pos + (uint32_t)n_pat * 91u > size) {
    strcpy(err, "DAW: bad PATC table");
    return -1;
  }
  D->n_patches = n_pat;
  for (int i = 0; i < (int)n_pat; i++) {
    const uint8_t *r = raw + pos;
    daw_patch_t *p = &D->patches[i];
    p->attack      = r[0];
    p->decay       = r[1];
    p->sustain     = r[2];
    p->release     = r[3];
    p->vib_delay   = r[4];
    p->vib_speed   = r[5];
    p->vib_depth   = r[6];
    p->vib_ramp    = r[7];
    p->dly_vol     = r[8];
    p->dly_decay   = r[9];
    p->dly_time    = r[10];
    p->dly_detune  = (int8_t)r[11];
    p->slide_mode  = r[12];
    p->slide_speed = r[13];
    p->transpose   = (int8_t)r[14];
    p->finetune    = (int8_t)r[15];
    p->env_detune  = (int8_t)r[16];
    p->flags       = r[17];
    p->env_shape   = r[18];
    p->env_div     = r[19];
    memcpy(p->arp_tab, r + 20, 16);
    p->arp_ls      = r[36] & 15u;
    p->arp_le      = r[37] & 15u;
    p->arp_mode    = r[38];
    p->arp_spd     = r[39] ? r[39] : 1u;
    memcpy(p->vol_tab, r + 40, 16);
    p->vol_ls      = r[56] & 15u;
    p->vol_le      = r[57] & 15u;
    p->vol_spd     = r[58] ? r[58] : 1u;
    memcpy(p->noi_tab, r + 59, 16);
    p->noi_ls      = r[75] & 15u;
    p->noi_le      = r[76] & 15u;
    p->noi_spd     = r[77] ? r[77] : 1u;
    memcpy(p->name, r + 78, 12);
    p->name[12] = 0;
    pos += 91u;
  }

  // SEQ chunk
  if (pos + 6u > size || memcmp(raw + pos, "SEQ ", 4) != 0) {
    strcpy(err, "DAW: missing SEQ");
    return -1;
  }
  pos += 4u;
  uint16_t n_seq = daw_rd16(raw + pos);
  pos += 2u;
  D->n_clips = (n_seq <= DAW_MAX_CLIPS) ? n_seq : DAW_MAX_CLIPS;
  for (uint16_t s = 0; s < n_seq; s++) {
    if (pos + 11u > size) { strcpy(err, "DAW: truncated SEQ"); return -1; }
    uint8_t bars = (uint8_t)(raw[pos + 8] + 1u);
    uint8_t dpat = raw[pos + 9];
    uint8_t nn   = raw[pos + 10];
    pos += 11u;
    if (pos + (uint32_t)nn * 6u > size) { strcpy(err, "DAW: truncated notes"); return -1; }
    if (s < DAW_MAX_CLIPS) {
      D->clips[s].notes_off = pos;
      D->clips[s].bars      = bars;
      D->clips[s].dpat      = dpat;
      D->clips[s].n_notes   = nn;
    }
    pos += (uint32_t)nn * 6u;
  }

  // 9 x TRAC chunks
  uint32_t max_bar = 1u;
  uint32_t min_bar = 0xFFFFu;
  for (int t = 0; t < DAW_NUM_TRACKS; t++) {
    if (pos + 18u > size || memcmp(raw + pos, "TRAC", 4) != 0) {
      strcpy(err, "DAW: missing TRAC");
      return -1;
    }
    pos += 4u;
    uint8_t n_ents = raw[pos + 13];
    pos += 14u;
    if (pos + (uint32_t)n_ents * 5u > size) { strcpy(err, "DAW: truncated TRAC"); return -1; }
    D->voices[t].ents_off = pos;
    D->voices[t].n_ents   = n_ents;
    for (int e = 0; e < (int)n_ents; e++) {
      const uint8_t *ep = raw + pos + (uint32_t)e * 5u;
      uint32_t sb = ep[0];
      if (sb < min_bar) min_bar = sb;
      uint16_t cid = daw_rd16(ep + 3);
      uint32_t end_b = sb + ((cid < D->n_clips) ? (uint32_t)D->clips[cid].bars : 1u);
      if (end_b > max_bar) max_bar = end_b;
    }
    pos += (uint32_t)n_ents * 5u;
  }

  // PRJS chunk (project settings: BPM, loop start/end)
  D->bpm = 125u;
  D->loop_bar = (min_bar < max_bar) ? (uint16_t)min_bar : 0u;
  D->end_bar = (uint16_t)max_bar;
  if (pos + 20u <= size && memcmp(raw + pos, "PRJS", 4) == 0) {
    const uint8_t *pr = raw + pos + 4u;
    if (pr[4] >= 40u && pr[4] <= 240u) D->bpm = pr[4];
    uint16_t lb = daw_rd16(pr + 7) >> 4;
    if (lb < max_bar) D->loop_bar = lb;
  }

  D->total_ticks = (uint32_t)D->end_bar * DAW_TICKS_PER_BAR;
  D->loop_tick   = (uint32_t)D->loop_bar * DAW_TICKS_PER_BAR;
  if (D->total_ticks < DAW_TICKS_PER_BAR) D->total_ticks = DAW_TICKS_PER_BAR;
  // Skip completely empty leading bars (e.g. bar 0 unused in Don't Go)
  D->cur_tick = (min_bar < max_bar) ? (min_bar * DAW_TICKS_PER_BAR) : 0u;

  // Sequencer tick rate = BPM * 24 / 60 = BPM * 2 / 5 Hz
  // samples_per_tick_q8 = (CON_SR << 8) * 5 / (BPM * 2)
  D->spt_q8 = ((uint32_t)CON_SR * 5u * 256u) / ((uint32_t)D->bpm * 2u);
  if (D->spt_q8 < (64u << 8)) D->spt_q8 = 64u << 8;
  D->samp_acc_q8 = D->spt_q8; // trigger first tick immediately
  D->resolve = 1;
  for (int t = 0; t < DAW_NUM_TRACKS; t++) D->voices[t].cl_idx = 0xFFFFu;
  D->song_samps = (uint32_t)(((uint64_t)(D->total_ticks - D->cur_tick) * (uint64_t)D->spt_q8) >> 8);

  for (int c = 0; c < 3; c++) {
    vgm_ay_init(&D->ay[c], DAW_AY_CLOCK);
    vgm_ay_init(&D->dly_ay[c], DAW_AY_CLOCK);
    D->last_env_shape[c] = 0xFFu;
  }

  D->active = 1;
  if (title_cap > 0) {
    const char *lbl = "ZX Next NextDAW (3xAY)";
    int o = 0;
    while (lbl[o] && o < title_cap - 1) { title[o] = lbl[o]; o++; }
    title[o] = 0;
  }
  return 0;
}

static int daw_render(int32_t *bl, int32_t *br, int n) {
  if (!D || !D->active) return 1;
  int done = 0;
  while (done < n) {
    if (D->samp_acc_q8 >= D->spt_q8) {
      D->samp_acc_q8 -= D->spt_q8;
      daw_tick_sequencer();
    }
    uint32_t rem = (D->spt_q8 - D->samp_acc_q8 + 255u) >> 8;
    if (rem == 0) rem = 1;
    int chunk = n - done;
    if ((uint32_t)chunk > rem) chunk = (int)rem;
    if (chunk > CON_BLK) chunk = CON_BLK;

    int32_t tl[CON_BLK], tr[CON_BLK];
    int32_t dl[CON_BLK], dr[CON_BLK];
    memset(tl, 0, (size_t)chunk * sizeof(int32_t));
    memset(tr, 0, (size_t)chunk * sizeof(int32_t));
    memset(dl, 0, (size_t)chunk * sizeof(int32_t));
    memset(dr, 0, (size_t)chunk * sizeof(int32_t));

    for (int c = 0; c < 3; c++) {
      if (D->main_act[c]) vgm_ay_render(&D->ay[c], tl, tr, chunk);
      if (D->dly_act[c])  vgm_ay_render(&D->dly_ay[c], dl, dr, chunk);
    }

    // Mix 3xAY main + shadow Delay/Doubler at equal AY chip gain (10/16) + 1-pole DC blocker
    int32_t dpl = D->dc_pl, dpr = D->dc_pr, dhl = D->dc_hl, dhr = D->dc_hr;
    for (int i = 0; i < chunk; i++) {
      int32_t sl = ((tl[i] + dl[i]) * 10) >> 4;
      int32_t sr = ((tr[i] + dr[i]) * 10) >> 4;
      dhl = sl - dpl + ((dhl * 1021) >> 10);
      dhr = sr - dpr + ((dhr * 1021) >> 10);
      dpl = sl; dpr = sr;
      bl[done + i] += dhl;
      br[done + i] += dhr;
    }
    D->dc_pl = dpl; D->dc_pr = dpr; D->dc_hl = dhl; D->dc_hr = dhr;

    D->samp_acc_q8 += (uint32_t)chunk << 8;
    D->total_samps += (uint32_t)chunk;
    done += chunk;
  }
  return 0;
}

static void daw_stop(void) {
  if (D) D->active = 0;
  D = NULL;
}

static void daw_info(fmt_info_t *o) {
  o->channels = DAW_NUM_TRACKS;
  o->samples  = D ? (int)D->n_patches : 64;
  o->order    = D ? (int)(D->cur_tick / DAW_TICKS_PER_BAR) : 0;
  o->song_len = D ? (int)D->end_bar : 1;
  o->pattern  = o->order;
  o->row      = D ? (int)((D->cur_tick % DAW_TICKS_PER_BAR) / 6u) : 0;
  o->speed    = 6;
  o->bpm      = D ? (int)D->bpm : 125;
  o->size     = D ? D->raw_len : 0;
}

static void daw_vu(uint8_t *vu, int max_ch) {
  int n = max_ch < DAW_NUM_TRACKS ? max_ch : DAW_NUM_TRACKS;
  for (int i = 0; i < n; i++) {
    vu[i] = D ? D->voices[i].vu : 0;
  }
}

static int daw_pos(uint32_t *cur_s, uint32_t *tot_s) {
  if (cur_s) *cur_s = D ? (D->total_samps / CON_SR) : 0;
  if (tot_s) *tot_s = D ? (D->song_samps / CON_SR) : 0;
  return 2;
}

const con_backend_t con_be_daw = {
  daw_start, daw_render, daw_stop, daw_info, daw_vu, daw_pos, NULL
};
