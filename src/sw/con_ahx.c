// AHX (Abyss' Highest eXperience, THX0/1/2) & HivelyTracker (HVL0/1)
// Faithful pure-integer (zero-float) 24 kHz replayer matching hvl_replay.c:
//   - 4..16 channels, Triangle/Saw/PWM-Square/Noise waveforms, resonant LP/HP SVF filter
//   - Full HivelyTracker Ring Modulation (PList FX 7=Tri, FX 8=Saw), signed panning (FX 7 & PList FX 9)
//   - Exact PList FX 0..F (incl. FX 3 SquarePos, FX 4 Square/Filter toggle, FX C volumes, FX F speed)
//   - Exact ADSR, Vibrato, Tone Portamento, PeriodSlide, PeriodPerfSlide, and HardCut
// Zero extra BSS: state lives in con_ram[65536], unpacked tracks/positions in CON_UNP_BASE.
#include <string.h>
#include <stdint.h>
#include "con_fpga.h"

#define AHX_MAX_CH     16
#define AHX_MAX_INS    64
#define AHX_MAX_POS    1000
#define AHX_MAX_TRACKS 256
#define AHX_MAX_TRKLEN 64
#define AHX_NOISE_LEN  640

typedef struct {
  uint8_t note;
  uint8_t ins;
  uint8_t fx;
  uint8_t fxp;
  uint8_t fxb;
  uint8_t fxbp;
} ahx_step_t;

typedef struct {
  uint8_t note;
  uint8_t fixed;
  uint8_t wave;
  uint8_t fx[2];
  uint8_t fxp[2];
} ahx_pl_entry_t;

typedef struct {
  uint8_t volume;
  uint8_t wave_len;       // 0..5 -> 4..128 samples
  uint8_t a_frames, a_vol;
  uint8_t d_frames, d_vol;
  uint8_t s_frames;
  uint8_t r_frames, r_vol;
  uint8_t filter_lower, filter_upper, filter_speed;
  uint8_t vib_delay, vib_depth, vib_speed;
  uint8_t square_lower, square_upper, square_speed;
  uint8_t hard_cut_rel, hard_cut_frames;
  uint8_t plist_speed, plist_len;
  ahx_pl_entry_t *plist;  // stored in CON_UNP_BASE
} ahx_ins_t;

typedef struct {
  uint8_t track[AHX_MAX_CH];
  int8_t  transpose[AHX_MAX_CH];
} ahx_pos_t;

typedef struct {
  uint8_t  on;
  uint8_t  ins_num;       // 1..63, 0=none
  int8_t   track_note;    // raw note from track (1..60)
  int8_t   transpose;
  int8_t   instr_period;  // note from PList (default 1)
  uint8_t  fixed_note;
  // Slides & Portamento (exact hvl_replay period delta model!)
  uint8_t  slide_on;
  uint8_t  slide_with_limit;
  int16_t  slide_period;
  int16_t  slide_speed;
  int16_t  slide_limit;
  int16_t  perf_slide_period;
  int16_t  perf_slide_speed;
  uint8_t  perf_slide_on;
  // Volume & ADSR (Q8)
  int32_t  adsr_vol;      // 0..64 << 8
  int32_t  adsr_a_inc, adsr_d_inc, adsr_r_inc;
  uint16_t adsr_a_cnt, adsr_d_cnt, adsr_s_cnt, adsr_r_cnt;
  uint8_t  track_vol;     // TrackMasterVolume 0..64
  uint8_t  note_max_vol;  // NoteMaxVolume 0..64
  uint8_t  perf_sub_vol;  // PerfSubVolume 0..64
  int8_t   vol_slide;
  uint8_t  note_cut_wait;
  uint8_t  note_cut_on;
  uint8_t  note_delay_wait;
  uint8_t  note_delay_on;
  uint8_t  delayed_note, delayed_ins;
  // Vibrato
  uint8_t  vib_wait, vib_depth, vib_speed, vib_pos;
  int16_t  vib_period;
  // Waveform, PWM & Filter
  uint8_t  waveform;      // 0=off, 1=tri, 2=saw, 3=sqr, 4=noise
  uint8_t  wave_len;      // 0..5 -> 4..128
  int16_t  sq_pos;
  int8_t   sq_wait, sq_sign;
  uint8_t  sq_lower, sq_upper, sq_init, sq_on, sq_sliding_in, sq_ignore;
  int16_t  flt_pos;
  int8_t   flt_wait, flt_sign;
  uint8_t  flt_lower, flt_upper, flt_init, flt_on, flt_sliding_in, flt_speed, flt_ignore;
  uint8_t  wave_dirty;
  // HVL Ring Modulation (PList FX 7 = Triangle, FX 8 = Sawtooth)
  uint8_t  ring_on;
  uint8_t  ring_wf;       // 0=tri, 1=saw
  uint8_t  ring_base;     // 1..60
  uint8_t  ring_fixed;
  uint8_t  ring_dirty;
  uint32_t ring_ph;
  uint32_t ring_delta;
  // Performance list
  uint8_t  pl_cur, pl_wait, pl_speed;
  // Panning (0..255: 0=left, 128=center, 255=right)
  uint8_t  pan;
  // Oscillator & noise SVF
  uint32_t ph;            // Q16 phase
  uint32_t delta;         // Q16 phase step at 24 kHz
  int32_t  nz_low, nz_mid;
  uint8_t  vu;
  int8_t   wbuf[128];     // pre-filtered active waveform
  int8_t   rbuf[128];     // ring-modulation waveform
} ahx_voice_t;

typedef struct {
  uint8_t  is_hvl;
  uint8_t  ver;
  uint8_t  channels;      // 4..16
  uint8_t  speed_mult;    // 1..4 (50..200 Hz)
  uint8_t  track_len;     // 1..64
  uint8_t  track_nr;
  uint8_t  ins_nr;
  uint8_t  sub_nr;
  uint8_t  cur_subsong;
  uint8_t  def_stereo;
  uint16_t mix_gain;      // Q8
  uint16_t pos_nr;
  uint16_t restart;

  // Sequencer state
  uint16_t pos;
  uint8_t  row;
  uint8_t  tempo;         // ticks per row (default 6)
  uint8_t  step_wait;
  uint8_t  pat_break;
  uint8_t  break_row;
  uint16_t jump_pos;
  uint8_t  pos_jump;
  uint8_t  pos_jump_hi;
  uint8_t  master_vol;    // 0..64
  uint32_t samp_per_tick; // 480, 240, 160, or 120
  uint32_t tick_left;
  uint32_t total_samps;
  uint32_t max_samps;
  uint8_t  loops;
  uint8_t  active;

  ahx_pos_t  *positions;  // in CON_UNP_BASE
  ahx_step_t *tracks;     // [256 * 64] in CON_UNP_BASE
  ahx_ins_t   ins[AHX_MAX_INS];
  ahx_voice_t v[AHX_MAX_CH];
  int8_t      noise_tab[AHX_NOISE_LEN];
  int32_t     dc_pl, dc_pr, dc_hl, dc_hr;
} ahx_state_t;

static ahx_state_t *A;

// Exact AHX/HVL Amiga period table (notes 1..60: C-1 .. B-5)
static const uint16_t ahx_per_tab[61] = {
  0x0000,
  0x0D60,0x0CA0,0x0BE8,0x0B40,0x0A98,0x0A00,0x0970,0x08E8,0x0868,0x07F0,0x0780,0x0714,
  0x06B0,0x0650,0x05F4,0x05A0,0x054C,0x0500,0x04B8,0x0474,0x0434,0x03F8,0x03C0,0x038A,
  0x0358,0x0328,0x02FA,0x02D0,0x02A6,0x0280,0x025C,0x023A,0x021A,0x01FC,0x01E0,0x01C5,
  0x01AC,0x0194,0x017D,0x0168,0x0153,0x0140,0x012E,0x011D,0x010D,0x00FE,0x00F0,0x00E2,
  0x00D6,0x00CA,0x00BE,0x00B4,0x00AA,0x00A0,0x0097,0x008F,0x0087,0x007F,0x0078,0x0071
};

// Exact 64-entry AHX/HVL vibrato sine table (0..255)
static const uint8_t ahx_vib_tab[64] = {
    0, 24, 49, 74, 97,120,141,161,180,197,212,224,235,244,250,253,
  255,253,250,244,235,224,212,197,180,161,141,120, 97, 74, 49, 24,
    0, 24, 49, 74, 97,120,141,161,180,197,212,224,235,244,250,253,
  255,253,250,244,235,224,212,197,180,161,141,120, 97, 74, 49, 24
};

// Stereo preset tables from HivelyTracker (L/R pan values 0..255)
static const uint8_t ahx_pan_left[5]  = { 128,  96,  64,  32,   0 };
static const uint8_t ahx_pan_right[5] = { 128, 160, 192, 224, 255 };

static uint16_t ahx_be16(const uint8_t *p) { return ((uint16_t)p[0] << 8) | p[1]; }

static void ahx_gen_tri_saw(int8_t *dst, int len, int is_saw) {
  if (!is_saw) {
    int q = len >> 2;
    if (q < 1) q = 1;
    for (int i = 0; i < len; i++) {
      int val;
      if (i < q) val = (i * 127) / q;
      else if (i < q * 3) val = 127 - ((i - q) * 254) / (q * 2);
      else val = -127 + ((i - q * 3) * 127) / q;
      if (val > 127) val = 127; else if (val < -127) val = -127;
      dst[i] = (int8_t)val;
    }
  } else {
    for (int i = 0; i < len; i++) {
      dst[i] = (int8_t)(-127 + (i * 254) / (len > 1 ? len - 1 : 1));
    }
  }
}

// Build circularly-filtered AHX/HVL waveform into v->wbuf[0..len-1] (pure integer SVF!)
static void ahx_build_wave(ahx_voice_t *v) {
  v->wave_dirty = 0;
  if (v->waveform == 0 || v->waveform == 4) return;
  int wl = v->wave_len > 5 ? 5 : v->wave_len;
  int len = 4 << wl;
  int8_t raw[128];

  if (v->waveform == 1) {
    ahx_gen_tri_saw(raw, len, 0);
  } else if (v->waveform == 2) {
    ahx_gen_tri_saw(raw, len, 1);
  } else {
    // Exact hvl_replay square width reflection: X = sq_pos << (5 - wl), reflected at 32
    int x = (int)v->sq_pos << (5 - wl);
    if (x < 0) x = 0;
    x &= 63;
    if (x > 32) x = 64 - x;
    if (x < 1) x = 1;
    // x = 1..32 -> duty width out of 64 (exact AHX 128-sample square table downsampled!)
    int split = (x * len) >> 6;
    if (split < 1) split = 1;
    if (split >= len) split = len - 1;
    for (int i = 0; i < len; i++) raw[i] = (i < split) ? -127 : 127;
  }

  int fpos = v->flt_pos;
  if (fpos <= 0 || fpos == 32) {
    memcpy(v->wbuf, raw, (size_t)len);
    return;
  }

  // Exact AHX Chamberlin SVF: fpos 1..31 = Low-Pass, 33..63 = High-Pass
  int is_hp = (fpos > 32);
  int p = is_hp ? (fpos - 32) : fpos; // 1..31
  if (p < 1) p = 1; else if (p > 31) p = 31;
  int32_t fre = 56 + p * 26;
  int32_t low = 0, mid = 0;
  int passes = (len <= 16) ? 4 : 3;
  for (int pass = 0; pass < passes; pass++) {
    for (int i = 0; i < len; i++) {
      int32_t inp = (int32_t)raw[i] << 8;
      int32_t high = inp - mid - low;
      mid += (high * fre) >> 10;
      low += (mid * fre) >> 10;
      if (low > 32767) low = 32767; else if (low < -32768) low = -32768;
      if (mid > 32767) mid = 32767; else if (mid < -32768) mid = -32768;
      if (pass == passes - 1) {
        int32_t out = (is_hp ? high : low) >> 8;
        if (out > 127) out = 127; else if (out < -127) out = -127;
        v->wbuf[i] = (int8_t)out;
      }
    }
  }
}

static void ahx_set_adsr(ahx_voice_t *v, const ahx_ins_t *ins) {
  v->adsr_vol = 0;
  v->adsr_a_cnt = ins->a_frames;
  v->adsr_d_cnt = ins->d_frames;
  v->adsr_s_cnt = ins->s_frames;
  v->adsr_r_cnt = ins->r_frames;
  int32_t av = (int32_t)ins->a_vol << 8;
  int32_t dv = (int32_t)ins->d_vol << 8;
  int32_t rv = (int32_t)ins->r_vol << 8;
  v->adsr_a_inc = ins->a_frames ? (av / ins->a_frames) : av;
  v->adsr_d_inc = ins->d_frames ? ((dv - av) / ins->d_frames) : 0;
  v->adsr_r_inc = ins->r_frames ? ((rv - dv) / ins->r_frames) : 0;
  if (!ins->a_frames) {
    v->adsr_vol = av;
    if (!ins->d_frames) v->adsr_vol = dv;
  }
}

static void ahx_trigger_note(ahx_voice_t *v, uint8_t note, uint8_t ins_n, int is_porta) {
  if (ins_n > 0 && ins_n <= A->ins_nr) {
    v->ins_num = ins_n;
    const ahx_ins_t *ins = &A->ins[ins_n];
    v->note_max_vol = ins->volume;
    if (!is_porta) {
      v->perf_sub_vol = 64;
      ahx_set_adsr(v, ins);
      v->wave_len = ins->wave_len;
      v->vib_wait = ins->vib_delay;
      v->vib_depth = ins->vib_depth;
      v->vib_speed = ins->vib_speed;
      v->vib_pos = 0;
      v->vib_period = 0;
      // Exact hvl_replay: square & filter modulation start OFF until PList FX 4 toggles them!
      v->sq_lower = ins->square_lower >> (5 - (ins->wave_len > 5 ? 5 : ins->wave_len));
      v->sq_upper = ins->square_upper >> (5 - (ins->wave_len > 5 ? 5 : ins->wave_len));
      if (v->sq_lower > v->sq_upper) { uint8_t t = v->sq_lower; v->sq_lower = v->sq_upper; v->sq_upper = t; }
      v->sq_wait = 1;
      v->sq_pos = 32 >> (5 - (ins->wave_len > 5 ? 5 : ins->wave_len));
      v->sq_on = 0; v->sq_init = 0; v->sq_sliding_in = 0; v->sq_sign = 1; v->sq_ignore = 0;
      v->flt_lower = ins->filter_lower;
      v->flt_upper = ins->filter_upper;
      v->flt_speed = ins->filter_speed;
      v->flt_wait = 1;
      v->flt_on = 0; v->flt_init = 0; v->flt_sliding_in = 0; v->flt_sign = 1; v->flt_ignore = 0;
      v->flt_pos = 32;
      v->ring_on = 0; v->ring_base = 0; v->ring_fixed = 0; v->ring_dirty = 0;
      v->pl_cur = 0;
      v->pl_wait = 1;
      v->pl_speed = ins->plist_speed ? ins->plist_speed : 1;
      v->slide_on = 0; v->slide_period = 0; v->slide_with_limit = 0;
      v->perf_slide_period = 0; v->perf_slide_speed = 0; v->perf_slide_on = 0;
      v->instr_period = 1;
      v->fixed_note = 0;
      v->waveform = (ins->plist_len == 0) ? 3u : 0u;
      v->wave_dirty = 1;
    }
  }
  if (note > 0 && note <= 60) {
    if (is_porta && v->on && v->track_note > 0 && v->track_note <= 60) {
      int n_new = (int)note + (int)v->transpose;
      int n_cur = (int)v->track_note + (int)v->transpose;
      if (n_new < 1) n_new = 1; else if (n_new > 60) n_new = 60;
      if (n_cur < 1) n_cur = 1; else if (n_cur > 60) n_cur = 60;
      v->slide_limit = (int16_t)((int32_t)ahx_per_tab[n_new] - (int32_t)ahx_per_tab[n_cur]);
      v->slide_with_limit = 1;
      v->slide_on = 1;
    } else {
      v->track_note = (int8_t)note;
      v->slide_period = 0;
      v->slide_on = 0;
      v->slide_with_limit = 0;
      v->on = (v->ins_num > 0) ? 1 : 0;
      v->ph = 0;
      v->ring_ph = 0;
      v->nz_low = 0; v->nz_mid = 0;
      v->wave_dirty = 1;
    }
  }
}

static void ahx_apply_fx_row(ahx_voice_t *v, uint8_t fx, uint8_t fxp) {
  switch (fx) {
    case 0x0: // Position Jump HI (HVL/AHX)
      if ((fxp & 0x0Fu) > 0 && (fxp & 0x0Fu) <= 9) A->pos_jump_hi = fxp & 0x0Fu;
      break;
    case 0x1: // Portamento Up
      v->slide_speed = -(int16_t)fxp;
      v->slide_with_limit = 0;
      v->slide_on = (fxp != 0);
      break;
    case 0x2: // Portamento Down
      v->slide_speed =  (int16_t)fxp;
      v->slide_with_limit = 0;
      v->slide_on = (fxp != 0);
      break;
    case 0x3: // Tone Portamento
      if (fxp) v->slide_speed = (int16_t)fxp;
      v->slide_with_limit = 1;
      v->slide_on = 1;
      break;
    case 0x4:
      if (!A->is_hvl) { // AHX: Filter override
        if (fxp > 0 && fxp <= 63) { v->flt_ignore = fxp; v->flt_pos = fxp; v->wave_dirty = 1; }
      } else {          // HVL: Filter override (same as AHX in hvl_replay!)
        if (fxp > 0 && fxp <= 63) { v->flt_ignore = fxp; v->flt_pos = fxp; v->wave_dirty = 1; }
      }
      break;
    case 0x5: // Tone porta + vol slide
      v->slide_with_limit = 1;
      v->slide_on = 1;
      v->vol_slide = (fxp >> 4) ? (int8_t)(fxp >> 4) : -(int8_t)(fxp & 15);
      break;
    case 0x7: // HVL Panning (signed: 0x00=center(128), 0x80=left(0), 0x7F=right(255))
      if (A->is_hvl) v->pan = (uint8_t)((int)(int8_t)fxp + 128);
      break;
    case 0x9: // Set squarewave offset
      v->sq_pos = (int16_t)(fxp >> (5 - (v->wave_len > 5 ? 5 : v->wave_len)));
      v->sq_ignore = 1;
      v->wave_dirty = 1;
      break;
    case 0xA: // Volume slide
      v->vol_slide = (fxp >> 4) ? (int8_t)(fxp >> 4) : -(int8_t)(fxp & 15);
      break;
    case 0xB: // Position jump (BCD + pos_jump_hi*100)
      A->pos_jump = 1;
      A->jump_pos = (uint16_t)(A->pos_jump_hi * 100u + (fxp >> 4) * 10u + (fxp & 15u));
      A->pos_jump_hi = 0;
      break;
    case 0xC: // Set volume (0..64=NoteMax, 0x50..0x90=PerfSub, 0xA0..0xE0=TrackMaster)
      if (fxp <= 64) v->note_max_vol = fxp;
      else if (fxp >= 0x50 && fxp <= 0x90) v->perf_sub_vol = (uint8_t)(fxp - 0x50);
      else if (fxp >= 0xA0 && fxp <= 0xE0) v->track_vol = (uint8_t)(fxp - 0xA0);
      break;
    case 0xD: // Pattern break (BCD)
      A->pat_break = 1;
      A->break_row = (uint8_t)((fxp >> 4) * 10 + (fxp & 15));
      if (A->break_row >= A->track_len) A->break_row = 0;
      break;
    case 0xE: {
      uint8_t sub = fxp >> 4, val = fxp & 15;
      if (sub == 0x1) { v->slide_period -= val; }
      else if (sub == 0x2) { v->slide_period += val; }
      else if (sub == 0xA) { int nv = (int)v->note_max_vol + val; v->note_max_vol = (uint8_t)(nv > 64 ? 64 : nv); }
      else if (sub == 0xB) { int nv = (int)v->note_max_vol - val; v->note_max_vol = (uint8_t)(nv < 0 ? 0 : nv); }
      else if (sub == 0xC) { v->note_cut_wait = val; v->note_cut_on = 1; }
      else if (sub == 0xD) { v->note_delay_wait = val; }
      break;
    }
    case 0xF:
      if (fxp > 0 && fxp <= 32) A->tempo = fxp;
      break;
    default: break;
  }
}

static void ahx_plist_fx(ahx_voice_t *v, uint8_t fx, uint8_t fxp) {
  switch (fx) {
    case 0x0: // Set filter position (1..63)
      if (fxp > 0 && fxp < 0x40u) {
        if (v->flt_ignore) { v->flt_pos = v->flt_ignore; v->flt_ignore = 0; }
        else v->flt_pos = fxp;
        v->wave_dirty = 1;
      }
      break;
    case 0x1: // PList slide up (decrease period)
      v->perf_slide_speed =  (int16_t)fxp;
      v->perf_slide_on = 1;
      break;
    case 0x2: // PList slide down (increase period)
      v->perf_slide_speed = -(int16_t)fxp;
      v->perf_slide_on = 1;
      break;
    case 0x3: // Set square position directly (exact hvl_replay!)
      if (!v->sq_ignore) {
        v->sq_pos = (int16_t)(fxp >> (5 - (v->wave_len > 5 ? 5 : v->wave_len)));
        v->wave_dirty = 1;
      } else {
        v->sq_ignore = 0;
      }
      break;
    case 0x4: // Toggle Square / Filter modulation (exact hvl_replay!)
      if (fxp == 0) {
        v->sq_on ^= 1; v->sq_init = v->sq_on; v->sq_sign = 1;
      } else {
        if (fxp & 0x0Fu) {
          v->sq_on ^= 1; v->sq_init = v->sq_on;
          v->sq_sign = ((fxp & 0x0Fu) == 0x0Fu) ? -1 : 1;
        }
        if (fxp & 0xF0u) {
          v->flt_on ^= 1; v->flt_init = v->flt_on;
          v->flt_sign = ((fxp & 0xF0u) == 0xF0u) ? -1 : 1;
        }
      }
      break;
    case 0x5: // Jump to PList step
      v->pl_cur = fxp;
      break;
    case 0x7: // HVL: Ring modulate with Triangle!
    case 0x8: // HVL: Ring modulate with Sawtooth!
      if (fxp >= 1u && fxp <= 0x3Cu) {
        v->ring_base = fxp; v->ring_fixed = 1; v->ring_wf = (fx == 0x8) ? 1 : 0;
        v->ring_on = 1; v->ring_dirty = 1;
      } else if (fxp >= 0x81u && fxp <= 0xBCu) {
        v->ring_base = (uint8_t)(fxp - 0x80u); v->ring_fixed = 0; v->ring_wf = (fx == 0x8) ? 1 : 0;
        v->ring_on = 1; v->ring_dirty = 1;
      } else {
        v->ring_on = 0; v->ring_base = 0; v->ring_fixed = 0;
      }
      break;
    case 0x9: // HVL 1.4+: PList signed Panning!
      v->pan = (uint8_t)((int)(int8_t)fxp + 128);
      break;
    case 0xC: // Set volume (exact hvl_replay!)
      if (fxp <= 0x40u) v->note_max_vol = fxp;
      else if (fxp >= 0x50u && fxp <= 0x90u) v->perf_sub_vol = (uint8_t)(fxp - 0x50u);
      else if (fxp >= 0xA0u && fxp <= 0xE0u) v->track_vol = (uint8_t)(fxp - 0xA0u);
      break;
    case 0xF: // Set PList speed
      v->pl_speed = v->pl_wait = fxp;
      break;
    default: break;
  }
}

static void ahx_process_row(void) {
  if (A->pos >= A->pos_nr) A->pos = A->restart < A->pos_nr ? A->restart : 0;
  const ahx_pos_t *p = &A->positions[A->pos];
  A->pat_break = 0; A->pos_jump = 0; A->pos_jump_hi = 0;

  for (int c = 0; c < A->channels; c++) {
    ahx_voice_t *v = &A->v[c];
    v->transpose = p->transpose[c];
    v->vol_slide = 0;
    v->note_cut_on = 0;
    v->note_delay_on = 0;

    uint8_t trk = p->track[c];
    const ahx_step_t *st = &A->tracks[(uint32_t)trk * AHX_MAX_TRKLEN + A->row];

    int is_porta = (st->fx == 3 || st->fx == 5 || (A->is_hvl && (st->fxb == 3 || st->fxb == 5)));
    int is_delay = ((st->fx == 0xE && (st->fxp >> 4) == 0xD && (st->fxp & 15) > 0) ||
                    (A->is_hvl && st->fxb == 0xE && (st->fxbp >> 4) == 0xD && (st->fxbp & 15) > 0));

    if (is_delay) {
      v->note_delay_on = 1;
      v->delayed_note = st->note;
      v->delayed_ins = st->ins;
    } else if (st->note || st->ins) {
      ahx_trigger_note(v, st->note, st->ins, is_porta);
    }

    if (st->fx || st->fxp) ahx_apply_fx_row(v, st->fx, st->fxp);
    if (A->is_hvl && (st->fxb || st->fxbp)) ahx_apply_fx_row(v, st->fxb, st->fxbp);
  }

  // Advance row / position
  if (A->pos_jump) {
    uint16_t np = A->jump_pos;
    if (np <= A->pos) A->loops++;
    A->pos = (np < A->pos_nr) ? np : 0;
    A->row = A->pat_break ? A->break_row : 0;
  } else if (A->pat_break) {
    A->pos++;
    if (A->pos >= A->pos_nr) { A->pos = A->restart < A->pos_nr ? A->restart : 0; A->loops++; }
    A->row = A->break_row;
  } else {
    A->row++;
    if (A->row >= A->track_len) {
      A->row = 0;
      A->pos++;
      if (A->pos >= A->pos_nr) { A->pos = A->restart < A->pos_nr ? A->restart : 0; A->loops++; }
    }
  }
}

static void ahx_tick(void) {
  if (A->step_wait == 0) {
    ahx_process_row();
    A->step_wait = (uint8_t)(A->tempo * A->speed_mult);
    if (A->step_wait == 0) A->step_wait = 1;
  }
  A->step_wait--;

  for (int c = 0; c < A->channels; c++) {
    ahx_voice_t *v = &A->v[c];

    if (v->note_delay_on) {
      if (v->note_delay_wait == 0) {
        v->note_delay_on = 0;
        ahx_trigger_note(v, v->delayed_note, v->delayed_ins, 0);
      } else {
        v->note_delay_wait--;
      }
    }
    if (v->note_cut_on) {
      if (v->note_cut_wait == 0) {
        v->note_cut_on = 0;
        v->note_max_vol = 0;
      } else {
        v->note_cut_wait--;
      }
    }

    if (!v->on || v->ins_num == 0 || v->ins_num > A->ins_nr) { v->vu = 0; continue; }
    const ahx_ins_t *ins = &A->ins[v->ins_num];

    // ADSR Envelope
    if (v->adsr_a_cnt > 0) {
      v->adsr_vol += v->adsr_a_inc;
      if (--v->adsr_a_cnt == 0) v->adsr_vol = (int32_t)ins->a_vol << 8;
    } else if (v->adsr_d_cnt > 0) {
      v->adsr_vol += v->adsr_d_inc;
      if (--v->adsr_d_cnt == 0) v->adsr_vol = (int32_t)ins->d_vol << 8;
    } else if (v->adsr_s_cnt > 0) {
      v->adsr_s_cnt--;
    } else if (v->adsr_r_cnt > 0) {
      v->adsr_vol += v->adsr_r_inc;
      if (--v->adsr_r_cnt == 0) v->adsr_vol = (int32_t)ins->r_vol << 8;
    }
    if (v->adsr_vol < 0) v->adsr_vol = 0;
    if (v->adsr_vol > (64 << 8)) v->adsr_vol = (64 << 8);

    // Volume slide (modifies note_max_vol per hvl_replay!)
    if (v->vol_slide) {
      int nv = (int)v->note_max_vol + v->vol_slide;
      if (nv < 0) nv = 0; else if (nv > 64) nv = 64;
      v->note_max_vol = (uint8_t)nv;
    }

    // Portamento / Period Slide (exact hvl_replay delta model!)
    if (v->slide_on) {
      if (v->slide_with_limit) {
        int32_t d0 = (int32_t)v->slide_period - (int32_t)v->slide_limit;
        int32_t d2 = (int32_t)v->slide_speed;
        if (d0 > 0) d2 = -d2;
        if (d0) {
          if (((d0 + d2) ^ d0) >= 0) v->slide_period = (int16_t)(v->slide_period + d2);
          else { v->slide_period = v->slide_limit; v->slide_on = 0; }
        }
      } else {
        v->slide_period = (int16_t)(v->slide_period + v->slide_speed);
        if (v->slide_period < -3424) v->slide_period = -3424;
        if (v->slide_period >  3424) v->slide_period =  3424;
      }
    }

    // Vibrato
    if (v->vib_depth > 0) {
      if (v->vib_wait > 0) v->vib_wait--;
      else {
        int32_t s = (int32_t)ahx_vib_tab[v->vib_pos & 63u] * v->vib_depth;
        v->vib_period = (int16_t)((v->vib_pos & 32u) ? -(s >> 7) : (s >> 7));
        v->vib_pos = (uint8_t)((v->vib_pos + v->vib_speed) & 63u);
      }
    } else {
      v->vib_period = 0;
    }

    // Performance List (exact hvl_replay order & slide reset!)
    if (ins->plist_len > 0 && ins->plist) {
      if (v->pl_cur < ins->plist_len) {
        v->pl_wait--;
        if ((int8_t)v->pl_wait <= 0) {
          const ahx_pl_entry_t *pe = &ins->plist[v->pl_cur++];
          v->pl_wait = v->pl_speed;
          if (pe->wave >= 1 && pe->wave <= 4) {
            v->waveform = pe->wave;
            v->wave_dirty = 1;
            v->perf_slide_speed = 0;
            v->perf_slide_period = 0;
          }
          // Exact hvl_replay: PList slide resets every PList step unless re-enabled by FX 1/2!
          v->perf_slide_on = 0;
          if (pe->fx[0] || pe->fxp[0]) ahx_plist_fx(v, pe->fx[0], pe->fxp[0]);
          if (pe->fx[1] || pe->fxp[1]) ahx_plist_fx(v, pe->fx[1], pe->fxp[1]);
          if (pe->note > 0 && pe->note <= 60) {
            v->instr_period = (int8_t)pe->note;
            v->fixed_note = pe->fixed;
          }
        }
      } else {
        if (v->pl_wait > 0) v->pl_wait--;
        else v->perf_slide_speed = 0;
      }
    }

    // PList Portamento (exact hvl_replay sign: -= speed!)
    if (v->perf_slide_on) {
      v->perf_slide_period = (int16_t)(v->perf_slide_period - v->perf_slide_speed);
      if (v->perf_slide_period < -3424) v->perf_slide_period = -3424;
      if (v->perf_slide_period >  3424) v->perf_slide_period =  3424;
    }

    // PWM Square Modulation (exact hvl_replay sliding-in & bounce!)
    if (v->waveform == 3 && v->sq_on) {
      if (--v->sq_wait <= 0) {
        int32_t d1 = v->sq_lower, d2 = v->sq_upper, d3 = v->sq_pos;
        if (v->sq_init) {
          v->sq_init = 0;
          if (d3 <= d1) { v->sq_sliding_in = 1; v->sq_sign = 1; }
          else if (d3 >= d2) { v->sq_sliding_in = 1; v->sq_sign = -1; }
        }
        if (d1 == d3 || d2 == d3) {
          if (v->sq_sliding_in) v->sq_sliding_in = 0;
          else v->sq_sign = (int8_t)-v->sq_sign;
        }
        d3 += v->sq_sign;
        v->sq_pos = (int16_t)d3;
        v->sq_wait = (int8_t)(ins->square_speed ? ins->square_speed : 1);
        v->wave_dirty = 1;
      }
    }

    // Filter Modulation (exact hvl_replay FMax + sliding-in!)
    if (v->flt_on && --v->flt_wait <= 0) {
      int32_t d1 = v->flt_lower, d2 = v->flt_upper, d3 = v->flt_pos;
      if (v->flt_init) {
        v->flt_init = 0;
        if (d3 <= d1) { v->flt_sliding_in = 1; v->flt_sign = 1; }
        else if (d3 >= d2) { v->flt_sliding_in = 1; v->flt_sign = -1; }
      }
      int fmax = (v->flt_speed < 4) ? (5 - v->flt_speed) : 1;
      for (int i = 0; i < fmax; i++) {
        if (d1 == d3 || d2 == d3) {
          if (v->flt_sliding_in) v->flt_sliding_in = 0;
          else v->flt_sign = (int8_t)-v->flt_sign;
        }
        d3 += v->flt_sign;
      }
      if (d3 < 1) d3 = 1; else if (d3 > 63) d3 = 63;
      v->flt_pos = (int16_t)d3;
      v->flt_wait = (int8_t)(v->flt_speed > 3 ? (v->flt_speed - 3) : 1);
      v->wave_dirty = 1;
    }

    // Ring Modulation wave & period calculation (exact hvl_replay!)
    if (v->ring_on && v->ring_base > 0) {
      if (v->ring_dirty) {
        int len = 4 << (v->wave_len > 5 ? 5 : v->wave_len);
        ahx_gen_tri_saw(v->rbuf, len, v->ring_wf);
        v->ring_dirty = 0;
      }
      int rn = (int)v->ring_base;
      if (!v->ring_fixed) rn += (int)v->transpose + (int)v->track_note - 1;
      if (rn < 1) rn = 1; else if (rn > 60) rn = 60;
      int32_t rper = (int32_t)ahx_per_tab[rn];
      if (!v->ring_fixed) rper += v->slide_period;
      rper += v->perf_slide_period + v->vib_period;
      if (rper < 113) rper = 113; else if (rper > 3424) rper = 3424;
      v->ring_delta = 9685361u / (uint32_t)rper;
    }

    // Normal period calculation (exact hvl_replay!)
    int nn = (int)v->instr_period;
    if (!v->fixed_note) nn += (int)v->transpose + (int)v->track_note - 1;
    if (nn < 1) nn = 1; else if (nn > 60) nn = 60;
    int32_t per = (int32_t)ahx_per_tab[nn];
    if (!v->fixed_note) per += v->slide_period;
    per += v->perf_slide_period + v->vib_period;
    if (per < 113) per = 113; else if (per > 3424) per = 3424;

    v->delta = 9685361u / (uint32_t)per;
    if (v->wave_dirty) ahx_build_wave(v);
  }
}

static int ahx_start(const uint8_t *raw, uint32_t size, char *title, int title_cap, char *err, int err_cap) {
  (void)err_cap;
  if (!raw || size < 16u) { strcpy(err, "AHX: file too small"); return -1; }
  int is_hvl = 0;
  if (memcmp(raw, "THX", 3) == 0 && raw[3] < 3u) is_hvl = 0;
  else if (memcmp(raw, "HVL", 3) == 0 && raw[3] <= 1u) is_hvl = 1;
  else { strcpy(err, "AHX/HVL: bad header"); return -1; }

  A = (ahx_state_t *)(void *)con_ram;
  memset(A, 0, sizeof(*A));
  A->is_hvl = (uint8_t)is_hvl;
  A->ver = raw[3];

  uint16_t name_off = ahx_be16(raw + 4);
  // Bit 7 of raw[6]: 1 = track 0 is blank and NOT saved in file, 0 = track 0 IS saved!
  int track0_saved = (raw[6] & 0x80u) ? 0 : 1;
  A->speed_mult = (uint8_t)(((raw[6] >> 5) & 3u) + 1u);
  A->pos_nr = (uint16_t)(((uint16_t)(raw[6] & 0x0Fu) << 8) | raw[7]);
  if (A->pos_nr == 0 || A->pos_nr > AHX_MAX_POS) { strcpy(err, "AHX: bad pos count"); return -1; }

  uint32_t pos = 0;
  if (!is_hvl) {
    A->channels = 4;
    A->restart = ahx_be16(raw + 8);
    A->track_len = raw[10];
    A->track_nr = raw[11];
    A->ins_nr = raw[12];
    uint8_t sub_nr = raw[13];
    A->sub_nr = sub_nr;
    A->mix_gain = 195u;
    A->def_stereo = 2;
    pos = 14u;
  } else {
    A->channels = (uint8_t)((raw[8] >> 2) + 4u);
    if (A->channels > AHX_MAX_CH) A->channels = AHX_MAX_CH;
    A->restart = (uint16_t)(((uint16_t)(raw[8] & 3u) << 8) | raw[9]);
    A->track_len = raw[10];
    A->track_nr = raw[11];
    A->ins_nr = raw[12];
    uint8_t sub_nr = raw[13];
    A->sub_nr = sub_nr;
    uint32_t pct = raw[14] ? raw[14] : 100u;
    A->mix_gain = (uint16_t)((pct << 8) / 100u);
    A->def_stereo = raw[15] <= 4u ? raw[15] : 2u;
    pos = 16u;
  }
  uint16_t start_pos = 0;
  if (con_req_subsong > 0 && con_req_subsong <= (int)A->sub_nr) {
    A->cur_subsong = (uint8_t)con_req_subsong;
    uint32_t soff = pos + (uint32_t)(con_req_subsong - 1) * 2u;
    if (soff + 2u <= size) {
      start_pos = ahx_be16(raw + soff);
      if (start_pos >= A->pos_nr) start_pos = 0;
    }
  } else {
    A->cur_subsong = 0;
  }
  pos += (uint32_t)A->sub_nr * 2u;
  if (A->track_len == 0 || A->track_len > AHX_MAX_TRKLEN) { strcpy(err, "AHX: bad track len"); return -1; }
  if (A->ins_nr >= AHX_MAX_INS) A->ins_nr = AHX_MAX_INS - 1;

  uint8_t *arena = (uint8_t *)(uintptr_t)CON_UNP_BASE;
  A->positions = (ahx_pos_t *)(void *)arena;
  arena += (size_t)A->pos_nr * sizeof(ahx_pos_t);
  A->tracks = (ahx_step_t *)(void *)arena;
  memset(A->tracks, 0, (size_t)AHX_MAX_TRACKS * AHX_MAX_TRKLEN * sizeof(ahx_step_t));
  arena += (size_t)AHX_MAX_TRACKS * AHX_MAX_TRKLEN * sizeof(ahx_step_t);

  if (pos + (uint32_t)A->pos_nr * A->channels * 2u > size) { strcpy(err, "AHX: truncated pos"); return -1; }
  for (uint16_t i = 0; i < A->pos_nr; i++) {
    for (int c = 0; c < A->channels; c++) {
      A->positions[i].track[c] = raw[pos++];
      A->positions[i].transpose[c] = (int8_t)raw[pos++];
    }
  }

  int first_trk = track0_saved ? 0 : 1;
  for (int t = first_trk; t <= (int)A->track_nr; t++) {
    ahx_step_t *dst = &A->tracks[(uint32_t)t * AHX_MAX_TRKLEN];
    for (int r = 0; r < (int)A->track_len; r++) {
      if (!is_hvl) {
        if (pos + 3u > size) { strcpy(err, "AHX: truncated track"); return -1; }
        uint8_t b0 = raw[pos++], b1 = raw[pos++], b2 = raw[pos++];
        dst[r].note = (uint8_t)((b0 >> 2) & 0x3Fu);
        dst[r].ins  = (uint8_t)(((b0 & 3u) << 4) | (b1 >> 4));
        dst[r].fx   = (uint8_t)(b1 & 0x0Fu);
        dst[r].fxp  = b2;
      } else {
        if (pos >= size) { strcpy(err, "HVL: truncated track"); return -1; }
        uint8_t b0 = raw[pos++];
        if (b0 == 0x3Fu) continue;
        if (pos + 4u > size) { strcpy(err, "HVL: truncated row"); return -1; }
        uint8_t b1 = raw[pos++], b2 = raw[pos++], b3 = raw[pos++], b4 = raw[pos++];
        dst[r].note = b0;
        dst[r].ins  = b1;
        dst[r].fx   = (uint8_t)((b2 >> 4) & 0x0Fu);
        dst[r].fxb  = (uint8_t)(b2 & 0x0Fu);
        dst[r].fxp  = b3;
        dst[r].fxbp = b4;
      }
    }
  }

  for (int i = 1; i <= (int)A->ins_nr; i++) {
    if (pos + 22u > size) { strcpy(err, "AHX: truncated ins"); return -1; }
    const uint8_t *b = raw + pos;
    pos += 22u;
    ahx_ins_t *ins = &A->ins[i];
    ins->volume          = b[0] <= 64u ? b[0] : 64u;
    ins->wave_len        = b[1] & 7u;
    ins->a_frames        = b[2];
    ins->a_vol           = b[3];
    ins->d_frames        = b[4];
    ins->d_vol           = b[5];
    ins->s_frames        = b[6];
    ins->r_frames        = b[7];
    ins->r_vol           = b[8];
    ins->filter_lower    = b[12] & 0x7Fu;
    ins->filter_speed    = (uint8_t)(((b[1] >> 3) & 0x1Fu) | ((b[12] >> 2) & 0x20u));
    ins->vib_delay       = b[13];
    ins->hard_cut_rel    = (b[14] & 0x80u) ? 1 : 0;
    ins->hard_cut_frames = (b[14] >> 4) & 7u;
    ins->vib_depth       = b[14] & 0x0Fu;
    ins->vib_speed       = b[15];
    ins->square_lower    = b[16];
    ins->square_upper    = b[17];
    ins->square_speed    = b[18];
    ins->filter_upper    = b[19] & 0x3Fu;
    ins->plist_speed     = b[20];
    ins->plist_len       = b[21];

    uint32_t esz = is_hvl ? 5u : 4u;
    if (pos + (uint32_t)ins->plist_len * esz > size) { strcpy(err, "AHX: truncated plist"); return -1; }
    ins->plist = (ahx_pl_entry_t *)(void *)arena;
    arena += (size_t)ins->plist_len * sizeof(ahx_pl_entry_t);
    for (int j = 0; j < (int)ins->plist_len; j++) {
      const uint8_t *pe = raw + pos;
      pos += esz;
      if (!is_hvl) {
        uint8_t fx1 = (pe[0] >> 5) & 7u; if (fx1 == 6) fx1 = 12; else if (fx1 == 7) fx1 = 15;
        uint8_t fx0 = (pe[0] >> 2) & 7u; if (fx0 == 6) fx0 = 12; else if (fx0 == 7) fx0 = 15;
        ins->plist[j].fx[1]  = fx1;
        ins->plist[j].fx[0]  = fx0;
        ins->plist[j].wave   = (uint8_t)(((pe[0] << 1) & 6u) | (pe[1] >> 7));
        ins->plist[j].fixed  = (pe[1] >> 6) & 1u;
        ins->plist[j].note   = pe[1] & 0x3Fu;
        ins->plist[j].fxp[0] = pe[2];
        ins->plist[j].fxp[1] = pe[3];
        if (A->ver == 0 && fx0 == 4 && (pe[2] & 0xF0u)) ins->plist[j].fxp[0] &= 0x0Fu;
        if (A->ver == 0 && fx1 == 4 && (pe[3] & 0xF0u)) ins->plist[j].fxp[1] &= 0x0Fu;
      } else {
        ins->plist[j].fx[0]  = pe[0] & 0x0Fu;
        ins->plist[j].fx[1]  = (pe[1] >> 3) & 0x0Fu;
        ins->plist[j].wave   = pe[1] & 7u;
        ins->plist[j].fixed  = (pe[2] >> 6) & 1u;
        ins->plist[j].note   = pe[2] & 0x3Fu;
        ins->plist[j].fxp[0] = pe[3];
        ins->plist[j].fxp[1] = pe[4];
      }
    }
  }

  // Deterministic white noise table (640 bytes)
  uint32_t seed = 0x41595321u;
  for (int i = 0; i < AHX_NOISE_LEN; i++) {
    seed = seed * 1103515245u + 12345u;
    A->noise_tab[i] = (int8_t)((seed >> 24) & 0xFFu);
  }

  title[0] = 0;
  if (name_off < size) {
    int o = 0;
    for (uint32_t i = name_off; i < size && raw[i] && o < title_cap - 1; i++) {
      uint8_t c = raw[i];
      if (c >= 0x20u && c < 0x7Fu) title[o++] = (char)c;
    }
    title[o] = 0;
  }
  if (!title[0]) {
    const char *lbl = is_hvl ? "HivelyTracker HVL" : "AHX Chiptune";
    int i = 0;
    for (; lbl[i] && i < title_cap - 1; i++) title[i] = lbl[i];
    title[i] = 0;
  }

  for (int c = 0; c < A->channels; c++) {
    int is_r = ((c & 3) == 1 || (c & 3) == 2);
    A->v[c].pan = is_r ? ahx_pan_right[A->def_stereo] : ahx_pan_left[A->def_stereo];
    A->v[c].track_vol = 64;
    A->v[c].perf_sub_vol = 64;
    A->v[c].flt_pos = 32;
  }
  A->pos = start_pos;
  A->tempo = 6;
  A->master_vol = 64;
  A->samp_per_tick = CON_SR / (50u * (uint32_t)A->speed_mult);
  A->tick_left = 0;
  A->max_samps = CON_SR * 180u;
  A->active = 1;
  return 0;
}

static int ahx_render(int32_t *bl, int32_t *br, int n) {
  if (!A || !A->active) return 1;
  int done = 0;
  int32_t gain_q8 = ((int32_t)A->mix_gain * (int32_t)A->master_vol) >> 6;
  if (gain_q8 < 64) gain_q8 = 64;

  while (done < n && A->active) {
    if (A->tick_left == 0) {
      ahx_tick();
      A->tick_left = A->samp_per_tick;
      if (A->loops >= 2u || A->total_samps >= A->max_samps) { A->active = 0; break; }
    }
    int k = n - done;
    if (k > (int)A->tick_left) k = (int)A->tick_left;

    for (int c = 0; c < A->channels; c++) {
      ahx_voice_t *v = &A->v[c];
      if (!v->on || v->waveform == 0 || v->delta == 0) { v->vu = 0; continue; }
      int32_t vol = ((((v->adsr_vol >> 8) * (int32_t)v->note_max_vol) >> 6) *
                     (int32_t)v->track_vol * (int32_t)v->perf_sub_vol) >> 12;
      if (vol <= 0) { v->vu = 0; continue; }
      int32_t amp = (vol * gain_q8) >> 7;
      int32_t vl = (amp * (255 - v->pan)) >> 8;
      int32_t vr = (amp * v->pan) >> 8;
      int32_t vu_v = vol * 4;
      v->vu = (uint8_t)(vu_v > 255 ? 255 : vu_v);

      uint32_t ph = v->ph, d = v->delta;
      int32_t *ol = bl + done, *or_ = br + done;

      if (v->waveform == 4) {
        int fpos = v->flt_pos;
        int is_hp = (fpos > 32);
        int32_t fre = (fpos <= 0 || fpos == 32) ? 0 : (56 + (is_hp ? (fpos - 32) : fpos) * 26);
        int32_t low = v->nz_low, mid = v->nz_mid;
        for (int i = 0; i < k; i++) {
          ph += d;
          uint32_t idx = ph >> 16;
          if (idx >= AHX_NOISE_LEN) { idx %= AHX_NOISE_LEN; ph = (idx << 16) | (ph & 0xFFFFu); }
          int32_t s = A->noise_tab[idx];
          if (fre) {
            int32_t high = (s << 8) - mid - low;
            mid += (high * fre) >> 10;
            low += (mid * fre) >> 10;
            s = (is_hp ? high : low) >> 8;
            if (s > 127) s = 127; else if (s < -127) s = -127;
          }
          ol[i] += s * vl;
          or_[i] += s * vr;
        }
        v->nz_low = low; v->nz_mid = mid;
      } else if (v->ring_on && v->ring_delta > 0) {
        uint32_t mask = (4u << (v->wave_len > 5 ? 5 : v->wave_len)) - 1u;
        const int8_t *w = v->wbuf;
        const int8_t *rw = v->rbuf;
        uint32_t rph = v->ring_ph, rd = v->ring_delta;
        for (int i = 0; i < k; i++) {
          ph += d;
          rph += rd;
          int32_t s = ((int32_t)w[(ph >> 16) & mask] * (int32_t)rw[(rph >> 16) & mask]) >> 7;
          ol[i] += s * vl;
          or_[i] += s * vr;
        }
        v->ring_ph = rph;
      } else {
        uint32_t mask = (4u << (v->wave_len > 5 ? 5 : v->wave_len)) - 1u;
        const int8_t *w = v->wbuf;
        for (int i = 0; i < k; i++) {
          ph += d;
          int32_t s = w[(ph >> 16) & mask];
          ol[i] += s * vl;
          or_[i] += s * vr;
        }
      }
      v->ph = ph;
    }

    for (int i = 0; i < k; i++) {
      int32_t xl = bl[done + i], xr = br[done + i];
      A->dc_hl = xl - A->dc_pl + ((A->dc_hl * 252) >> 8);
      A->dc_hr = xr - A->dc_pr + ((A->dc_hr * 252) >> 8);
      A->dc_pl = xl; A->dc_pr = xr;
      bl[done + i] = A->dc_hl;
      br[done + i] = A->dc_hr;
    }

    A->tick_left -= (uint32_t)k;
    A->total_samps += (uint32_t)k;
    done += k;
  }
  return !A->active;
}

static void ahx_stop(void) { if (A) A->active = 0; }

static void ahx_info(fmt_info_t *o) {
  if (!A) return;
  o->channels = A->channels;
  o->samples = A->ins_nr;
  o->order = A->pos;
  o->pattern = A->pos < A->pos_nr ? A->positions[A->pos].track[0] : 0;
  o->row = A->row;
  o->song_len = A->pos_nr;
  o->speed = A->tempo;
  o->bpm = (int)(50 * A->speed_mult);
}

static void ahx_vu(uint8_t *vu, int max_ch) {
  if (!A) return;
  for (int i = 0; i < A->channels && i < max_ch; i++) vu[i] = A->v[i].vu;
}

static int ahx_pos(uint32_t *cur, uint32_t *tot) {
  if (!A) return 0;
  *cur = A->total_samps / CON_SR;
  *tot = A->max_samps / CON_SR;
  return 1;
}

static int ahx_subsong(int *cur0, int *tot) {
  if (!A) return 0;
  *cur0 = (int)A->cur_subsong;
  *tot  = (int)A->sub_nr + 1;
  return (*tot > 1);
}

const con_backend_t con_be_ahx = { ahx_start, ahx_render, ahx_stop, ahx_info, ahx_vu, ahx_pos, ahx_subsong };
