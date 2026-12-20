// ProTracker MOD player on the VexRiscv: parse the module in the SRAM, mix 48 kHz stereo into the
// audio FIFO of menu_soc. The engine of the FPGA (no ESP32). Nearest sample, hard L/R panning (as
// ProTracker: 0/3 left, 1/2 right), the common effects of the 4/6/8 channel modules.
#include <string.h>
#include "fpga.h"
#include "audio.h"
#include "mixer.h"
#include "player_info.h"
#include "analysis.h"
#include "fastmix.h"
#include "mmio.h"

#define MOD_MAX_CH 32   /* MAX_BASECHANNELS of the reference */
#define MIX_CHUNK 256

/* The reference period units for MOD: ProTrackerPeriodTable[24..83] << 2
 * (Snd_fx.cpp:6722 GetPeriodFromNote), so C-1 is 3424 and every effect
 * delta is a multiple of 4 (param * 4 in DoFreqSlide). */
static const uint16_t periods[60] = {
  3424, 3232, 3048, 2880, 2712, 2560, 2416, 2280, 2152, 2032, 1920, 1812,
  1712, 1616, 1524, 1440, 1356, 1280, 1208, 1140, 1076, 1016, 960, 904,
  856, 808, 760, 720, 680, 640, 604, 572, 540, 508, 480, 452,
  428, 404, 380, 360, 340, 320, 300, 284, 268, 252, 240, 224,
  212, 200, 188, 180, 168, 160, 148, 140, 132, 124, 120, 112,
};


// one half of the ProTracker vibrato sine, 0..255; the sign comes from bit 5 of vib_pos
static const uint8_t vib_tab[32] = {
  0, 24, 49, 74, 97, 120, 141, 161, 180, 197, 212, 224, 235, 244, 250, 253,
  255, 253, 250, 244, 235, 224, 212, 197, 180, 161, 141, 120, 97, 74, 49, 24
};

typedef struct {
  const int8_t *data;
  uint32_t len, loop_start, loop_len;
  uint8_t vol;
  int8_t finetune;
} mod_sample_t;

typedef struct {
  const int8_t *data;
  uint32_t len, loop_start, loop_len;
  uint32_t pos, step;
  uint16_t period, target;
  uint8_t note;              // 0..59 (index in the period table)
  uint8_t qnote;             // the note a portamento target was quantised to
  uint8_t vol;               // 0..64
  uint8_t vol_out;           // 0..64: vol after tremolo (the mixer uses this)
  uint8_t pan;               // 0 left .. 255 right
  uint8_t active;
  uint8_t inst;              // 1..31
  uint8_t eff, par;
  uint8_t vib_pos, vib_speed, vib_depth, vib_type;    // E4x
  uint8_t trem_pos, trem_speed, trem_depth, trem_type; // 7xy, E7x
  uint8_t arp_x, arp_y;
  uint8_t port_speed, porta_up, porta_dn;
  uint8_t gliss;             // E3x: snap portamento to semitones
  uint8_t retrig;            // E9x: retrigger interval
  uint8_t dly_on;            // EDx: the note is waiting for its tick
  uint16_t dly_period;
  uint8_t dly_inst;
  uint8_t fine_up, fine_dn;  // EAx/EBx memory
  int8_t finetune;
} mod_chan_t;

typedef struct {
  const uint8_t *mod;
  uint32_t size;
  char title[21];
  int chn;
  int song_len, restart;
  uint8_t orders[128];
  const uint8_t *pat;
  int num_pat;
  mod_sample_t smp[31];
  mod_chan_t ch[MOD_MAX_CH];
  int order, row, tick, speed, tempo;
  int tick_left, samples_per_tick;
  int pos_jump, pat_break, break_row;
  int loop_row, loop_count, loop_jump;
  int pat_delay;              // EEx: extra passes over the current row
  int replaying;              // the row is being replayed by EEx
  int n_inst;                 // 31 (the reference always reads 31 headers)
  int vblank;                 // kMODVBlankTiming: Fxx sets the speed (50 Hz ticks)
  int flt8;                   // Startrekker 8 channel: two 4-channel patterns per order
  int delta;                  // Inconexia: delta-coded sample data
  int ignore_pan;             // kMODIgnorePanning: 8xx/E8x are sync markers only
  int pan7;                   // 7-bit panning: the 8xx parameter is doubled
  int oneshot;                // kMODOneShotLoops: a loop from 0 plays the whole sample
  int sample_swap;            // kMODSampleSwap: an instrument without a note swaps the sample
  int amiga;                  // only Amiga notes: SONG_AMIGALIMITS/PT mode
  int tempo2;                 // kMODTempoOnSecondTick
  int maxpan;                 // the highest 8xx/E8x parameter (sync-marker check)
  int ptmode;                 // ProTracker mode: no vibrato/tremolo on tick 0
  int trem_ramp;              // kFT2MODTremoloRampWaveform (FT2 copy-paste bug)
  int loops;                  // wraps at the end of the order list (restart order)
  int active, ended;
  char err[48];
} mod_t;

static mod_t M;

static int32_t s_last_l, s_last_r, s_peak_l, s_peak_r;
static uint8_t s_vu[FMT_CHANNELS];
static int s_vol = 64;
static int s_paused;

static uint16_t be16(const uint8_t *p) { return (uint16_t) ((p[0] << 8) | p[1]); }

static void set_error(const char *s) {
  int i = 0;
  for (; s[i] && i < (int) sizeof(M.err) - 1; i++) M.err[i] = s[i];
  M.err[i] = 0;
}

// 2^(finetune / 96) in 16.16, finetune -8..7 (one step = 1/8 semitone)
static const uint32_t ft_mul[16] = {
  61858, 62306, 62757, 63212, 63670, 64132, 64596, 65065,
  65536, 66011, 66489, 66971, 67456, 67945, 68438, 68933
};

static uint32_t step_for(uint16_t period, int finetune) {
  if (!period) return 0;
  // PAL Amiga: playback rate = 3546895 / period; the reference's period is
  // ProTracker x4, so the sample rate is 3546895 * 4 / period_x4.
  uint64_t n4 = (uint64_t) 3546895 * 4 * 65536;
  uint32_t base = (uint32_t) (n4 / ((uint64_t) period * 48000));
  if (finetune < -8) finetune = -8;
  if (finetune > 7) finetune = 7;
  return (uint32_t) (((uint64_t) base * ft_mul[finetune + 8]) >> 16);
}

/* GetNoteFromPeriod (Snd_fx.cpp:6640) for MOD: the first table entry with
 * period >= the current one, stepping one note up when the period is closer to
 * the previous (larger) entry.  Index 0 is C-1. */
static int note_of(uint16_t period) {
  for (int i = 0; i < 60; i++) {
    if (period >= periods[i]) {
      if (period != periods[i] && i > 0) {
        int p1 = periods[i - 1], p2 = periods[i];
        if (p1 - period < period - p2) return i - 1;
      }
      return i;
    }
  }
  return 59;
}

/* ReadMODPatternEntry (MODTools.cpp:480): the pattern period is mapped to the
 * nearest ProTracker table note (the "-1" branch when it is closer to the
 * larger neighbour) and playback uses GetPeriodFromNote of that note. */
static int note_from_pattern(uint32_t p4) {
  for (int i = 0; i < 60; i++) {
    if (p4 >= periods[i]) {
      if (p4 != periods[i] && i > 0) {
        int p1 = periods[i - 1], p2 = periods[i];
        if (p1 - (int) p4 < (int) p4 - p2) return i - 1;
      }
      return i;
    }
  }
  return 59;
}

/* GetPeriodFromNote for MOD, index 0 = C-1 of our table. */
static uint16_t period_of_note(int n) {
  if (n < 0) return periods[0];
  if (n > 59) return periods[59];
  return periods[n];
}

static void set_sample(mod_chan_t *c, int inst) {
  if (inst < 1 || inst > M.n_inst) return;
  mod_sample_t *s = &M.smp[inst - 1];
  c->data = s->data;
  c->len = s->len;
  c->loop_start = s->loop_start;
  c->loop_len = s->loop_len;
  c->vol = s->vol;
  c->inst = (uint8_t) inst;
  c->finetune = s->finetune;
}

/* Start a note (new pitch, sample restarted from its beginning). */
static void note_start(mod_chan_t *ch, int c, uint16_t period) {
  ch->period = period;
  /* kMODOneShotLoops: a *looped* sample whose loop starts at 0 plays the whole
     sample (the reference only widens the loop end of an existing loop). */
  if (M.oneshot && ch->loop_start == 0 && ch->loop_len) ch->loop_len = ch->len;
  ch->target = 0;
  ch->note = (uint8_t) note_of(period);
  ch->pos = 0;
  ch->active = ch->data && ch->len ? 1 : 0;
  ch->vib_pos = 0;
  ch->trem_pos = 0;
  if (ch->active) info_note(c, ch->note + 36, ch->inst, ch->vol);
}

/* Nearest semitone from the ProTracker period table (for E3x glissando). */
static uint16_t snap_period(int per) {
  int best = periods[0], bd = 0x7FFF;
  for (int i = 0; i < 36; i++) {
    int d = periods[i] - per;
    if (d < 0) d = -d;
    if (d < bd) { bd = d; best = periods[i]; }
  }
  return (uint16_t) best;
}

/* ModSinusTable / ModRandomTable of the reference (Tables.cpp), +-127 */
static const int8_t mod_sin[64] = {
  0,12,25,37,49,60,71,81,90,98,106,112,117,122,125,126,
  127,126,125,122,117,112,106,98,90,81,71,60,49,37,25,12,
  0,-12,-25,-37,-49,-60,-71,-81,-90,-98,-106,-112,-117,-122,-125,-126,
  -127,-126,-125,-122,-117,-112,-106,-98,-90,-81,-71,-60,-49,-37,-25,-12
};
static const int8_t mod_rand[64] = {
  98,-127,-43,88,102,41,-65,-94,125,20,-71,-86,-70,-32,-16,-96,
  17,72,107,-5,116,-69,-62,-40,10,-61,65,109,-18,-38,-13,-76,
  -23,88,21,-94,8,106,21,-112,6,109,20,-88,-30,9,-127,118,
  42,-34,89,-4,-51,-72,21,-29,112,123,84,-101,-92,98,-54,-95
};

/* GetVibratoDelta (Sndmix.cpp:834) for the classic tables */
static int ref_vib_delta(int type, int pos) {
  pos &= 0x3F;
  switch (type & 3) {
    case 1: return (pos < 32 ? 0 : 255) - pos * 4;
    case 2: return pos < 32 ? 127 : -127;
    case 3: return mod_rand[pos];
    default: return mod_sin[pos];
  }
}

/* Vibrato/tremolo waveform value at phase pos (0..63), like ProTracker:
 * 0 sine, 1 ramp down, 2 square, 3 random (OCP leaves the pitch alone). */
static int wave_value(uint8_t type, uint8_t pos) {
  switch (type & 3) {
    case 1: return 255 - (int) (pos & 63) * 8;
    case 2: return (pos & 32) ? -255 : 255;
    case 3: return 0;
    default: return (pos & 32) ? -(int) vib_tab[pos & 31] : (int) vib_tab[pos & 31];
  }
}

/* Scaled waveform offset. The sign is applied after the shift so a negative
 * amplitude does not round away from zero by one unit. */
static int wave_delta(uint8_t type, uint8_t pos, int depth, int shift) {
  int v = wave_value(type, pos);
  if (v < 0) { v = -v; return -((v * depth) >> shift); }
  return (v * depth) >> shift;
}

/* One pattern cell: FLT8 keeps two 4-channel patterns per logical pattern. */
static const uint8_t *pat_cell(int pat, int row, int ch) {
  if (M.flt8) {
    int half = ch >= 4, c = ch & 3;
    return M.pat + ((uint32_t) (pat * 2 + half) * 64u + (uint32_t) row) * 16u + (uint32_t) (c * 4);
  }
  return M.pat + ((uint32_t) pat * 64u + (uint32_t) row) * (uint32_t) M.chn * 4u + (uint32_t)(ch * 4);
}

static void parse_row(void) {
  int pat_idx = M.orders[M.order];
  if (pat_idx >= M.num_pat) pat_idx = 0;
  for (int c = 0; c < M.chn; c++) {
    mod_chan_t *ch = &M.ch[c];
    const uint8_t *p = pat_cell(pat_idx, M.row, c);
    uint8_t b0 = p[0], b1 = p[1], b2 = p[2], b3 = p[3];
    int inst = (b0 & 0x10) | (b2 >> 4);       /* MOD instruments are 5 bit */
    uint16_t period = (uint16_t) (((b0 & 0x0F) << 8) | b1);
    int eff = b2 & 0x0F;
    int ex = b3 >> 4, ey = b3 & 0x0F;

    ch->eff = (uint8_t) eff;
    ch->par = b3;
    ch->dly_on = 0;

    /* EDx has to be known before the note starts: the whole event waits. */
    if (eff == 0xE && ex == 0xD && ey) {
      /* EDx note delay: the sample/note wait for tick x (OCP PlayNote defers
       * the whole event, instrument included).  A delay beyond the row
       * (kMODOutOfRangeNoteDelay) is still heard in ProTracker: the pitch is
       * taken, the sample is not retriggered (Sndmix.cpp:691-701). */
      ch->dly_on = 1;
      ch->dly_inst = (uint8_t) inst;
      ch->dly_period = periods[note_from_pattern((uint32_t) period * 4)];
      if (M.ptmode && ey >= M.speed && period) {
        int n = note_from_pattern((uint32_t) period * 4);
        ch->period = periods[n];
        ch->note = (uint8_t) n;
        ch->dly_on = 0;
        ch->dly_inst = 0;
        ch->dly_period = 0;
      }
    } else {
      if (inst) set_sample(ch, inst);
      if (period) {
        int n = note_from_pattern((uint32_t) period * 4);
        if (eff == 0x3 || eff == 0x5) {
          ch->target = periods[n];
          ch->qnote = (uint8_t) n;
        } else {
          note_start(ch, c, periods[n]);
        }
      }
    }

    /* E1x/E2x fine slides run after the note event (xmplay.c applies the
     * PlayNote first, then the extended command). */
    if (eff == 0xE && ex == 0x1) {
      int per = (int) ch->period - ey * 4;
      if (per < 56) per = 56;
      ch->period = (uint16_t) per;
    } else if (eff == 0xE && ex == 0x2) {
      int per = (int) ch->period + ey * 4;
      if (per > 13696) per = 13696;
      ch->period = (uint16_t) per;
    }

    /* The rest of Exx comes after the note/sample too: set_sample() reloads the
     * volume and the finetune, which used to swallow EAx/EBx/ECx/E5x on
     * "note + instrument + Exx" rows (xmplay runs PlayNote first). */
    if (eff == 0xE) {
      switch (ex) {
        case 0x3: ch->gliss = ey ? 1 : 0; break;         /* E3x glissando */
        case 0x4: ch->vib_type = (uint8_t) (ey & 3); break;   /* E4x vibrato waveform */
        case 0x5: ch->finetune = (int8_t) (ey < 8 ? ey : ey - 16); break;  /* E5x finetune */
        case 0x7: ch->trem_type = (uint8_t) (ey & 3); break;  /* E7x tremolo waveform */
        case 0x8:                                        /* E8x panning */
          if (!M.ignore_pan) ch->pan = (uint8_t) (ey * 17);
          break;
        case 0x9: ch->retrig = (uint8_t) ey; break;      /* E9x retrigger */
        case 0xA:                                        /* EAx fine volume slide up */
          if (ey) ch->fine_up = (uint8_t) ey;
          { int v = ch->vol + ch->fine_up; if (v > 64) v = 64; ch->vol = (uint8_t) v; }
          break;
        case 0xB:                                        /* EBx fine volume slide down */
          if (ey) ch->fine_dn = (uint8_t) ey;
          { int v = ch->vol - ch->fine_dn; if (v < 0) v = 0; ch->vol = (uint8_t) v; }
          break;
        case 0xC:                                        /* ECx note cut */
          if (!ey) ch->vol = 0;                          /* EC0 cuts on the row */
          break;
        case 0xE:                                        /* EEx pattern delay */
          /* x extra passes: the row is played once and then x more times
           * (xmplay.c decrements patdelay on the same tick 0 it is set). */
          if (!M.pat_delay && !M.replaying) M.pat_delay = ey;
          break;
        default: break;                                  /* EFx funk: OCP ignores it */
      }
    }

    switch (eff) {
      case 0x0: ch->arp_x = (uint8_t) ex; ch->arp_y = (uint8_t) ey; break;
      case 0x1: if (b3) ch->porta_up = b3; break;
      case 0x2: if (b3) ch->porta_dn = b3; break;
      case 0x3:
        if (period) ch->target = (uint16_t) (period * 4);
        if (b3) ch->port_speed = b3;
        break;
      case 0x4:
        if (ex) ch->vib_speed = (uint8_t) ex;
        if (ey) ch->vib_depth = (uint8_t) ey;
        break;
      case 0x5: if (period) ch->target = (uint16_t) (period * 4); break;
      case 0x6: break;                         // vibrato + volume slide (the vibrato state is 4xy)
      case 0x7:
        if (ex) ch->trem_speed = (uint8_t) ex;
        if (ey) ch->trem_depth = (uint8_t) ey;
        break;
      case 0x8:                                        /* 8xx: panning 0..255 */
        if (!M.ignore_pan) {
          int v = M.pan7 ? b3 * 2 : b3;
          if (v > 255) v = 255;
          ch->pan = (uint8_t) v;
        }
        break;
      case 0x9: ch->pos = (uint32_t) b3 << 8 << 16; break;
      case 0xA: break;
      case 0xB: M.pos_jump = b3; break;
      case 0xC: ch->vol = b3 > 64 ? 64 : b3; break;
      case 0xD:
        M.pat_break = 1;
        M.break_row = ((b3 >> 4) * 10) + (b3 & 0x0F);
        break;
      case 0xE:
        if ((b3 & 0xF0) == 0x60) {
          if ((b3 & 0x0F) == 0) { M.loop_row = M.row; }
          else M.loop_jump = b3 & 0x0F;
        }
        break;
      case 0xF:
        if (b3) {
          /* kMODVBlankTiming (Snd_fx.cpp:3671): every Fxx sets the tick count.
             Otherwise Fxx < 0x20 is the speed, the rest is the tempo (BPM). */
          if (M.vblank || b3 < 32) M.speed = b3;
          else M.tempo = b3;
          int spt = 120000 / (M.tempo ? M.tempo : 125);
          if (spt < 1) spt = 1;
          if (spt > 4000) spt = 4000;
          M.samples_per_tick = spt;
        }
        break;
      default: break;
    }
  }
}

static void apply_tick(void) {
  for (int c = 0; c < M.chn; c++) {
    mod_chan_t *ch = &M.ch[c];
    int per = ch->period;
    int vout = -1;

    if (ch->eff == 0xE) {
      int ex = ch->par >> 4, ey = ch->par & 0x0F;
      if (ex == 0x9 && ey) {                       /* E9x retrigger */
        if ((M.tick % ey) == 0) {
          ch->pos = 0;
          ch->active = ch->data && ch->len ? 1 : 0;
        }
      } else if (ex == 0xD && ch->dly_on && M.tick == ey) {
        if (ch->dly_inst) set_sample(ch, ch->dly_inst);
        if (ch->dly_period) { note_start(ch, c, ch->dly_period); per = ch->period; }
        ch->dly_on = 0;
      } else if (ex == 0xC && ey && M.tick == ey) {
        ch->vol = 0;                               /* ECx note cut */
      }
    }

    switch (ch->eff) {
      case 0x0: {
        /* ProcessArpeggio (Sndmix.cpp:1600): for MOD the note is taken from
           the current period, the arpeggio step is added and the period is
           looked up again; a zero step that matches the playing note leaves the
           slid period alone. */
        int t = M.tick % 3, n;
        if (t != 1 && t != 2) break;
        n = note_of((uint16_t) per) + (t == 1 ? ch->arp_x : ch->arp_y);
        if (n != ch->note) per = period_of_note(n);
        break;
      }
      case 0x1:
        if (M.tick > 0 && ch->porta_up) {
          per -= ch->porta_up * 4;
          if (per < 56) per = 56;
          ch->period = (uint16_t) per;
        }
        break;
      case 0x2:
        if (M.tick > 0 && ch->porta_dn) {
          per += ch->porta_dn * 4;
          if (per > 13696) per = 13696;
          ch->period = (uint16_t) per;
        }
        break;
      case 0x3:
        if (M.tick > 0 && ch->target && ch->port_speed) {
          if (per < ch->target) { per += ch->port_speed * 4; if (per > ch->target) per = ch->target; }
          else if (per > ch->target) { per -= ch->port_speed * 4; if (per < ch->target) per = ch->target; }
          ch->period = (uint16_t) per;
        }
        break;
      case 0x4:
      case 0x6:
        if (ch->vib_depth && !(M.ptmode && M.tick == 0)) {
          /* ProcessVibrato: delta = (-vdelta * depth) / 64, DoFreqSlide does
             period -= delta; the depth is (param & 0x0F) * 4 */
          int d = ref_vib_delta(ch->vib_type, ch->vib_pos);
          per += (d * (ch->vib_depth * 4)) / 64;
          if (per < 56) per = 56;
          if (per > 13696) per = 13696;
          if (M.tick > 0) ch->vib_pos = (uint8_t) ((ch->vib_pos + ch->vib_speed) & 63);
        }
        if (ch->eff == 0x4) break;
        /* 6xy: fall through to the volume slide */
        if (M.tick > 0) {
          int v = ch->vol + (ch->par >> 4) - (ch->par & 0x0F);
          if (v < 0) v = 0; else if (v > 64) v = 64;
          ch->vol = (uint8_t) v;
        }
        break;
      case 0x7:                                    /* tremolo */
        if (ch->trem_depth && !(M.ptmode && M.tick == 0)) {
          /* ProcessTremolo: vol += (delta * depth) / 32, depth = (param&0xF)*4 */
          int d = ref_vib_delta(ch->trem_type, ch->trem_pos);
          if ((ch->trem_type & 3) == 1 && M.trem_ramp) {
            /* FT2 compatibility: the ramp-down tremolo waveform is affected by
               the vibrato position (copy-paste bug), Sndmix.cpp:930-947 */
            int ramp = (ch->trem_pos * 4) & 0x7F;
            int vp = ch->vib_pos;
            if (M.tick != 0 && ch->eff == 0x04) vp += ch->vib_speed;
            if ((vp & 0x3F) >= 32) ramp ^= 0x7F;
            d = (ch->trem_pos & 0x3F) >= 32 ? -ramp : ramp;
          }
          vout = (int) ch->vol + (d * (ch->trem_depth * 4)) / 32;
          if (vout < 0) vout = 0; else if (vout > 64) vout = 64;
          if (M.tick > 0) ch->trem_pos = (uint8_t) ((ch->trem_pos + (ch->trem_speed ? ch->trem_speed : 1)) & 63);
        }
        break;
      case 0x5:
        if (M.tick > 0 && ch->target && ch->port_speed) {
          if (per < ch->target) { per += ch->port_speed * 4; if (per > ch->target) per = ch->target; }
          else if (per > ch->target) { per -= ch->port_speed * 4; if (per < ch->target) per = ch->target; }
          ch->period = (uint16_t) per;
        }
        if (M.tick > 0) {
          int v = ch->vol + (ch->par >> 4) - (ch->par & 0x0F);
          if (v < 0) v = 0; else if (v > 64) v = 64;
          ch->vol = (uint8_t) v;
        }
        break;
      case 0xA:
        if (M.tick > 0) {
          int v = ch->vol + (ch->par >> 4) - (ch->par & 0x0F);
          if (v < 0) v = 0; else if (v > 64) v = 64;
          ch->vol = (uint8_t) v;
        }
        break;
      default: break;
    }
    /* E3x glissando: the slide itself stays smooth, the played pitch snaps to
     * the nearest semitone (xmplay.c chGlissando). */
    if (ch->gliss && (ch->eff == 0x3 || ch->eff == 0x5)) per = snap_period(per);
    if (M.amiga) {
      if (per < 452) per = 452;
      if (per > 3424) per = 3424;
    }
    if (vout < 0) vout = ch->vol;
    if (vout > 64) vout = 64;
    ch->vol_out = (uint8_t) vout;
    ch->step = step_for((uint16_t) per, ch->finetune);
  }
}

static void next_row(void) {
  if (M.loop_jump) {
    int x = M.loop_jump;
    M.loop_jump = 0;
    if (M.loop_count < 0) M.loop_count = x;
    if (M.loop_count > 0) {
      M.loop_count--;
      M.row = M.loop_row;
      parse_row();
      apply_tick();
      return;
    }
    M.loop_count = -1;
  }

  M.row++;
  if (M.row >= 64 || M.pat_break) {
    int o = M.pos_jump >= 0 ? M.pos_jump : M.order + 1;
    int r = (M.pat_break && M.break_row > 0) ? M.break_row : 0;
    M.pos_jump = -1;
    M.pat_break = 0;
    M.break_row = 0;
    /* End of the order list (and any Bxx past it) loops on the restart order,
     * exactly like xmlmod.c:378 (`if (jumptoord>=nord) jumptoord=loopord`). */
    if (o < 0 || o >= M.song_len) { o = M.restart; r = 0; M.loops++; }
    M.order = o;
    M.row = r;
    M.loop_row = 0;
    M.loop_count = -1;
    M.loop_jump = 0;
    M.pat_delay = 0;
  }
  parse_row();
  apply_tick();
}

static void next_tick(void) {
  if (M.tick + 1 >= M.speed) {
    M.tick = 0;
    if (M.pat_delay) {                    /* EEx: replay the row, do not advance */
      M.pat_delay--;
      M.replaying = 1;
      parse_row();
      M.replaying = 0;
      apply_tick();
    } else {
      next_row();
    }
  } else {
    M.tick++;
    apply_tick();
  }
  M.tick_left = M.samples_per_tick;
}

static int16_t fmout[MIX_CHUNK * 2];

/* Real song length: run the tick engine once without mixing, then put the state back.
 * The progress bar used to be "order*64+row / orders*64", which jumps on Bxx/Dxx. */
static uint32_t mod_total_ms, mod_elapsed_ms, mod_elapsed_rem;

static uint32_t mod_probe_duration(void)
{
  mod_t save;
  uint8_t seen[16];
  uint64_t frames = 0;
  int guard = 0, last = -1;

  memcpy(&save, &M, sizeof(M));
  memset(seen, 0, sizeof(seen));
  while (M.active && !M.loops && guard++ < 1000000) {
    if (M.order != last) {
      int o = M.order;
      if (o >= 0 && o < 128) {
        uint8_t bit = (uint8_t) (1u << (o & 7));
        if (seen[o >> 3] & bit) break;          /* back to a played order: loop */
        seen[o >> 3] |= bit;
      }
      last = M.order;
    }
    next_tick();
    frames += (uint64_t) M.samples_per_tick;
  }
  memcpy(&M, &save, sizeof(M));
  return (uint32_t) (frames * 1000ull / 48000ull);
}
static fm_voice_t fv[MOD_MAX_CH];

static void mix(int n) {
  // The inner loop is the shared fastmix kernel; the MOD replayer still owns periods,
  // effects, sample selection and envelope state.
  if (n > MIX_CHUNK) n = MIX_CHUNK;
  fm_set_max_mixed(FM_MAX_VOICES);
  for (int c = 0; c < M.chn; c++) {
    mod_chan_t *ch = &M.ch[c];
    fm_voice_t *v = &fv[c];
    fm_voice_init(v);
    if (!ch->active || !ch->step) continue;
    v->data = ch->data;
    v->length = ch->len;
    v->loop_start = ch->loop_start;
    v->loop_end = (ch->loop_len > 2) ? (ch->loop_start + ch->loop_len) : 0;
    v->pos = ch->pos >> 16;
    v->frac = ch->pos & 0xFFFF;
    v->step = ch->step;
    v->volume = ch->vol_out;
    v->pan = (int32_t) ch->pan - 128;
    v->flags = FM_ACTIVE | FM_8BIT | ((ch->loop_len > 2) ? FM_LOOP : 0);
  }
  fm_mix(fmout, n, fv, M.chn);
  /* Per-channel meters: the MOD engine never filled them, so the CHANNELS panel was dead. */
  for (int c = 0; c < M.chn && c < FMT_CHANNELS; c++) {
    int lvl = 0;
    if (fv[c].flags & FM_ACTIVE) {
      const int8_t *d = (const int8_t *) fv[c].data;
      uint32_t idx = fv[c].pos;
      if (idx >= fv[c].length) idx = fv[c].loop_start < fv[c].length ? fv[c].loop_start : 0;
      int a = d ? d[idx] : 0;
      if (a < 0) a = -a;
      lvl = (a * (int) fv[c].volume) >> 5;   /* volume 0..64 */
      if (lvl > 255) lvl = 255;
    }
    s_vu[c] = (uint8_t) lvl;
  }
  for (int c = 0; c < M.chn; c++) {
    mod_chan_t *ch = &M.ch[c];
    if (fv[c].flags & FM_ACTIVE) {
      ch->pos = (fv[c].pos << 16) | (fv[c].frac & 0xFFFF);
      ch->active = 1;
    } else if (ch->active) {
      ch->active = 0;
    }
  }
  /* Load_mod.cpp:430: the reference pre-amps by Clamp(256 / channels, 32, 128)
     ("256 / #channels" is the level at which every channel at full volume just
     does not clip).  2.0 is unity against its 48 kHz output at four channels
     (measured on the harness base case). */
  int pre = 256 / (M.chn ? M.chn : 4);
  if (pre < 32) pre = 32; else if (pre > 128) pre = 128;
  for (int i = 0; i < n; i++) {
    int32_t l = fmout[2 * i];
    int32_t r = fmout[2 * i + 1];
    l = (int32_t) (((int64_t) l * s_vol * 2 * pre) / (64 * 64));
    r = (int32_t) (((int64_t) r * s_vol * 2 * pre) / (64 * 64));
    if (l > 32767) l = 32767; else if (l < -32768) l = -32768;
    if (r > 32767) r = 32767; else if (r < -32768) r = -32768;
    int32_t al = l < 0 ? -l : l, ar = r < 0 ? -r : r;
    if (al > s_peak_l) s_peak_l = al;
    if (ar > s_peak_r) s_peak_r = ar;
    s_last_l = l; s_last_r = r;
    mixer_write((int16_t) l, (int16_t) r);
  }
}

/* A module that reaches the end of its order list jumps to the header restart
 * order and would play forever. The probe measured one pass, so stop after it
 * (with a margin), like it_len_loop in it_fpga.c: the bar, the reported length
 * and the playback then agree and the player can go to the next file. */
static void mod_check_end(void) {
  if (M.active && (M.loops > 0 || (mod_total_ms && mod_elapsed_ms >= mod_total_ms))) {
    M.active = 0;
    M.ended = 1;
  }
}

void fpga_mod_service(void) {
  if (!M.active || s_paused) return;
  mod_check_end();
  if (!M.active) return;
  int free = audio_free();
  while (free > 0 && M.active) {
    int n = free > MIX_CHUNK ? MIX_CHUNK : free;
    if (n > M.tick_left) n = M.tick_left;
    if (n <= 0) break;
    mix(n);
    free -= n;
    M.tick_left -= n;
    {
      uint32_t rem = mod_elapsed_rem + (uint32_t) n * 1000u;
      mod_elapsed_ms += rem / 48000u;
      mod_elapsed_rem = rem % 48000u;
    }
    if (M.tick_left <= 0) {
      next_tick();
      mod_check_end();
    }
  }
  mod_check_end();
}

void fpga_mod_info(fmt_info_t *o) {
  o->channels = M.chn;
  int n = 0;
  for (int i = 0; i < M.n_inst; i++) if (M.smp[i].len) n++;
  o->samples = n;
  o->order = M.order;
  o->pattern = (M.order >= 0 && M.order < 128) ? M.orders[M.order] : 0;
  o->row = M.row;
  o->song_len = M.song_len;
  o->speed = M.speed;
  o->bpm = M.tempo;
  o->size = M.size;
}

void fpga_mod_audio(fmt_audio_t *o) {
  info_channel_reset();
  for (int i = 0; i < FMT_CHANNELS; i++) info_channel(i, s_vu[i]);
  o->level_l = s_last_l;
  o->level_r = s_last_r;
  o->peak_l = s_peak_l;
  o->peak_r = s_peak_r;
  analysis_bands(o->bands, FMT_BANDS);
  for (int i = 0; i < FMT_CHANNELS; i++) o->vu[i] = s_vu[i];
  o->volume = s_vol;
  o->paused = s_paused;
  s_peak_l = s_peak_r = 0;
  for (int i = 0; i < FMT_CHANNELS; i++) s_vu[i] = 0;
}

int fpga_mod_get_volume(void) { return s_vol; }

int fpga_mod_set_volume(int v) {
  if (v < 0) v = 0;
  if (v > 64) v = 64;
  s_vol = v;
  return s_vol;
}

int fpga_mod_pause(int on) {
  if (on < 0) s_paused = !s_paused;
  else s_paused = on ? 1 : 0;
  return s_paused;
}

/* The signatures of Load_mod.cpp:160-240 (CheckMODMagic). */
typedef struct {
  int channels, pattern_off, vblank, flt8, swap, delta;
} mod_magic_t;

static int check_magic(const uint8_t *m, mod_magic_t *r) {
  memset(r, 0, sizeof(*r));
  r->pattern_off = 1084;
  if (!memcmp(m, "M.K.", 4) || !memcmp(m, "M!K!", 4) || !memcmp(m, "PATT", 4) ||
      !memcmp(m, "NSMS", 4) || !memcmp(m, "LARD", 4)) {
    r->channels = 4;                                   /* ProTracker and compatible */
  } else if (!memcmp(m, "M&K!", 4) || !memcmp(m, "FEST", 4) || !memcmp(m, "N.T.", 4)) {
    r->channels = 4; r->vblank = 1;                    /* NoiseTracker / His Master's */
  } else if (!memcmp(m, "OKTA", 4) || !memcmp(m, "OCTA", 4)) {
    r->channels = 8;
  } else if (!memcmp(m, "CD81", 4) || !memcmp(m, "CD61", 4)) {
    r->channels = m[2] - '0';                          /* Octalyser (Atari) */
  } else if (m[0] == 'M' && !m[1] && !m[2] && !m[3]) {
    r->channels = 4; r->delta = 1;                     /* Inconexia, delta samples */
  } else if (m[0] == '8' && !m[1] && !m[2] && !m[3]) {
    r->channels = 8; r->delta = 1;
  } else if (!memcmp(m, "FA0", 3) && m[3] >= '4' && m[3] <= '8') {
    r->channels = m[3] - '0'; r->pattern_off = 1088;   /* Digital Tracker (Atari) */
  } else if ((!memcmp(m, "FLT", 3) || !memcmp(m, "EXO", 3)) && (m[3] == '4' || m[3] == '8')) {
    r->channels = m[3] - '0'; r->vblank = 1;           /* Startrekker */
    r->flt8 = (m[3] == '8');
  } else if (m[0] >= '1' && m[0] <= '9' && !memcmp(m + 1, "CHN", 3)) {
    r->channels = m[0] - '0';
  } else if (m[0] >= '1' && m[0] <= '9' && m[1] >= '0' && m[1] <= '9' &&
             (!memcmp(m + 2, "CH", 2) || !memcmp(m + 2, "CN", 2))) {
    r->channels = (m[0] - '0') * 10 + (m[1] - '0');
  } else if (!memcmp(m, "TDZ", 3) && m[3] >= '1' && m[3] <= '9') {
    r->channels = m[3] - '0';                          /* TakeTracker */
  } else if (!memcmp(m, ".M.K", 4)) {
    r->channels = 4; r->swap = 1;                      /* Apocalypse Abyss */
  } else if (!memcmp(m, "WARD", 4)) {
    r->channels = 8;                                   /* Aleshar */
  } else {
    return 0;
  }
  if (r->channels < 1 || r->channels > MOD_MAX_CH) return 0;
  return 1;
}

/* The pattern scan of Load_mod.cpp:440-660: everything the loader decides from
 * the note and command ranges (Amiga notes, panning commands, speed/tempo mix,
 * the E0x filter, instrument numbers without notes). */
static void scan_patterns(int npat) {
  int only_amiga = 1;
  int maxpan = 0, leftpan = 0, extpan = 0;
  int tempo_cmds = 0, def_cia = 0;
  int last_ins[MOD_MAX_CH] = {0}, no_note[MOD_MAX_CH] = {0};
  int swap = 0, filter_state = 0, filter_trans = 0;
  M.ignore_pan = 0; M.pan7 = 0; M.oneshot = 0; M.sample_swap = 0; M.amiga = 0; M.tempo2 = 0;
  M.trem_ramp = 0;
  for (int pat = 0; pat < npat; pat++) {
    for (int row = 0; row < 64; row++) {
      int speed_row = 0, tempo_row = 0;
      for (int c = 0; c < M.chn; c++) {
        const uint8_t *p = pat_cell(pat, row, c);
        int period = ((p[0] & 0x0F) << 8) | p[1];
        int ins = (p[0] & 0x10) | (p[2] >> 4);
        int eff = p[2] & 0x0F, par = p[3];
        /* IsAmigaNote: the ProTracker table spans periods 1712..113 */
        if (period && period != 0xFFF && (period < 113 || period > 1712)) only_amiga = 0;
        if (eff == 0x08 && par) {
          if (par > maxpan) maxpan = par;
          if (par < 0x80) leftpan = 1;
          else if (par > 0x8F && par != 0xA4) extpan = 1;
        } else if (eff == 0x0E && (par & 0xF0) == 0x80) {
          int v = (par & 0x0F) << 4;
          if (v > maxpan) maxpan = v;
        }
        if (eff == 0x0F && par) {
          if (par < 0x20) speed_row = 1; else { tempo_row = 1; tempo_cmds = 1; }
        }
        if (eff == 0x0E && (par & 0xF0) == 0 && par) {
          int st = par & 1;
          if (st != filter_state) { filter_state = st; filter_trans++; }
        }
        if (ins && !period) {
          if (last_ins[c] > 0 && last_ins[c] != ins && ++no_note[c] >= 4) swap = 1;
        } else if (period) {
          no_note[c] = 0;
        }
        if (ins) last_ins[c] = ins;
      }
      if (speed_row && tempo_row) def_cia = 1;
    }
  }
  M.sample_swap = swap;
  M.maxpan = maxpan;
  if (only_amiga) M.amiga = 1;
  if ((M.chn > 4)) def_cia = 1;                     /* generic multi-channel */
  if (tempo_cmds && !def_cia) { /* the reference also looks at vblank signatures */ }
  if (M.pan7 == 0 && leftpan && !extpan && maxpan >= 0x30) M.pan7 = 1;
}

static int parse_mod(uint32_t size) {
  if (size < 600) { set_error("MOD: too short"); return -1; }
  const uint8_t *p = M.mod;
  mod_magic_t mg;
  int is_st15 = 0;
  if (size >= 1084 && check_magic(p + 1080, &mg)) {
    M.n_inst = 31;
  } else {
    /* 15-sample Ultimate Soundtracker MOD: 600-byte header, no 4-byte magic at 1080 */
    uint8_t slen = p[470];
    int ok = (size >= 600 + 1024) && (slen >= 1 && slen <= 128);
    if (ok) {
      for (int i = 0; i < 15; i++) {
        if (p[20 + i * 30 + 25] > 64) { ok = 0; break; }
      }
    }
    if (ok) {
      for (int i = 0; i < slen; i++) {
        if (p[472 + i] >= 64) { ok = 0; break; }
      }
    }
    if (!ok) { set_error("MOD: unknown signature"); return -1; }
    memset(&mg, 0, sizeof(mg));
    mg.channels = 4;
    mg.pattern_off = 600;
    mg.vblank = 1;
    M.n_inst = 15;
    is_st15 = 1;
  }
  memcpy(M.title, p, 20);
  M.title[20] = 0;
  for (int i = 19; i >= 0 && M.title[i] == ' '; i--) M.title[i] = 0;
  M.chn = mg.channels;
  M.flt8 = mg.flt8;
  M.vblank = mg.vblank;
  M.delta = mg.delta;

  /* Sample headers (MODTools.cpp:180-240, MODSampleHeader::ConvertToMPT). */
  int ord_off = is_st15 ? 470 : 950;
  M.song_len = p[ord_off];
  M.restart = p[ord_off + 1];
  for (int i = 0; i < 128; i++) M.orders[i] = p[ord_off + 2 + i];
  memset(M.smp, 0, sizeof(M.smp));
  {
    uint32_t off = (uint32_t) mg.pattern_off;
    /* the patterns between the order list and the sample data */
    int npat = 0;
    for (int i = 0; i < 128; i++) if (M.orders[i] < 128 && M.orders[i] + 1 > npat) npat = M.orders[i] + 1;
    if (npat < 1) npat = 1;
    if (mg.flt8) npat *= 2;                          /* two physical patterns per order item */
    uint32_t pat_bytes = (uint32_t) npat * 64u * (uint32_t) (mg.flt8 ? 4 : M.chn) * 4u;
    if (off + pat_bytes > size && M.song_len >= 1 && M.song_len <= 128) {
      /* fallback: ignore garbage in unused orders[song_len..127] */
      npat = 0;
      for (int i = 0; i < M.song_len; i++) if (M.orders[i] < 128 && M.orders[i] + 1 > npat) npat = M.orders[i] + 1;
      if (npat < 1) npat = 1;
      if (mg.flt8) npat *= 2;
      pat_bytes = (uint32_t) npat * 64u * (uint32_t) (mg.flt8 ? 4 : M.chn) * 4u;
    }
    M.pat = p + mg.pattern_off;
    off += pat_bytes;
    if (off > size) { set_error("MOD: bad patterns"); return -1; }
    for (int i = 0; i < M.n_inst; i++) {
      const uint8_t *h = p + 20 + i * 30;
      uint32_t len, ls, ll;
      uint8_t vol = h[25], ft = is_st15 ? 0 : (h[24] & 0x0F);
      len = (uint32_t) be16(h + 22) * 2;             /* header counts words */
      ls = (uint32_t) be16(h + 26) * (is_st15 ? 1u : 2u); /* ST15 loop start is in bytes */
      ll = (uint32_t) be16(h + 28) * 2;
      if (len == 2) len = 0;                         /* ConvertToMPT: a 2-byte sample is empty */
      if (vol > 64) vol = 64;
      M.smp[i].vol = vol > 64 ? 64 : vol;   /* our channel volume scale is 0..64 */
      M.smp[i].finetune = (int8_t) ((ft >= 8) ? (int) ft - 16 : (int) ft);
      /* loop start stored as words but meant as bytes (Soundtracker modules) */
      if (ll > 2 && ls + ll > len && ls / 2 + ll <= len) ls /= 2;
      if (len) {
        if (ls >= len) ls = len - 1;
        if (ls > ls + ll || ll < 4 || ll < 4) { ls = 0; ll = 0; }
        if (ls + ll > len) ll = len - ls;
        if (ll < 4) { ls = 0; ll = 0; }
        /* breakpoint loop at the very start in a 4-channel module: no loop */
        if (ll && ls == 0 && ll <= 8 && len > ll && M.chn == 4) ll = 0;
      } else { ls = ll = 0; }
      if (off >= size) len = 0;                      /* a truncated file keeps what exists */
      else if (len > size - off) len = size - off;
      if (len < 0) len = 0;
      if (ls + ll > len) { ll = ls < len ? len - ls : 0; ls = ls < len ? ls : 0; }
      M.smp[i].len = len;
      M.smp[i].loop_start = ls;
      M.smp[i].loop_len = ll;
      M.smp[i].data = len ? (const int8_t *) (p + off) : 0;
      off += len;
    }
    if (M.delta) {
      /* Inconexia: the sample data is delta coded in place */
      for (int i = 0; i < 31; i++) {
        int8_t *d = (int8_t *) M.smp[i].data;
        for (uint32_t k = 1; k < M.smp[i].len; k++) d[k] = (int8_t) (d[k] + d[k - 1]);
      }
    }
  }
  /* Orders: clamp, the restart 0x78 quirk on 4 channels, FLT8 halves the order value */
  if (M.song_len > 128) M.song_len = 128;
  if (M.song_len == 0) {
    M.song_len = 128;
    while (M.song_len > 1 && M.orders[M.song_len - 1] == 0) M.song_len--;
  }
  if (M.flt8) for (int i = 0; i < 128; i++) M.orders[i] /= 2;
  if (M.restart >= M.song_len || (M.restart == 0x78 && M.chn == 4)) M.restart = 0;
  M.num_pat = 1;
  for (int i = 0; i < 128; i++)
    if (M.orders[i] < 128 && M.orders[i] + 1 > M.num_pat) M.num_pat = M.orders[i] + 1;
  M.size = size;

  /* Load_mod.cpp:440-660: the pattern scan and the flags it sets. */
  {
    int has_rep_len0 = 0, has_empty_vol = 0, has_long = 0;
    const uint8_t *sig = is_st15 ? (const uint8_t *) "ST15" : (p + 1080);
    for (int i = 0; i < M.n_inst; i++) {
      const uint8_t *h = p + 20 + i * 30;
      uint32_t ln = (uint32_t) be16(h + 22) * 2, ll = (uint32_t) be16(h + 28) * 2;
      if (ln && !ll) has_rep_len0 = 1;
      else if (!ln && h[25] == 64) has_empty_vol = 1;
      if (ln > 65535) has_long = 1;
    }
    (void) has_empty_vol; (void) has_long;
    scan_patterns(M.num_pat);
    if (!is_st15 && M.amiga && !has_rep_len0 &&
        (!memcmp(sig, "M.K.", 4) || !memcmp(sig, "M!K!", 4) || !memcmp(sig, "PATT", 4))) {
      M.sample_swap = 1;
      M.tempo2 = 1;
      M.ptmode = 1;
      /* maxPanning < ENABLE_MOD_PANNING_THRESHOLD: the 8xx bytes are sync
         markers, ProTracker never panned with them */
      if (M.maxpan < 0x30) {
        M.ignore_pan = 1;
        if (M.restart != 0x7F) M.oneshot = 1;
      }
    }
    if (M.delta) M.ignore_pan = 1;
    /* kFT2MODTremoloRampWaveform: generic multi-channel, M.K. and M!K! */
    if (!is_st15 && (M.chn > 4 || !memcmp(sig, "M.K.", 4) || !memcmp(sig, "M!K!", 4))) M.trem_ramp = 1;
  }

  memset(M.ch, 0, sizeof(M.ch));
  /* ProTracker panning L-R-R-L (Sndfile.cpp:2130 SetupMODPanning) */
  for (int c = 0; c < M.chn; c++)
    M.ch[c].pan = ((c & 3) == 1 || (c & 3) == 2) ? 0xC0 : 0x40;
  M.order = 0;
  M.row = 0;
  M.tick = 0;
  M.speed = 6;
  M.tempo = 125;
  M.samples_per_tick = 120000 / M.tempo;
  M.tick_left = M.samples_per_tick;
  M.pos_jump = -1;
  M.pat_break = 0;
  M.break_row = 0;
  M.loop_row = 0;
  M.loop_count = -1;
  M.loop_jump = 0;
  M.pat_delay = 0;
  M.loops = 0;
  M.err[0] = 0;
  parse_row();
  apply_tick();
  M.active = 1;
  mod_total_ms = mod_probe_duration();
  mod_elapsed_ms = 0;
  mod_elapsed_rem = 0;
  M.ended = 0;
  return 0;
}

int fpga_mod_start(const play_src_t *src, uint32_t size, play_progress_t progress) {
  M.active = 0;
  s_paused = 0;
  s_last_l = s_last_r = s_peak_l = s_peak_r = 0;
  for (int i = 0; i < FMT_CHANNELS; i++) s_vu[i] = 0;
  if (!src || !size) { set_error("MOD: empty"); return -1; }
  if (src->f) {
    if (size > SDRAM_FILE_MAX) { set_error("MOD: over 32 MB"); return -1; }
    uint32_t t0 = R_US;
    while (!(R_SDRAM & 1)) {
      if ((uint32_t) (R_US - t0) > 200000u) { set_error("MOD: SDRAM not ready"); return -1; }
    }
    uint8_t *dst = (uint8_t *) SDRAM_BASE;
    uint32_t off = 0;
    while (off < size) {
      uint32_t n = size - off;
      if (n > 4096) n = 4096;
      UINT got = 0;
      if (src_read((play_src_t *) src, off, dst + off, n, &got) != 0 || got == 0) {
        set_error("MOD: read error");
        return -1;
      }
      off += got;
      if (progress && ((off >> 15) != ((off - got) >> 15) || off == size)) progress(off, size);
    }
    M.mod = dst;
  } else {
    M.mod = src->mem;
  }
  return parse_mod(size);
}

void fpga_mod_stop(void) { M.active = 0; M.ended = 0; s_paused = 0; }
int fpga_mod_active(void) { return M.active; }
int fpga_mod_finished(void) { return M.ended; }
const char *fpga_mod_error(void) { return M.err; }
const char *fpga_mod_title(void) { return M.title; }
int fpga_mod_position(uint32_t *cur, uint32_t *total) {
  if (!M.active) return 0;
  /* the song restarts at the header restart order; the bar stops at the measured
   * length instead of running past 100% (the service ends it there) */
  uint32_t el = mod_elapsed_ms;
  *cur = (el > mod_total_ms ? mod_total_ms : el) / 1000u;
  *total = mod_total_ms / 1000u;
  if (!*total) *total = 1;
  return 1;
}

int fpga_mod_pattern_dump(fmt_pat_cell_t *dst, int max_rows, int ch_off, int max_ch) {
  if (!M.active || !M.pat || M.order < 0 || M.order >= 128) return 0;
  int pat = M.orders[M.order];
  if (pat >= M.num_pat) return 0;
  int rows = 64 < max_rows ? 64 : max_rows;
  memset(dst, 0, (size_t)rows * (size_t)max_ch * sizeof(fmt_pat_cell_t));
  for (int r = 0; r < rows; r++) {
    for (int i = 0; i < max_ch; i++) {
      int ch = ch_off + i;
      if (ch >= M.chn) break;
      const uint8_t *p = pat_cell(pat, r, ch);
      int period = ((p[0] & 0x0F) << 8) | p[1];
      int ins = (p[0] & 0x10) | (p[2] >> 4);
      int eff = p[2] & 0x0F;
      int par = p[3];
      fmt_pat_cell_t *o = &dst[r * max_ch + i];
      if (period > 0 && period != 0xFFF) {
        int n = note_from_pattern((uint32_t)period << 2) + 37;
        if (n >= 1 && n <= 120) o->note = (uint8_t)n;
      }
      o->ins = (uint8_t)ins;
      if (eff || par) {
        o->eff = (uint8_t)(eff < 10 ? ('0' + eff) : ('A' + eff - 10));
        o->par = (uint8_t)par;
      }
    }
  }
  return rows;
}

static int mod_copy_name(const uint8_t *src, int max_src, char *dst, int cap) {
  int n = max_src < cap - 1 ? max_src : cap - 1;
  int len = 0;
  for (int i = 0; i < n; i++) {
    uint8_t c = src[i];
    if (c == 0) break;
    dst[len++] = (c >= 0x20 && c < 0x7F) ? (char)c : ' ';
  }
  while (len > 0 && dst[len - 1] == ' ') len--;
  dst[len] = 0;
  return len;
}

int fpga_mod_inst_name(int idx1, char *dst, int cap) {
  if (!M.active || !M.mod || idx1 < 1 || idx1 > M.n_inst || cap <= 0) return 0;
  uint32_t off = 20u + (uint32_t)(idx1 - 1) * 30u;
  if (off + 22u > M.size) { dst[0] = 0; return 0; }
  return mod_copy_name(M.mod + off, 22, dst, cap);
}

static uint8_t mod_fx_kind(uint8_t eff, uint8_t par) {
  switch (eff) {
    case 0x0: return par ? FMT_FX_ARPEGGIO : FMT_FX_NONE;
    case 0x1: return FMT_FX_PORTA_UP;
    case 0x2: return FMT_FX_PORTA_DN;
    case 0x3: return FMT_FX_PORTA_NOTE;
    case 0x4: return FMT_FX_VIBRATO;
    case 0x5: return FMT_FX_PORTA_VOL;
    case 0x6: return FMT_FX_VIB_VOL;
    case 0x7: return FMT_FX_TREMOLO;
    case 0x8: return FMT_FX_PAN;
    case 0x9: return FMT_FX_OFFSET;
    case 0xA: return (par & 0xF0) ? FMT_FX_VOLSL_UP : (par ? FMT_FX_VOLSL_DN : FMT_FX_NONE);
    case 0xB: case 0xD: return FMT_FX_JUMP;
    case 0xF: return FMT_FX_SPEED;
    case 0xE:
      switch (par >> 4) {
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

int fpga_mod_chan_state(fmt_chan_state_t *out, int max_ch) {
  if (!M.active) return 0;
  int n = M.chn < max_ch ? M.chn : max_ch;
  for (int i = 0; i < n; i++) {
    const mod_chan_t *c = &M.ch[i];
    out[i].active = c->active;
    out[i].pan = c->pan;
    out[i].vol = c->vol_out <= 64 ? c->vol_out : 64;
    out[i].ins = c->inst;
    out[i].fx_kind = mod_fx_kind(c->eff, c->par);
    out[i].eff = c->eff;
    out[i].par = c->par;
    out[i].pad = 0;
  }
  return n;
}

int fpga_mod_chan_scope(int ch, int16_t *dst, int n) {
  if (!M.active || ch < 0 || ch >= M.chn) return 0;
  const mod_chan_t *c = &M.ch[ch];
  if (!c->active || !c->data || !c->len || !c->step || !c->vol_out) return 0;
  uint32_t pos = c->pos;
  uint32_t step = c->step;
  uint32_t len = c->len;
  uint32_t lstart = c->loop_start;
  uint32_t llen = c->loop_len;
  int vol = (int)c->vol_out;
  for (int i = 0; i < n; i++) {
    uint32_t ip = pos >> 16;
    if (ip >= len) {
      if (llen > 2) {
        ip = lstart + ((ip - lstart) % llen);
        pos = (ip << 16) | (pos & 0xFFFFu);
      } else {
        for (; i < n; i++) dst[i] = 0;
        break;
      }
    }
    dst[i] = (int16_t)((int32_t)c->data[ip] * vol * 4);
    pos += step;
    if (llen > 2 && (pos >> 16) >= lstart + llen) {
      pos -= (llen << 16);
    }
  }
  return n;
}

