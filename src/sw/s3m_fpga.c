// S3M (Scream Tracker 3) parser and replayer. Compatible with XM/IT engines.
#include <string.h>
#include <stdlib.h>
#if defined(S3M_TRACE) || defined(HOST)
#include <stdio.h>
#endif
#include "s3m_fpga.h"
#include "fastmix.h"
#include "mmio.h"
#include "audio.h"
#include "mixer.h"
#include "player_info.h"
#include "analysis.h"

#define S3M_META_BYTES  (32u * 1024u)
#define S3M_OUT_CHUNK   256
#define S3M_OUT_MAX     512

// S3M format structures
typedef struct {
  uint8_t note, instr, vol, eff, par;
} s3m_cell_t;

typedef struct {
  const uint8_t *data;     // 8-bit: unsigned PCM (ffi=1 is folded to it); 16-bit: signed
  const int16_t *hw_data;  // int16 the hardware mixer plays
  uint32_t len, loop_start, loop_len;   // frames, not bytes
  uint8_t vol;
  int pan;         // 0..255 sample panning, -1: use the channel panning
  uint8_t flags;   // raw ST3 flags: bit 0 loop, bit 1 stereo, bit 2 16-bit
  uint8_t type;    // 0: PCM, 2: AdLib (not supported)
  uint8_t is16;    // signed 16-bit PCM in `data` (already in the mixer's format)
  uint8_t hw_shift;// the hardware copy is decimated by 1 << hw_shift
  uint32_t c2spd;  // base frequency in Hz (C-2)
} s3m_sample_t;

typedef struct {
  uint32_t dosname[3];
  uint8_t memseg;
  uint16_t length, loopbeg, loopend;
  uint8_t vol, dsk, pack, attr;
  uint8_t type;
} s3m_samphdr_t;

typedef struct {
  uint8_t type, button, vol, dsk;
  uint16_t memseg, length;
} s3m_insthdr_t;

typedef struct {
  const uint8_t *data;
  uint32_t len, pos, end;
} s3m_pattern_t;

typedef struct {
  uint32_t note;
  uint64_t pos, step;      /* 32.32: the reference keeps a 32.32 sample position */
  uint32_t per, per_target, per_base;   /* MikMod Amiga period state */
  uint32_t c2spd;
  int smp, vol, pan, active, keyoff;
  int ins;                  /* the last instrument number (ST3 keeps it) */
  uint8_t eff, par;
  int eff_mem;              /* kST3EffectMemory: shared S3M effect memory */
  int porta_speed, vol_slide, tone_slide;   /* per-channel parameter memory (0 = repeat last) */
  int chan_vol;             /* Mxx/Nxy: channel volume 0..64 */
  int chan_slide;           /* Nxy parameter memory */
  int pan_slide;            /* Pxy parameter memory */
  int offset;               /* Oxx sample offset in 256-frame units */
  int hi_offset;            /* SAx: high offset in 65536-frame units */
  int offset_set;           /* the next note starts at `offset` */
  uint32_t prev_offset;     /* kST3OffsetWithoutInstrument: offset for later notes */
  int retrig_speed;         /* Qxy: retrigger every y ticks (0 = off) */
  int retrig_slide;         /* Qxy: x volume change per retrigger */
  int retrig_pos;           /* Qxy: ticks since the last retrigger */
  int trem_par, trem_pos;   /* Ixy tremor */
  int trm_spd, trm_dep, trm_pos;   /* Rxy tremolo */
  int cut_tick;             /* SCx: the tick that cuts, -1 none */
  int cut;                  /* the note has been cut (volume forced to 0) */
  int inc_zero;             /* SCx: the channel increment is zero (ST3) */
  int mute_len;             /* a sample swap past the new end: silent, fade out */
  int len_zero;             /* ST3 nLength == 0: the sample has ended/been cut */
  int note_delay;           /* SDx: the tick that plays the pending note, -1 none */
  uint8_t dly_note, dly_ins, dly_vol;
  int no_loop;              /* the note started past the loop end: no wrap */
  int surround;             /* SAx/S9x: centre panning, equal on both sides */
  int32_t mix_vol, lgain, rgain;
  uint32_t vib_pos;
  int vib_speed, vib_depth;  // vibrato speed and depth
  int vib_wave, trm_wave;    /* S3x/S4x: 0 sine, 1 ramp down, 2 square, 3 random */
  int vib_noreset, trm_noreset; /* S3x/S4x bit 2: keep the phase on a new note */
  int glissando;             /* S1x: tone portamento snaps to semitones */
  int finetune;              /* S2x: 0..15, 8 = no change (per channel) */
  int trm_fine;              /* S6x: the tremolo depth is applied at 1/4 */
  int vol_out;               // the volume the mixer uses (tremolo, tremor, channel volume)
  int vol_cur;               // smoothed volume, Q8 of 0..64
  int vol_ramp;              // 17-frame linear ramp position (-1 idle)
  int vol_ramp_start;        // Q8 gain when the ramp started
  int vol_ramp_tgt;          // Q8 target of the ramp
  int end_ramp;              // 64..0 while a one-shot sample fades out
} s3m_voice_t;

typedef struct {
  const uint8_t *mod;
  uint32_t size;
  char title[29];
  int chn, npat, nins, nsmp;
  uint32_t orders[256];
  uint32_t ins_off[99];    /* instrument parapointers (were written past orders[] and
                              clobbered smp[]: only some samples ever loaded) */
  uint32_t pat_off[99];    /* pattern parapointers */
  s3m_sample_t smp[99];
  s3m_pattern_t pat[99];
  s3m_voice_t vox[32];
  int order, row, tick, speed, bpm, tleft, spt;
  int pat_break, break_row, pos_jump;
  unsigned char ord_used[32];      /* orders already played (loop detection) */
  int pat_delay;           /* SEx: rows still to repeat */
  int stop;                /* the end marker was reached: stop at the next row */
  int loop_row;            /* SBx: row to jump back to, -1 none (ST3 keeps
                              one such state per module, not per channel) */
  int loop_count;          /* SBx: repeats still to play */
  int loop_jump;           /* SBx: the row to go back to after this row */
  int delay_hold;          /* the current tick 0 repeats the row (no decode) */
  int old_slides;          /* ST3 3.00 / flags bit 6: D slides on tick 0 too */
  int gvol, panning[32];
  uint32_t master_gain;    /* mixer gain from the header master mix volume */
  int active, ended, paused;
  char err[48];
  int vol;
  int32_t last_l, last_r, peak_l, peak_r;
  uint8_t vu[FMT_CHANNELS];
  uint32_t sample_acc;
  uint32_t samples_per_tick;
} s3m_module_t;

#if defined(S3M_TRACE) || defined(HOST)
static uint32_t s3m_dbg_frames;
#endif
#ifdef HOST
int s3m_solo_ch = -1;   /* host render diagnostic: mix only this channel */
#endif
extern uint8_t con_ram[];
#define s3m_meta con_ram
static s3m_module_t s3m_mod;
static uint8_t *s3m_file;
static uint32_t s3m_file_size;
static int s3m_active, s3m_ended, s3m_paused;
static int s3m_volume = 64;
static char s3m_err[48];
static int16_t s3m_out[S3M_OUT_CHUNK * 2];
static int32_t s3m_last_l, s3m_last_r, s3m_peak_l, s3m_peak_r;
static uint8_t s3m_vu[FMT_CHANNELS];
static char s3m_dbg[32];

#if IT_HW_MIX
/* Defined early: s3m_release() mutes the FPGA mixer before the file is read. */
static int s3m_hw;              /* this song runs on the hardware mixer */
static void s3m_hw_stop(void);
/* The hardware block itself lives after the sequencer helpers. */
static int s3m_hw_compat_expand(void);
static int s3m_hw_probe(void);
static void s3m_hw_setup(void);
static void s3m_hw_commit(void);
static uint32_t s3m_hw_tick_q(void);
#endif

static void s3m_error(const char *s) {
  int i = 0;
  for (; s && s[i] && i < (int) sizeof(s3m_err) - 1; i++) s3m_err[i] = s[i];
  s3m_err[i] = 0;
}

static void s3m_release(void) {
#if IT_HW_MIX
  s3m_hw_stop();                /* mute the FPGA mixer before touching SDRAM */
  s3m_hw = 0;
#endif
  s3m_active = s3m_ended = s3m_paused = 0;
  s3m_file = 0;
  s3m_file_size = 0;
  memset(s3m_vu, 0, sizeof(s3m_vu));
  s3m_last_l = s3m_last_r = s3m_peak_l = s3m_peak_r = 0;
  s3m_dbg[0] = 0;
}

static uint8_t read8(const uint8_t *p, uint32_t off, uint32_t max) {
  return off < max ? p[off] : 0;
}

static uint16_t read16le(const uint8_t *p, uint32_t off, uint32_t max) {
  if (off + 1 >= max) return 0;
  return p[off] | ((uint32_t)p[off+1] << 8);
}

static uint32_t read32le(const uint8_t *p, uint32_t off, uint32_t max) {
  if (off + 3 >= max) return 0;
  return p[off] | ((uint32_t)p[off+1] << 8) | ((uint32_t)p[off+2] << 16) | ((uint32_t)p[off+3] << 24);
}

static int s3m_load_patterns(const uint8_t *buf, uint32_t size, s3m_module_t *m) {
  int max_chn = 0;
  
  for (int p = 0; p < m->npat; p++) {
    uint32_t off = m->pat_off[p];
    if (off == 0 || off * 16 >= size) {
      m->pat[p].data = NULL;
      m->pat[p].len = 0;
      continue;
    }
    off *= 16;
    uint16_t plen = read16le(buf, off, size);
    if (off + 2 + plen > size) {
      s3m_error("S3M pattern truncated");
      return -1;
    }
    m->pat[p].data = buf + off + 2;
    m->pat[p].len = plen;
    m->pat[p].pos = 0;
    m->pat[p].end = 0;
    
    // Scan to find max channel across all 64 rows
    uint32_t pos = 0;
    int row = 0;
    while (pos < plen && row < 64) {
      uint8_t what = buf[off + 2 + pos++];
      if (what == 0) { row++; continue; }
      
      uint8_t ch = what & 0x1f;
      if (ch + 1 > max_chn) max_chn = ch + 1;
      
      if (what & 0x20) pos += 2;   // note + instr
      if (what & 0x40) pos++;       // vol
      if (what & 0x80) pos += 2;    // cmd + info
    }
  }
  
  m->chn = (max_chn > 32) ? 32 : max_chn;
  if (m->chn < 1) m->chn = 1;
  
  return 0;
}

static int s3m_load_samples(const uint8_t *buf, uint32_t size, s3m_module_t *m,
                            uint8_t *pcm_base, uint32_t pcm_size, int ffi) {
  uint32_t pcm_off = 0;

  for (int s = 0; s < m->nsmp; s++) {
    uint32_t hoff = m->ins_off[s];
    /* a reload must not inherit anything from the previous song */
    m->smp[s].data = NULL;
    m->smp[s].len = 0;
    m->smp[s].loop_start = 0;
    m->smp[s].loop_len = 0;
    m->smp[s].flags = 0;
    m->smp[s].is16 = 0;
    m->smp[s].pan = -1;
    m->smp[s].hw_data = NULL;
    m->smp[s].hw_shift = 0;
    if (hoff == 0) continue;
    hoff *= 16;
    if (hoff + 32 > size) continue;
    
    uint8_t type = read8(buf, hoff, size);
    
    if (type == 2) {
      s3m_error("S3M AdLib not supported");
      return -1;
    }
    if (type != 1) {
      m->smp[s].data = NULL;
      m->smp[s].len = 0;
      continue;
    }
    
    // sample data pointer is 3 bytes: a high byte at +13 and the low word at +14
    uint32_t memseg = ((uint32_t) read8(buf, hoff + 13, size) << 16)
                    | read16le(buf, hoff + 14, size);
    uint32_t doff = memseg * 16;
    
    // length at +16 u32; 16-bit samples count bytes, the mixer wants frames
    uint32_t length = read32le(buf, hoff + 16, size);
    // loop start/end are 32-bit (+0x14, +0x18)
    uint32_t loopbeg = read32le(buf, hoff + 20, size);
    uint32_t loopend = read32le(buf, hoff + 24, size);
    // volume at +28
    uint8_t vol = read8(buf, hoff + 28, size);
    // flags at +31
    uint8_t flags = read8(buf, hoff + 31, size);
    // +29 is the (rarely written) sample panning byte
    uint8_t panb = read8(buf, hoff + 29, size);
    int is16 = (flags & 4) != 0;
    int stereo = (flags & 2) != 0;

    if (is16) {                       /* byte lengths -> frames */
      length >>= 1;
      loopbeg >>= 1;
      loopend >>= 1;
    }
    uint32_t nbytes = is16 ? (length * 2u) : length;
    if (stereo) nbytes *= 2u;         /* split L block + R block */

    m->smp[s].len = length;
    m->smp[s].vol = vol;
    m->smp[s].flags = flags;                // keep the raw ST3 bits for the HW check
    m->smp[s].is16 = (uint8_t) is16;
    m->smp[s].c2spd = read32le(buf, hoff + 32, size);
    if (m->smp[s].c2spd < 100) m->smp[s].c2spd = 8363;
    
    if (doff + nbytes > size) {
      m->smp[s].data = NULL;
      m->smp[s].len = 0;
      continue;
    }
    
    pcm_off = (pcm_off + 3u) & ~3u;   /* keep a 16-bit sample word-aligned */
    if (pcm_off + nbytes > pcm_size) {
      s3m_error("S3M out of sample memory");
      return -1;
    }
    
    memcpy(pcm_base + pcm_off, buf + doff, nbytes);
    m->smp[s].data = pcm_base + pcm_off;

    /* The mixer reads 8-bit PCM as unsigned and 16-bit PCM as signed. Normalise
       the two S3M variants: ffi==1 means signed 8-bit samples, ffi!=1 means
       unsigned 16-bit ones. */
    if (!is16) {
      if (ffi == 1) {
        uint8_t *p = pcm_base + pcm_off;
        for (uint32_t i = 0; i < nbytes; i++) p[i] = (uint8_t) (p[i] ^ 0x80u);
      }
    } else if (ffi != 1) {
      /* unsigned 16-bit -> signed: flip the sign bit of every word */
      uint16_t *pw = (uint16_t *) (void *) (pcm_base + pcm_off);
      for (uint32_t i = 0; i < length * (stereo ? 2u : 1u); i++)
        pw[i] = (uint16_t) (pw[i] ^ 0x8000u);
    }

    /* S3M stereo samples are stored split: `length` frames of L, then the
       same number of R.  The mixer is mono, so average the two blocks and keep
       the first one; the rest of the copy is dead space for the next sample. */
    if (stereo && length) {
      if (is16) {
        int16_t *p = (int16_t *) (void *) (pcm_base + pcm_off);
        for (uint32_t i = 0; i < length; i++)
          p[i] = (int16_t) ((p[i] + p[length + i]) / 2);
        m->smp[s].flags = (uint8_t) (flags & ~2u);
        nbytes = length * 2u;
      } else {
        uint8_t *p = pcm_base + pcm_off;
        for (uint32_t i = 0; i < length; i++)
          p[i] = (uint8_t) ((p[i] + p[length + i] + 1u) >> 1);
        m->smp[s].flags = (uint8_t) (flags & ~2u);
        nbytes = length;
      }
    }
    
    if (flags & 1) {
      m->smp[s].loop_start = loopbeg;
      m->smp[s].loop_len = loopend > loopbeg ? loopend - loopbeg : 0;
      if (m->smp[s].loop_start > m->smp[s].len) m->smp[s].loop_start = m->smp[s].len;
      if (m->smp[s].loop_start + m->smp[s].loop_len > m->smp[s].len)
        m->smp[s].loop_len = m->smp[s].len - m->smp[s].loop_start;
    }
    
    /* the sample's own panning (0..15 -> 0..255) when the byte says it is set */
    if (panb & 0x80) m->smp[s].pan = (panb & 0x0F) * 17;
    else if ((panb & 0xF0) == 0 && (panb & 0x0F) != 0) m->smp[s].pan = (panb & 0x0F) * 17;
    else m->smp[s].pan = -1;          /* use the channel panning */
    
    pcm_off += nbytes;
  }
  return 0;
}

/* ST3's own period table.  MikMod's Amiga periods are up to 0.1% off on some
 * notes (e.g. 1525 instead of 1524 for D), which is enough to drift the phase
 * of a tonal sample by several samples per note.  Effects still work on the
 * period, not on a frequency ratio. */
static const uint16_t s3m_freqtab[12] = {
  1712,1616,1524,1440,1356,1280,1208,1140,1076,1016,960,907
};
/* libopenmpt's ModSinusTable (Tables.cpp:341): 64 entries, +-127.  Vibrato
 * and tremolo use exactly this table and the same depth shifts, so the pitch
 * modulation (and its mean, which 1/period makes non-zero) matches. */
static const int8_t s3m_sinus[64] = {
   0, 12, 25, 37, 49, 60, 71, 81, 90, 98,106,112,117,122,125,126,
 127,126,125,122,117,112,106, 98, 90, 81, 71, 60, 49, 37, 25, 12,
   0,-12,-25,-37,-49,-60,-71,-81,-90,-98,-106,-112,-117,-122,-125,-126,
-127,-126,-125,-122,-117,-112,-106,-98,-90,-81,-71,-60,-49,-37,-25,-12
};

static const uint8_t s3m_vibtab[128] = {
    0,  6, 13, 19, 25, 31, 37, 44, 50, 56, 62, 68, 74, 80, 86, 92,
   98,103,109,115,120,126,131,136,142,147,152,157,162,167,171,176,
  180,185,189,193,197,201,205,208,212,215,219,222,225,228,231,233,
  236,238,240,242,244,246,247,249,250,251,252,253,254,254,255,255,
  255,255,255,254,254,253,252,251,250,249,247,246,244,242,240,238,
  236,233,231,228,225,222,219,215,212,208,205,201,197,193,189,185,
  180,176,171,167,162,157,152,147,142,136,131,126,120,115,109,103,
   98, 92, 86, 80, 74, 68, 62, 56, 50, 44, 37, 31, 25, 19, 13,  6
};

/* S3x/S4x waveforms. 64 steps, scaled by 2 so that a "delta" is in the same
 * 0..255 range as s3m_vibtab and the existing depth formula keeps working.
 * Sine is s3m_vibtab itself (256-step phase, sign from bit 7). */
static const int16_t s3m_wave_ramp[64] = {
      0,  -8, -16, -24, -32, -40, -48, -56, -64, -72, -80, -88, -96,-104,-112,-120,
   -128,-136,-144,-152,-160,-168,-176,-184,-192,-200,-208,-216,-224,-232,-240,-248,
    254, 246, 238, 230, 222, 214, 206, 198, 190, 182, 174, 166, 158, 150, 142, 134,
    126, 118, 110, 102,  94,  86,  78,  70,  62,  54,  46,  38,  30,  22,  14,   6
};
static const int16_t s3m_wave_square[64] = {
    254,254,254,254,254,254,254,254,254,254,254,254,254,254,254,254,
    254,254,254,254,254,254,254,254,254,254,254,254,254,254,254,254,
   -254,-254,-254,-254,-254,-254,-254,-254,-254,-254,-254,-254,-254,-254,-254,-254,
   -254,-254,-254,-254,-254,-254,-254,-254,-254,-254,-254,-254,-254,-254,-254,-254
};
static const int16_t s3m_wave_random[64] = {
    196,-254, -86, 176, 204,  82,-130,-188, 250,  40,-142,-172,-140, -64, -32,-192,
     34, 144, 214, -10, 232,-138,-124, -80,  20,-122, 130, 218, -36, -76, -26,-152,
    -46, 176,  42,-188,  16, 212,  42,-224,  12, 218,  40,-176, -60,  18,-254, 236,
     84, -68, 178,  -8,-102,-144,  42, -58, 224, 246, 168,-202,-184, 196,-108,-190
};

/* S2x: S3MFineTuneTable[i] relative to 8363, Q16.  The ST3 table is not a
 * clean exponential; using it verbatim keeps S2x in tune with libopenmpt. */
static const uint32_t s3m_finetune_ratio[16] = {
  61869, 62229, 62574, 63052, 63530, 64016, 64509, 64886,
  65536, 65928, 66320, 66837, 67244, 67793, 68357, 68624
};

static int s3m_wave_delta(int wave, uint32_t pos) {
  int p = (int) (pos & 0x3F);
  switch (wave & 3) {
    case 1: return s3m_wave_ramp[p] >> 1;      /* our tables are +-254: /2 */
    case 2: return s3m_wave_square[p] >> 1;
    case 3: return s3m_wave_random[p] >> 1;
    default: return s3m_sinus[p];              /* exactly the reference table */
  }
}


/* ---------------------------------------------------------------- pitch --
 * The ST3 pitch chain, written out in the same three steps as the reference
 * player (libopenmpt 0.8.10, Snd_fx.cpp / Sndmix.cpp):
 *
 *   period = note -> ST3 period    GetPeriodFromNote   (contains C-5 speed)
 *   freq   = period -> Hz          GetFreqFromPeriod   (does NOT use C-5)
 *   step   = freq -> mixer step    GetChannelIncrement
 *
 * Keeping the three steps separate is what makes the behaviour auditable:
 * a C-5 speed change moves `period` only after the next note/slide, while
 * `step` follows `period` (see s3m_apply_period()).
 */

/* GetFreqFromPeriod for S3M: 8363*1712/period, truncated, C-5 speed unused. */
static uint32_t s3m_freq_of_period(uint32_t period) {
  if (!period) period = 1;
  return (uint32_t) ((8363ull * 1712ull) / period);
}

/* GetChannelIncrement: Hz -> 16.16 step of the 48 kHz output. */
static uint32_t s3m_step_of_freq(uint32_t freq) {
  uint64_t step = ((uint64_t) freq << 16) / 48000u;
  return step > 0xFFFFFFFFu ? 0xFFFFFFFFu : (uint32_t) step;
}

static uint64_t s3m_step_from_period(uint32_t per) {
  /* One 64-bit division, like the reference: it keeps 16 fractional bits of
     the frequency (GetFreqFromPeriod returns a FREQ_FRACBITS value) and only
     then divides by the mixing rate.  Rounding the frequency to whole Hz
     first drifts the phase by up to 1 Hz, which is audible as decorrelation
     on long high notes (SPRING ch0). */
  if (!per) per = 1;
  /* Reference arithmetic (Snd_defs.h: FREQ_FRACBITS = 4): GetFreqFromPeriod
     returns 8363*1712*16/period (truncated), then GetChannelIncrement turns
     that into a 32.32 step.  Reproducing both truncations keeps the sample
     position bit-identical to libopenmpt over long notes. */
  uint64_t freq_q4 = ((uint64_t) 8363u * 1712u * 16u) / per;
  return (freq_q4 << 32) / (48000u * 16u);
}

/* GetPeriodFromNote for S3M: 8363 * (FreqS3MTable[n%12] << 5) /
 * (c5 << (n/12 + 1)), one 64-bit division with truncation.  With c5 == 8363
 * and C-4 this is 1712, the classic ST3 value. */
static uint32_t s3m_period_from_n12(int n12, uint32_t c2spd) {
  if (n12 < 0) n12 = 0;
  int oct = n12 / 12 + 1;
  uint64_t num = (uint64_t) 8363u * ((uint32_t) s3m_freqtab[n12 % 12] << 5);
  uint64_t den = (uint64_t) (c2spd ? c2spd : 8363u) << (oct > 15 ? 15 : oct);
  uint32_t per = (uint32_t) (num / den);
  return per ? per : 1;
}

static uint32_t s3m_period_for(int note, uint32_t c2spd) {
  int n12 = ((note >> 4) & 0x0F) * 12 + (note & 0x0F);
  return s3m_period_from_n12(n12, c2spd);
}

/* libopenmpt's S3M sample pre-amp from the master mix volume byte: bit 7 is
 * "stereo", the low 7 bits 0..127 (0 means the default 48), clamped to 16,
 * and a mono module is scaled by 8/11.  The base constant was chosen once so
 * the absolute RMS matches libopenmpt (no per-file calibration). */
static uint32_t s3m_master_gain(uint8_t mv) {
  int pre;
  if (!(mv & 0x7Fu)) pre = 48;
  else { pre = mv & 0x7F; if (pre < 16) pre = 16; }
  if (!(mv & 0x80u)) pre = pre * 8 / 11;
  return (uint32_t) ((pre * 8600) >> 10);
}

/* ST3 clamps only the final output period (Load_s3m.cpp:233-234: min 64,
 * max 32767; Sndmix.cpp:2392), the channel's own period keeps sliding. */
static void s3m_apply_period(s3m_voice_t *v) {
  uint32_t p = v->per;
  if (p < 64u) p = 64u;
  else if (p > 32767u) p = 32767u;
  v->step = s3m_step_from_period(p);
}

/* S1x: the note at or above the current pitch (libopenmpt's lower_bound on
 * the period table), i.e. glissando steps up as soon as the slid period drops
 * below a semitone). */
static uint32_t s3m_gliss_period(uint32_t per, uint32_t c2spd) {
  for (int n = 0; n < 120; n++) {
    uint32_t p = s3m_period_from_n12(n, c2spd);
    if (p <= per) return p;
  }
  return s3m_period_from_n12(119, c2spd);
}


/* A fast volume reload (InstrumentChange / volume column): a linear 17-sample
 * ramp from the current gain to the new one; a running ramp restarts from the
 * value it has reached, so there is no step. */
static void s3m_vol_ramp(s3m_voice_t *v, int vol) {
  v->vol_ramp_tgt = (vol < 0 ? 0 : (vol > 64 ? 64 : vol)) << 8;
  v->vol_ramp_start = v->vol_cur < 0 ? 0 : v->vol_cur;
  v->vol_ramp = 0;                 /* restart from the gain reached so far */
}

/* Start a note (the row decoder and the SDx note delay both call this). */
static void s3m_note_on(s3m_module_t *m, int ch, int note, int instr, int vol) {
  if (ch < 0 || ch >= 32) return;
  s3m_voice_t *v = &m->vox[ch];
#ifdef HOST
  { const char *tn = getenv("S3M_TRACE_NOTES");
    if (tn && ch == atoi(tn))
      fprintf(stderr, "NOTE t=%.4f ord=%d row=%d ch=%d note=%d ins=%d\n",
              s3m_dbg_frames / 48000.0, m->order, m->row, ch, note, instr); }
#endif
  int cell_instr = instr;
  v->mute_len = 0;
  v->inc_zero = 0;
  v->len_zero = 0;
  v->vol_ramp = -1;
  /* ST3 only calls InstrumentChange when the cell has an instrument number
     (libopenmpt Snd_fx.cpp:3120).  A lone note keeps the channel's sample,
     volume and C-5 speed - that is how S2x and a sample swap survive into
     the following notes. */
  if (cell_instr > 0 && cell_instr <= m->nsmp) {
    v->ins = cell_instr;
    v->smp = cell_instr - 1;
    v->vol = m->smp[cell_instr - 1].vol;
    {
      uint32_t c2 = m->smp[cell_instr - 1].c2spd;
      if (v->finetune >= 0 && v->finetune < 16)
        c2 = (uint32_t) (((uint64_t) c2 * s3m_finetune_ratio[v->finetune]) >> 16);
      v->c2spd = c2;
    }
  } else if (v->smp < 0) {
    /* no sample ever played on this channel: the note is silent
       (libopenmpt NoteChange returns early when pModSample is null) */
    v->note = note;
    v->active = 0;
    v->vol_out = 0;
    return;
  }
  if (vol > 0 && vol <= 64) v->vol = vol;
  /* The sample's own panning wins on a new note; otherwise the note uses the
     channel pan, which Xxx/S8x/Pxy update so it persists across notes. */
  if (v->smp >= 0 && v->smp < 99 && m->smp[v->smp].pan >= 0) {
    v->pan = m->smp[v->smp].pan;
    v->surround = 0;
  } else {
    v->pan = m->panning[ch];
  }
  if (note > 0 && note < 254) {
    uint32_t c2spd = v->c2spd ? v->c2spd : 8363;
    const s3m_sample_t *sm = (v->smp >= 0 && v->smp < 99) ? &m->smp[v->smp] : 0;
    uint32_t start = (uint32_t) v->hi_offset << 16;   /* SAx high offset */
    if (v->offset_set) {                     /* Oxx in this cell */
      start += (uint32_t) v->offset << 8;
      v->offset_set = 0;
    } else if (cell_instr <= 0 && v->prev_offset) {
      /* kST3OffsetWithoutInstrument: a note without an instrument recalls it */
      start += v->prev_offset << 8;
    }
    if (cell_instr > 0) v->prev_offset = 0;  /* a note with an instrument clears it */
    /* an offset past the sample restarts a looped sample at its loop point;
       past the loop end the rest of the sample plays without looping (ST3) */
    v->no_loop = 0;
    if (!sm || !sm->data || !sm->len) {
      /* an instrument with no playable data (empty / unloaded sample) is
         silent, but it must not leave a voice pointing at no sample */
      v->note = note;
      v->smp = -1;
      v->mute_len = 0;
      v->len_zero = 1;
      v->active = 0;
      v->vol_out = 0;
      return;
    }
    {
      if (start > sm->len && (sm->flags & 1) && sm->loop_len) start = sm->loop_start;
      if (start >= sm->len) { v->active = 0; v->note = note; return; }
      if ((sm->flags & 1) && sm->loop_len &&
          start >= sm->loop_start + sm->loop_len) v->no_loop = 1;
    }
    v->note = note;
    info_note(ch, ((note >> 4) & 15) * 12 + (note & 15), instr, v->vol);
    v->c2spd = c2spd;
    v->pos = (uint64_t) start << 32;                    /* Oxx: start inside the sample */
    v->per = v->per_target = v->per_base = s3m_period_for(note, c2spd);
    s3m_apply_period(v);
    if (!v->vib_noreset) v->vib_pos = 0;
    if (!v->trm_noreset) v->trm_pos = 0;
    v->trem_pos = 0;
    v->retrig_pos = 0;
    v->end_ramp = 0;
    v->vol_cur = 0;
    s3m_vol_ramp(v, v->vol);       /* 17-frame attack, like ST3 */
    v->active = 1;
    v->keyoff = 0;
    v->cut = 0;
    v->cut_tick = -1;
    v->note_delay = -1;
  }
  v->vol_out = v->vol;
}

static void s3m_note_off(s3m_voice_t *v) {
  v->keyoff = 1;
  v->active = 0;
}

static int s3m_clampi(int x, int lo, int hi) {
  return x < lo ? lo : (x > hi ? hi : x);
}

/* Every sequencer tick: the effect of the cell, then the volume the mixer uses.
 * Effect numbers are the S3M ones (1..26, i.e. A..Z), never ASCII letters. */
static void s3m_tick_effects(s3m_module_t *m) {
  int tick = m->tick;
  for (int ch = 0; ch < m->chn; ch++) {
    s3m_voice_t *v = &m->vox[ch];
    int eff = v->eff;
    int par = v->par;
    int trem_add = 0;          /* R tremolo, in volume units */
    int gate = 1;              /* I tremor */

    /* SDx: the note held back to its tick (the voice is still silent here) */
    if (v->note_delay >= 0 && tick == v->note_delay) {
      s3m_note_on(m, ch, v->dly_note, v->dly_ins, 0);
      if (v->dly_vol) {                 /* the volume column comes after the note */
        v->vol = v->dly_vol;
        s3m_vol_ramp(v, v->vol);
      }
      v->note_delay = -1;
      eff = v->eff;
      par = v->par;
    }
    if (!v->active) continue;
    /* SCx: the note is cut from its tick on (the channel increment becomes 0) */
    if (v->cut_tick >= 0 && tick >= v->cut_tick) {
      v->cut = 1;
      v->inc_zero = 1;
    }

    /* The reference starts every tick from chn.nPeriod and lets arpeggio and
       vibrato modify that copy (Sndmix.cpp ReadNote).  v->per is our played
       copy, so it is reset to the base on every tick, not just on row start -
       this is also what makes the arpeggio -> vibrato order compose. */
    if (v->per_base) v->per = v->per_base;
    /* The reference recomputes the increment from period and C-5 speed on
       every tick (Sndmix.cpp:2411).  Our step is cached, so a C-5 change on a
       portamento row (:1607) used to stay invisible until the next slide. */
    s3m_apply_period(v);

    if (!eff) {
      v->vol_out = (v->cut ? 0 : s3m_clampi(v->vol, 0, 64)) * v->chan_vol / 64;
      continue;
    }

    /* Dxy / Kxy / Lxy volume slide (parameter memory, fine slides on tick 0).
       ST3 compatibility: the combined commands Kxy/Lxy never slide on the
       first tick (libopenmpt kS3MIgnoreCombinedFineSlides, on by default). */
    if (eff == 0x04 || ((eff == 0x0B || eff == 0x0C) && tick)) {
      int inf = par ? par : v->vol_slide;
      int hi = inf >> 4, lo = inf & 15;
      if (!lo) { if (tick || m->old_slides) v->vol += hi; }
      else if (!hi) { if (tick || m->old_slides) v->vol -= lo; }
      else if (lo == 0x0F) { if (!tick) v->vol += hi ? hi : 15; }
      else if (hi == 0x0F) { if (!tick) v->vol -= lo ? lo : 15; }
      v->vol = s3m_clampi(v->vol, 0, 64);
    }
    if (eff == 0x05 || eff == 0x06) {              /* Exy/Fxy tone slide */
      int inf = par ? par : v->tone_slide;
      int hi = inf >> 4, lo = inf & 15;
      int32_t d = 0;
      if (hi == 0x0F) { if (!tick) d = lo << 2; }
      else if (hi == 0x0E) { if (!tick) d = lo; }
      else if (tick) d = inf << 2;
      if (d) {
        int down = (eff == 0x05);                  /* E slides the period up (pitch down) */
        if (down) v->per += (uint32_t) d;
        else v->per = v->per > (uint32_t) d ? v->per - (uint32_t) d : 1;
        v->per_base = v->per;
        s3m_apply_period(v);
      }
    }
    if (eff == 0x07 || eff == 0x0C) {              /* Gxy/Lxy tone portamento */
      if (tick) {
        uint32_t speed = (uint32_t) (v->porta_speed ? v->porta_speed : 1) * 4u;
        uint32_t cur = v->per_base;               /* the continuous (unsnapped) slide */
        if (cur > v->per_target) cur = (cur - v->per_target > speed) ? cur - speed : v->per_target;
        else if (cur < v->per_target) cur = (v->per_target - cur > speed) ? cur + speed : v->per_target;
        v->per_base = cur;
        /* S1x: snap only the played period, so the slide keeps progressing */
        v->per = v->glissando ? s3m_gliss_period(cur, v->c2spd) : cur;
        s3m_apply_period(v);
      }
    }
    if (eff == 0x0A) {                             /* Jxy arpeggio x/y semitones */
      int x = par >> 4, y = par & 15;
      int n12 = ((v->note >> 4) & 0x0F) * 12 + (v->note & 0x0F);
      int t = tick % 3;
      v->per = s3m_period_from_n12(n12 + (t == 1 ? x : t == 2 ? y : 0), v->c2spd);
      s3m_apply_period(v);
    }
    if (eff == 0x08 || eff == 0x0B || eff == 0x15) {  /* Hxy/Kxy vibrato, Uxy fine */
      if (!tick && (eff == 0x08 || eff == 0x15)) {     /* Kxy keeps the Hxy parameters */
        if (par >> 4) v->vib_speed = par >> 4;
        if (par & 15) v->vib_depth = (eff == 0x15) ? (par & 15) << 2   /* kST3VibratoMemory */
                                                   : (par & 15) << 2;
      }
      {
        int amp = s3m_wave_delta(v->vib_wave, v->vib_pos);
        /* Sndmix.cpp:1738: vdelta = -(delta * depth) / (1 << vdepth),
           vdepth = 6 (Hxy) or 8 (Uxy); depth is stored *4 like the reference.
           DoFreqSlide (Snd_fx.cpp:6326) does `period -= vdelta`, and the
           reference divides with C truncation towards zero, not an arithmetic
           shift (a negative delta otherwise lands one period unit lower). */
        int32_t den = (eff == 0x15) ? 256 : 64;
        int32_t d = ((int32_t) amp * v->vib_depth) / den;
        int32_t np = (int32_t) v->per + d;
        v->per = np > 0 ? (uint32_t) np : 1;
        s3m_apply_period(v);
        /* Sndmix.cpp:1667: ST3_SONG_FIRSTTICK applies the delta but does not
           advance the phase on tick 0 (advancePosition). */
        if (tick) v->vib_pos += (uint32_t) (v->vib_speed ? v->vib_speed : 1);
      }
    }
    if (eff == 0x09) {                             /* Ixy tremor: on x+1, off y+1 */
      int inf = par ? par : v->trem_par;
      if (inf) {
        int on = (inf >> 4) + 1, off = (inf & 15) + 1;
        v->trem_pos %= (on + off);
        if (v->trem_pos >= on) gate = 0;
        v->trem_pos++;
      }
    }
    if (eff == 0x12 || (eff == 0x13 && (par >> 4) == 0x06)) {  /* Rxy tremolo, S6x fine */
      int fine = (eff == 0x13);
      if (!tick) {
        if (par & 0x0F) v->trm_dep = par & 0x0F;
        if (!fine && (par & 0xF0)) v->trm_spd = (par & 0xF0) >> 2;
        v->trm_fine = fine;
      }
      {
        int amp = s3m_wave_delta(v->trm_wave, v->trm_pos);
        /* Same scale as the reference (delta +-127, attenuation 1<<6,
           Sndmix.cpp:952, C division truncating towards zero). */
        trem_add = fine ? (((int32_t) amp * v->trm_dep) / 256)
                        : (((int32_t) amp * v->trm_dep) / 64);
        if (tick) v->trm_pos += (uint32_t) (v->trm_spd ? v->trm_spd : 1);
      }
    }
    if (eff == 0x0E) {                             /* Nxy channel volume slide */
      int inf = par ? par : v->chan_slide;
      int hi = inf >> 4, lo = inf & 15;
      if (!hi) { if (tick) v->chan_vol -= lo; }
      else if (!lo) { if (tick) v->chan_vol += hi; }
      else if (hi == 0x0F) { if (!tick) v->chan_vol -= lo; }
      else if (lo == 0x0F) { if (!tick) v->chan_vol += hi; }
      v->chan_vol = s3m_clampi(v->chan_vol, 0, 64);
    }
    if (eff == 0x10) {                             /* Pxy panning slide */
      int inf = par ? par : v->pan_slide;
      int hi = inf >> 4, lo = inf & 15;
      int pan = v->pan;
      if (!hi) pan += lo << 2;
      else if (!lo) pan -= hi << 2;
      else if (hi == 0x0F) { if (!tick) pan += lo << 2; }
      else if (lo == 0x0F) { if (!tick) pan -= hi << 2; }
      v->pan = s3m_clampi(pan, 0, 255);
      m->panning[ch] = v->pan;
    }
    if (eff == 0x11 && v->retrig_speed > 0) {        /* Qxy retrigger + volume */
      /* the counter runs across rows: the first tick after a Q row retriggers.
         kST3RetrigAfterNoteCut: no retrigger once SCx cut the note. */
      if (!v->cut && v->retrig_pos && (v->retrig_pos % v->retrig_speed) == 0) {
        int x = v->retrig_slide;
        v->pos = 0;
        switch (x) {
          case 1: case 2: case 3: case 4: case 5: v->vol -= 1 << (x - 1); break;
          case 6: v->vol = (2 * v->vol) / 3; break;
          case 7: v->vol >>= 1; break;
          case 9: case 10: case 11: case 12: case 13: v->vol += 1 << (x - 9); break;
          case 14: v->vol = (3 * v->vol) >> 1; break;
          case 15: v->vol <<= 1; break;
          default: break;
        }
        v->vol = s3m_clampi(v->vol, 0, 64);
      }
      v->retrig_pos++;
    }

    /* the volume the mixer plays: base + tremolo, gated by tremor, scaled by
       the channel volume and silenced by a note cut */
    if (!gate) v->vol_out = 0;
    else {
      int loud = s3m_clampi(v->vol + trem_add, 0, 64);
      if (v->cut) loud = 0;
      v->vol_out = loud * v->chan_vol / 64;
    }
  }
}

/* One sequencer tick: row decode at tick 0, the per-tick effects, then the
 * row/order advance. Returns 0 when the order list ended (s3m_active is
 * cleared); the caller drops the rest of its sample block then. */
/* One pattern cell: the ST3 row semantics in one place.  The caller has
 * already checked the channel range; `par` is the raw effect parameter
 * (the per-effect memory is resolved below, before it is used). */
static void s3m_cell(s3m_module_t *m, int ch, uint8_t note, uint8_t instr,
                     uint8_t vol, int has_vol, uint8_t eff, uint8_t par) {
          s3m_voice_t *v = &m->vox[ch];
#ifdef S3M_TRACE
          int dbg_smp0 = v->smp;
          uint32_t dbg_pos0 = v->pos;
#endif
          uint8_t cell_par = par;
          /* kST3EffectMemory: a zero parameter reuses the last non-zero S3M
             effect parameter of the channel (the memory is shared between the
             effects in ST3, not per command). */
          if (eff && !par &&
              (eff == 0x04 || eff == 0x05 || eff == 0x06 || eff == 0x09 ||
               eff == 0x0A || eff == 0x0B || eff == 0x0C || eff == 0x11 ||
               eff == 0x12 || eff == 0x13))
            par = (uint8_t) v->eff_mem;
          int s_cmd = (eff == 0x13) ? (par >> 4) : -1;
          if (eff == 0x13 && s_cmd == 0x0D) {
            /* SDx: the note starts on tick x, not on the row tick */
            v->eff = eff;
            v->par = par;
            if (note) {
              v->note_delay = par & 0x0F;
              v->dly_note = note;
              v->dly_ins = instr;
              v->dly_vol = (uint8_t) (has_vol && vol <= 64 ? vol : 0);
            }
            if (has_vol && vol <= 64) {
              v->vol = vol;
              s3m_vol_ramp(v, v->vol);    /* CHN_FASTVOLRAMP for the volume column */
            }
            if (cell_par) v->eff_mem = cell_par;
          } else {
            if (eff == 0x0F) {              /* Oxx: the offset for the next note */
              if (par) v->offset = par;
              v->offset_set = 1;
              v->prev_offset = (uint32_t) v->offset;
            }
            if (instr > 0 && instr <= m->nsmp &&
                ((eff == 0x07 || eff == 0x0C) || !note)) {
              /* ST3 InstrumentChange: a cell instrument reloads the volume in
                 every case.  A portamento with the same sample and a non-zero
                 length does nothing else (:1736); a sample change on a live
                 voice only takes the volume and raw C-5 speed (:1610);
                 otherwise the sample is swapped too and a position past the
                 new end mutes the voice (:3166). */
              const s3m_sample_t *ns = &m->smp[instr - 1];
              int old = v->smp, old_c2 = (int) v->c2spd, old_vol = v->vol;
              int have_data = ns->data && ns->len;
              int sample_changed = (old >= 0) && (instr - 1 != old);
              int nota = (note > 0 && note < 254);
              int porta = nota && (eff == 0x07 || eff == 0x0C);
              int path = 0;   /* 0 full, 1 :1736, 2 :1610 early */
              const char *pname = "full";
              v->ins = instr;
              if (have_data) {
                v->vol = ns->vol;
                /* InstrumentChange reloads the volume without a new note:
                   the reference ramps it in 17 samples. */
                s3m_vol_ramp(v, v->vol);
              }
              if (porta && !sample_changed && !v->len_zero) {
                path = 1; pname = "1736";
              } else if (porta && sample_changed && !v->inc_zero) {
                path = 2; pname = "early";
                if (have_data) v->c2spd = ns->c2spd;
              } else {
                v->smp = instr - 1;
                if (have_data) v->c2spd = ns->c2spd;
                v->len_zero = 0;
                if (old != v->smp && ((v->pos >> 32) > ns->len)) {
                  v->mute_len = 1;
                  v->len_zero = 1;   /* nLength = 0 */
                }
              }
#ifdef S3M_TRACE
              if (eff == 0x07 || eff == 0x0C) {
                fprintf(stderr,
                  "G t=%.4f ord=%d row=%d ch=%d note=%02x ins=%d path=%s "
                  "incz=%d smpchg=%d smp=%d->%d c2=%d->%d vol=%d->%d per=%u "
                  "hasvol=%d volcol=%d\n",
                  s3m_dbg_frames / 48000.0, m->order, m->row, ch, note, instr,
                  pname, v->inc_zero, sample_changed, old, v->smp,
                  old_c2, (int) v->c2spd, old_vol, v->vol, v->per,
                  has_vol, has_vol ? vol : -1);
              }
#else
              (void) path; (void) pname; (void) old_c2; (void) old_vol;
#endif
            }
            if (note && (eff == 0x07 || eff == 0x0C) && v->active) {
              /* tone portamento: slide to the new note instead of retriggering.
                 per/per_base stay; the target is the note with the new C-5
                 speed (NoteChange), so the frequency law stays 8363*1712/per. */
              v->note = note;
              v->per_target = s3m_period_for(note, v->c2spd);
              if (par && eff == 0x07) v->porta_speed = par;  /* Lxy's param is the vol slide */
            } else if (note) {
              s3m_note_on(m, ch, note, instr, vol);
            }
            if (has_vol && vol <= 64) {                     /* 0 is a real volume */
              v->vol = vol;
              s3m_vol_ramp(v, v->vol);    /* CHN_FASTVOLRAMP for the volume column */
            }
            if (note == 254) s3m_note_off(v);                /* ST3 key off */

            if (eff) {
              v->eff = eff;
              v->par = par;
              switch (eff) {
                case 0x01: if (par) m->speed = par; break;            /* Axx speed */
                case 0x02: m->pos_jump = par; break;                  /* Bxx jump */
                case 0x03:                                            /* Cxx break, BCD */
                  if (par >= 0x64) par = 0;
                  m->pat_break = 1;
                  m->break_row = ((par >> 4) * 10) + (par & 0x0F);
                  break;
                case 0x04: if (par) v->vol_slide = par; break;        /* Dxy */
                case 0x05: case 0x06: if (par) v->tone_slide = par; break;
                case 0x07: if (par) v->porta_speed = par; break;      /* Gxx */
                case 0x08: break;                                    /* Hxy vibrato */
                case 0x09: if (par) v->trem_par = par; break;         /* Ixy tremor */
                case 0x0A: break;                                    /* Jxy arpeggio */
                case 0x0B: if (par) v->vol_slide = par; break;        /* Kxy H+D */
                case 0x0C: if (par) v->vol_slide = par; break;        /* Lxy G+D */
                case 0x0D: v->chan_vol = par > 64 ? 64 : par; break;  /* Mxx chan vol */
                case 0x0E: if (par) v->chan_slide = par; break;       /* Nxy chan slide */
                case 0x0F: break;                                    /* Oxx handled above */
                case 0x10: if (par) v->pan_slide = par; break;        /* Pxy pan slide */
                case 0x11:                                            /* Qxy retrig */
                  if (par) {
                    v->retrig_speed = par & 0x0F;
                    v->retrig_slide = par >> 4;
                  }
                  break;
                case 0x12: break;                                    /* Rxy tremolo */
                case 0x13:                                            /* Sxx */
                  switch (s_cmd) {
                    case 0x1: v->glissando = (par & 0x0F) != 0; break;   /* S1x glissando */
                    case 0x2:                                            /* S2x set finetune */
                      if (par & 0x0F) v->finetune = par & 0x0F;
                      if (v->active && v->smp >= 0 && v->smp < m->nsmp) {
                        uint32_t c2 = m->smp[v->smp].c2spd;
                        if (v->finetune >= 0 && v->finetune < 16)
                          c2 = (uint32_t) (((uint64_t) c2 *
                                            s3m_finetune_ratio[v->finetune]) >> 16);
                        v->c2spd = c2;
                        v->per = v->per_target = v->per_base = s3m_period_for(v->note, c2);
                        s3m_apply_period(v);
                      }
                      break;
                    case 0x3:                                            /* S3x vibrato waveform */
                      v->vib_wave = par & 0x03;
                      v->vib_noreset = 0;   /* libopenmpt masks S3x to 2 bits */
                      break;
                    case 0x4:                                            /* S4x tremolo waveform */
                      v->trm_wave = par & 0x03;
                      v->trm_noreset = 0;   /* libopenmpt masks S4x to 2 bits */
                      break;
                    case 0x6: break;                                     /* S6x fine tremolo (tick handler) */
                    case 0x8: v->pan = (par & 0x0F) * 17; v->surround = 0;
                              m->panning[ch] = v->pan; break;               /* S8x pan */
                    /* S9x: sound control.  S90 = surround off, S91 = surround
                       on with centre panning; other S9 subcommands are MPT
                       extensions that ST3 does not use. */
                    case 0x9:
                      if ((par & 0x0F) == 0) { v->surround = 0; }
                      else if ((par & 0x0F) == 1) {
                        v->surround = 1;
                        v->pan = 128;
                        m->panning[ch] = v->pan;
                      }
                      break;
                    /* SAx: high sample offset (Snd_fx.cpp:5389-5398), not
                       surround.  With a note in the same cell it also moves
                       the position to param << 16 frames. */
                    case 0xA:
                      v->hi_offset = par & 0x0F;
                      break;
                    case 0xC:                                   /* SCx note cut */
                      /* ST3 does not cut a note with SC0 (libopenmpt:5413) */
                      if ((par & 0x0F) == 0) break;
                      v->cut_tick = par & 0x0F;
                      break;
                    case 0xE:                                   /* SEx pattern delay */
                      m->pat_delay = par & 0x0F;
                      break;
                    case 0xB: {                                 /* SBx pattern loop */
                      /* ST3 has no per-channel loop memory: the start row and
                         the counter live in the module.  SB0 marks the start;
                         SBx counts down and, when the count runs out, the next
                         bare SB0 starts after the finished loop. */
                      int n = par & 0x0F;
                      if (!n) {
                        m->loop_row = m->row;
                      } else if (m->loop_count) {
                        if (--m->loop_count == 0) m->loop_row = m->row + 1;
                        else m->loop_jump = m->loop_row;
                      } else {
                        m->loop_count = n;
                        if (m->loop_row >= 0) m->loop_jump = m->loop_row;
                      }
                      break;
                    }
                    default: break;
                  }
                  break;
                case 0x14:                                  /* Txx tempo */
                  if (par >= 0x20) {
                    m->bpm = par;
                    m->samples_per_tick = 120000u / (uint32_t) m->bpm;
                  }
                  break;
                case 0x15: break;                           /* Uxy fine vibrato (tick handler) */
                case 0x16:                                  /* Vxx global volume */
                  m->gvol = par > 64 ? 64 : par;
                  break;
                case 0x18:                                  /* Xxx panning */
                  if (par > 128) { v->pan = 128; v->surround = 1; }
                  else { v->pan = (par == 128) ? 255 : par * 2; v->surround = 0; }
                  m->panning[ch] = v->pan;
                  break;
                case 0x17: case 0x19: break;   /* Wxy/Yxy are not ST3 commands, ignore */
                default: break;
              }
              if (cell_par) v->eff_mem = cell_par;
            }
#ifdef S3M_TRACE
            if (instr == 25) {
              fprintf(stderr,
                "R t=%.4f ord=%d row=%d ch=%d ins=%d vol=%d hasvol=%d volcol=%d "
                "per=%u per_t=%u c2=%u smp=%d pos=%u smp0=%d pos0=%u\n",
                s3m_dbg_frames / 48000.0, m->order, m->row, ch, instr,
                v->vol, has_vol, has_vol ? vol : -1, v->per, v->per_target,
                v->c2spd, v->smp, v->pos, dbg_smp0, dbg_pos0);
            }
#endif
          }
}

static int s3m_seq_tick(void) {
  s3m_module_t *m = &s3m_mod;

  m->tick++;
  if (m->tick >= m->speed) m->tick = 0;

  /* The end marker stops the song after the last row has played its ticks
     (ST3 finishes the row; stopping at its first tick cuts ~speed-1 ticks). */
  if (m->stop && m->tick == 0) {
    s3m_ended = 1;
    s3m_active = 0;
    return 0;
  }

  // Process next row
  if (m->tick == 0 && m->row < 64) {
    if (m->row == 0 && m->order >= 0 && m->order < 256)
      m->ord_used[m->order >> 3] |= (unsigned char)(1u << (m->order & 7));
    if (m->delay_hold) {
      /* SEx: the row is played again, the cells are not read a second time */
      m->delay_hold = 0;
    } else {
    /* A command applies to its own row only; without this the last vibrato
     * or portamento kept running until another command replaced it. */
    for (int i = 0; i < m->chn; i++) {
      m->vox[i].eff = 0;
      m->vox[i].cut_tick = -1;
      m->vox[i].note_delay = -1;   /* an SDx this row never reached its tick */
    }
    uint8_t ord_idx = m->orders[m->order];
    if (ord_idx < 0xFF && ord_idx < m->npat && m->pat[ord_idx].data) {
      s3m_pattern_t *pat = &m->pat[ord_idx];

      // Reset pattern pos for new row
      uint32_t row_pos = 0;
      int row_count = 0;
      uint32_t pos = 0;

      // Scan to current row
      while (pos < pat->len && row_count <= m->row) {
        uint32_t row_start = pos;
        int channels_in_row = 0;

        while (pos < pat->len) {
          uint8_t what = pat->data[pos++];
          if (what == 0) break;

          uint8_t ch = what & 0x1f;
          if (what & 0x20) pos += 2;
          if (what & 0x40) pos++;
          if (what & 0x80) pos += 2;

          channels_in_row++;
        }

        if (row_count == m->row) {
          row_pos = row_start;
          break;
        }
        row_count++;
      }

      // Decode cells at current row
      pos = row_pos;
      while (pos < pat->len) {
        uint8_t what = pat->data[pos++];
        if (what == 0) break;

        uint8_t ch = what & 0x1f;

        uint8_t note = 0, instr = 0, vol = 0, eff = 0, par = 0;
        int has_vol = 0;

        if (what & 0x20) {
          if (pos < pat->len) note = pat->data[pos++];
          if (pos < pat->len) instr = pat->data[pos++];
        }
        if (what & 0x40) {
          if (pos < pat->len) vol = pat->data[pos++];
          has_vol = 1;
        }
        if (what & 0x80) {
          if (pos < pat->len) eff = pat->data[pos++];
          if (pos < pat->len) par = pat->data[pos++];
        }

        if (ch < m->chn) s3m_cell(m, ch, note, instr, vol, has_vol, eff, par);
      }
    }
    }
  }

#ifdef HOST
  { const char *tc = getenv("S3M_TRACE_CH");
    if (tc) { int c = atoi(tc);
      if (c >= 0 && c < m->chn) {
        s3m_voice_t *v = &m->vox[c];
        fprintf(stderr, "ROW t=%.4f ord=%d row=%d ch=%d per=%u pt=%u vol=%d c5=%u smp=%d pos=%u act=%d eff=%02x par=%02x base=%u spd=%d tk=%d\n",
                s3m_dbg_frames / 48000.0, m->order, m->row, c, v->per, v->per_target,
                v->vol, v->c2spd, v->smp, (unsigned) (v->pos >> 32), v->active, v->eff, v->par, v->per_base, m->speed, m->tick);
      } } }
#endif
  s3m_tick_effects(m);

  if (m->tick == 0) {
    if (m->pat_delay > 0) {            /* SEx: play this row once more */
      m->pat_delay--;
      m->delay_hold = 1;
    } else if (m->pos_jump >= 0) {     /* Bxx: jump after this row */
      /* Jumping to an order that has already been played means the song is
         looping; libopenmpt's duration ends at the first repeated position,
         so stop here instead of playing the file forever (Gba1.s3m). */
      if (m->pos_jump >= 0 && m->pos_jump < 256 &&
          (m->ord_used[m->pos_jump >> 3] & (1u << (m->pos_jump & 7))))
        m->stop = 1;
      m->order = m->pos_jump;
      m->row = m->pat_break ? m->break_row : 0;
      m->pat_break = 0;
      m->pos_jump = -1;
    } else if (m->pat_break) {         /* Cxx: next order, row from the command */
      m->order++;
      m->row = m->break_row;
      m->pat_break = 0;
    } else if (m->loop_jump >= 0) {    /* SBx: go back to the loop start row */
      m->row = m->loop_jump;
      m->loop_jump = -1;
    } else {
      m->row++;
      if (m->row >= 64) { m->row = 0; m->order++; }
    }
    /* notes keep ringing across a pattern boundary (ST3 does not cut them).
       254 is a "skip this order" marker, not the end; only 255 ends. */
    while (m->order < 256 && m->orders[m->order] == 254) m->order++;
    if (m->order >= 256 || m->orders[m->order] >= 255) {
      m->ended = 1;
      m->stop = 1;      /* finish the current row's ticks, then stop */
    }
  }
  return 1;
}

/* Smooth peak limiter: below 28000 the sample passes unchanged, above it the
 * curve bends towards 30800 (-0.5 dBFS) instead of hard-clipping. */
static int32_t s3m_soft_limit(int32_t x) {
  const int32_t t = 28000, c = 30800, knee = c - t;
  int32_t a = x < 0 ? -x : x;
  if (a > t) {
    int32_t d = a - t;
    a = t + (knee * d) / (d + knee);
  }
  return x < 0 ? -a : a;
}

/* One 48 kHz frame of the software mixer: advances the sample positions and
 * returns the un-mastered stereo sample (s3m_volume is applied by the caller).
 * Shared by the software path and the HW analyzer, so both hear the same
 * voices. */
static void s3m_mix_frame(int32_t *out_l, int32_t *out_r) {
  s3m_module_t *m = &s3m_mod;
#if defined(S3M_TRACE) || defined(HOST)
  s3m_dbg_frames++;
#endif
  int32_t mix_l = 0, mix_r = 0;

  for (int ch = 0; ch < m->chn; ch++) {
    s3m_voice_t *v = &m->vox[ch];
    if (!v->active || v->smp < 0 || v->smp >= m->nsmp) continue;

    const s3m_sample_t *sm = &m->smp[v->smp];
    if (!sm->data || !sm->len) { v->active = 0; continue; }
    int looping = (sm->flags & 1) && sm->loop_len > 0 && !v->no_loop;
    uint32_t loop_lo = sm->loop_start;
    uint32_t stop = looping ? loop_lo + sm->loop_len : sm->len;
    if (looping && stop > sm->len) stop = sm->len;

    uint32_t pos_int = (uint32_t) (v->pos >> 32);
    if (pos_int >= stop) {
      if (looping) {
        /* The reference keeps the fractional part across the wrap
           (Fastmix.cpp:186: position += nLoopStart - nLength), so the loop
           period never jitters by a fraction of a sample. */
        uint64_t loop_len = (uint64_t) (stop - loop_lo) << 32;
        do { v->pos -= loop_len; } while ((uint32_t) (v->pos >> 32) >= stop);
        pos_int = (uint32_t) (v->pos >> 32);
      } else if (v->end_ramp == 0) {
        v->end_ramp = 64;               /* fade instead of cutting mid-wave */
        v->len_zero = 1;                /* one-shot end: ST3 nLength = 0 */
        pos_int = stop ? stop - 1 : 0;
      } else if (v->end_ramp <= 1) {
        v->active = 0;
        continue;
      } else {
        pos_int = stop ? stop - 1 : 0;
      }
    }

    /* Linear interpolation: nearest sampling at 8 bits crackled on high notes.
       Signed 16-bit samples are read as they are: their value already equals
       the (u8 - 128) << 8 domain of the 8-bit path. */
    uint32_t next = pos_int + 1;
    if (next >= stop) next = looping ? loop_lo : pos_int;
    int fr = (int) ((v->pos >> 24) & 0xFF);
    int32_t val;
    if (sm->is16) {
      const int16_t *p16 = (const int16_t *) (const void *) sm->data;
      int32_t a = p16[pos_int], b = p16[next];
      val = ((a * (256 - fr)) + (b * fr)) >> 8;
    } else {
      int s0 = (int) sm->data[pos_int] - 128;
      int s1 = (int) sm->data[next] - 128;
      val = (((s0 * (256 - fr)) + (s1 * fr)) >> 8) << 8;
    }

    if (v->mute_len) val = 0;   /* sample swap past the new end: silent */

    /* The volume used to jump at every tick (50 Hz), which buzzed; slide it per sample. */
    int vc = v->vol_cur, tgt = v->vol_out << 8;
    if (vc < 0) vc = 0;
    if (v->vol_ramp >= 0 && v->vol_ramp < 17) {
      vc = v->vol_ramp_start +
           (int) (((long long) (v->vol_ramp_tgt - v->vol_ramp_start) *
                   v->vol_ramp) / 17);
      v->vol_ramp++;
      if (v->vol_ramp >= 17) { vc = v->vol_ramp_tgt; v->vol_ramp = -1; }
    } else {
      vc += (tgt - vc) >> 4;
    }
    v->vol_cur = vc;
    int vol = (((vc >> 8) * m->gvol) >> 6);
    if (v->end_ramp) { vol = vol * v->end_ramp / 64; v->end_ramp--; }
    val = (val * vol) >> 8;

    int pan = v->pan < 0 ? 0 : (v->pan > 255 ? 255 : v->pan);
    int32_t l = (val * (256 - pan)) >> 8;
    int32_t r = (val * pan) >> 8;

#ifdef HOST
    if (s3m_solo_ch < 0 || ch == s3m_solo_ch) {
      mix_l += l;
      mix_r += r;
    }
#else
    mix_l += l;
    mix_r += r;
#endif

    v->pos += v->step;
  }

  /* gain calibrated against libopenmpt */
  mix_l = (mix_l * (int32_t) m->master_gain) >> 8;
  mix_r = (mix_r * (int32_t) m->master_gain) >> 8;
  mix_l = s3m_soft_limit(mix_l);
  mix_r = s3m_soft_limit(mix_r);
  *out_l = mix_l;
  *out_r = mix_r;
}

/* The channel VU bars: the current voice volume, published after every block. */
static void s3m_publish_vu(void) {
  memset(s3m_vu, 0, sizeof(s3m_vu));
  for (int ch = 0; ch < s3m_mod.chn; ch++) {
    if (s3m_mod.vox[ch].active && ch < FMT_CHANNELS) {
      int val = s3m_mod.vox[ch].vol_out;
      if (val > 255) val = 255;
      if (val > s3m_vu[ch]) s3m_vu[ch] = (uint8_t)val;
    }
  }
}

#if IT_HW_MIX
/* ------------------------------------------------------------------ hardware mixer (IT_HW_MIX)
 *
 * `make -C src/sw HW_MIX=1` (and a bitstream built with HW_MIXER=1) makes the
 * FPGA mix the S3M voices; the CPU only runs the sequencer. One voice per
 * channel, slot = channel (32 channels max). Every tracker tick:
 *   - advance the software positions by the frames the engine really accepted
 *     (MIX_FRAMES 0xFC; the FPGA advances its own 16.16 pos every frame),
 *   - run one sequencer tick (row decode, effects, volume),
 *   - build the 8 state words of every slot and commit only the changed ones,
 *   - schedule the next tick from R_US and the BPM (fractional, no drift).
 *
 * State word mapping (the same as it_fpga.c and xm_fpga.c):
 *   W0 pos 16.16 | W1 step 16.16 | W2 {gain_r,gain_l} Q7.8 |
 *   W3 {loop_end,loop_start} | W4 {len[15:0],active,loop} |
 *   W5 {ramp[5:0],delta_r[12:0],delta_l[12:0]} |
 *   W6 {target_l,target_r} Q7.8 | W7 base[23:0] in 16-bit words.
 *
 * Gains: the software path is
 *   val = ((s8 << 8) * (vol*gvol/64)) >> 8; l = (val*(256-pan))>>8;
 *   l = (l*292)>>8; l = (l*volume)>>6,
 * i.e. out = s8 * vol*gvol*lane*292*volume / 2^28, lane = 256-pan or pan.
 * The RTL computes out = (s16 * (W2>>7)) >> 8 = s8 * g16 / 256 for the
 * expanded s16 = s8 << 8, so g16 = vol*gvol*lane*292*volume / 2^20 and the
 * stored Q7.8 word is g16 >> 1 = ... / 2^21.
 *
 * S3M samples are unsigned 8-bit; the arena copies (u8 - 128) << 8, exactly
 * the value the software mixer reads. Signed 16-bit samples need no copy at
 * all: the SDRAM bytes are already the int16 words the RTL plays, so word 7
 * points at the sample itself. A module falls back to the old software
 * path as a whole unless every sample is mono, 8-bit with a forward loop (or
 * a one-shot) or a signed 16-bit one, and its arena fits in the SDRAM window.
 * Samples longer than 65535 frames are decimated by a power of two (box filter)
 * and the voice step is divided by the same factor, so the pitch and the tempo
 * stay the same; a 16-bit sample cannot be decimated in place (reason 1).
 *
 * Reason codes (s3m_hw_reason): 1 a 16-bit sample longer than 65535 frames,
 * 2 stereo, 3 a loop that would collapse, 4 address, 5 boundary, 6 no arena,
 * 7 channels, 8 no mixer window.
 */
#define S3M_HW_VOICES 32
#define S3M_HW_RAMP   63           /* ramp_len of word 5 is 6 bits */
#define S3M_HW_POLL   1024

static uint8_t  s3m_hw_reason;      /* why the song does not use the mixer */
static int      s3m_hw_ready;
static uint32_t s3m_hw_shadow[S3M_HW_VOICES][8];
static uint8_t  s3m_hw_have[S3M_HW_VOICES];
static uint8_t  s3m_hw_act[S3M_HW_VOICES];
static uint8_t  s3m_hw_seek[S3M_HW_VOICES];
static uint16_t s3m_hw_gl[S3M_HW_VOICES], s3m_hw_gr[S3M_HW_VOICES];  /* Q7.8 */
static uint32_t s3m_hw_next_us;
static uint32_t s3m_hw_frac16;      /* Q16 remainder of a tick length */
static uint32_t s3m_hw_frames;      /* nominal frames of the tick being played */
static uint32_t s3m_hw_frames_seen; /* MIX_FRAMES value already applied to pos */
static uint64_t s3m_hw_frac_us;
static int      s3m_hw_tick_open;
static int      s3m_hw_paused;      /* s3m_hw_pause() really muted the mixer */
static int      s3m_hw_batch;       /* 1 = HW MIX_BATCH (0x10C) jitter-free FIFO burst mode */
static int      s3m_hw_lost_done;   /* commit_lost already retried (sticky bit) */
static uint16_t s3m_hw_commits;

/* Let the engine finish the frame it is in (same rule as it_fpga.c). */
static int s3m_hw_wait_idle(void)
{
  for (int i = 0; i < 2000000; i++)
    if (!(MIX_STATUS & 1u)) return 1;
  return 0;
}

/* The RTL wipes word 4 of all 32 voices on the reset/disable scan. The scan
 * advances only in idle windows, so bound it by time (~5 ms), not by a fixed
 * poll count. */
static void s3m_hw_wait_clear(void)
{
  uint32_t t0 = R_US;
  while ((MIX_STATUS & 0x80u) && (uint32_t)(R_US - t0) < 5000u) { }
}

static void s3m_hw_commit_word(int voice, int word, uint32_t val)
{
  int guard = S3M_HW_POLL;
  MIX_IDX = (uint32_t)(voice * 8 + word);
  MIX_DATA = val;
  MIX_COMMIT = 1;
  while ((MIX_COMMIT & 1u) && --guard) { }
  if (guard) {
    s3m_hw_shadow[voice][word] = val;
    s3m_hw_have[voice] |= (uint8_t)(1u << word);
    s3m_hw_commits++;
  } else {
    s3m_hw_have[voice] = 0;         /* the mixer did not take it: resend */
  }
}

/* the sample address of a voice in SDRAM, in 16-bit samples (word 7, 24 bits) */
static uint32_t s3m_hw_base(const s3m_sample_t *sm)
{
  uintptr_t a = (uintptr_t)sm->hw_data;
  if (!a || a < SDRAM_BASE || a >= SDRAM_BASE + SDRAM_FILE_MAX) return 0;
  return (uint32_t)((a - SDRAM_BASE) >> 1) & 0xFFFFFFu;
}

static int s3m_hw_clamp13(int v)
{
  if (v > 4095) return 4095;
  if (v < -4096) return -4096;
  return v;
}

/* Q7.8 target gain of one lane, exactly the software formula scaled into the
 * RTL MAC (see the block comment): stored = vol*gvol*lane*292*volume / 2^21. */
static int s3m_hw_gain(int vol, int lane)
{
  uint64_t g;
  uint32_t gvol = (uint32_t)s3m_mod.gvol;
  uint32_t og = s3m_volume < 0 ? 0u : (uint32_t)s3m_volume;
  if (vol < 0) vol = 0; else if (vol > 64) vol = 64;
  if (lane < 0) lane = 0; else if (lane > 256) lane = 256;
  g = (uint64_t)(uint32_t)vol * gvol * (uint32_t)lane * s3m_mod.master_gain * og;
  g >>= 21;
  if (g > 0xFFFFu) g = 0xFFFFu;
  return (int)g;
}

/* desired 8 state words of one channel, exactly in the mixer's format */
static void s3m_hw_build(int i, uint32_t *w)
{
  s3m_module_t *m = &s3m_mod;
  s3m_voice_t *v = &m->vox[i];
  const s3m_sample_t *sm = (v->smp >= 0 && v->smp < m->nsmp) ? &m->smp[v->smp] : 0;
  int active = (i < m->chn) && v->active && !v->mute_len && sm && sm->hw_data && sm->len;
  int k = 0, loop = 0, ramp, rl = 0;
  uint32_t len = 0, ls = 0, le = 0, step = 0;
  int32_t tl, tr, cur_l, cur_r, dl = 0, dr = 0;

  if (sm) {
    k = sm->hw_shift;
    /* the arena holds ceil(len / 2^k) frames: the last one must stay playable */
    len = (sm->len + (k ? ((1u << k) - 1u) : 0u)) >> k;
    /* the arena copy has 1/2^k frames for the same duration: advance 1/2^k
       decimated frames per output frame to keep the pitch and the tempo */
    /* W1 is 16.16 of the (decimated) arena: 32.32 -> 16.16 -> /2^k */
    step = (uint32_t) ((v->step + (k ? (1ull << (16 + k - 1)) : 0ull)) >> (16 + k));
    ls = sm->loop_start >> k;
    if ((sm->flags & 1) && sm->loop_len && !v->no_loop)
      /* the loop period is rounded in decimated frames, not shifted twice */
      le = ls + ((sm->loop_len + (k ? (1u << (k - 1)) : 0u)) >> k);
    else
      le = len;
  }
  if (len > 0xFFFFu) len = 0xFFFFu;
  if (ls > len) ls = len;
  if (le > len) le = len;
  loop = sm && (sm->flags & 1) && sm->loop_len && le > ls && !v->no_loop;

  tl = s3m_hw_gain(v->vol_out, 256 - v->pan);
  tr = s3m_hw_gain(v->vol_out, v->pan);

  /* the current gain is the previous target: a 63-frame ramp completes inside
     one tick, so the mixer has already snapped to word 6 */
  cur_l = (s3m_hw_act[i] && !s3m_hw_seek[i]) ? (int32_t)s3m_hw_gl[i] : 0;
  cur_r = (s3m_hw_act[i] && !s3m_hw_seek[i]) ? (int32_t)s3m_hw_gr[i] : 0;

  ramp = S3M_HW_RAMP;
  if (s3m_hw_frames && ramp > (int)s3m_hw_frames) ramp = (int)s3m_hw_frames;
  if (ramp < 1) ramp = 1;
  if (tl != cur_l || tr != cur_r) {
    dl = s3m_hw_clamp13((tl - cur_l) / ramp);
    dr = s3m_hw_clamp13((tr - cur_r) / ramp);
    rl = ramp;
  }
  s3m_hw_gl[i] = (uint16_t)tl;
  s3m_hw_gr[i] = (uint16_t)tr;

  /* the FPGA owns the running position: send W0 only when the sequencer
     really moved it (a note or a position effect) */
  w[0] = s3m_hw_seek[i] ? (uint32_t) (v->pos >> (16 + k)) : s3m_hw_shadow[i][0];
  w[1] = step;
  w[2] = ((uint32_t)(cur_r & 0xFFFF) << 16) | (uint32_t)(cur_l & 0xFFFF);
  w[3] = (le << 16) | ls;
  w[4] = (len << 16) | (active ? 1u : 0u) | (loop ? 4u : 0u);
  w[5] = ((uint32_t)(rl & 0x3F) << 26) |
         ((uint32_t)(dr & 0x1FFF) << 13) | (uint32_t)(dl & 0x1FFF);
  w[6] = ((uint32_t)(tl & 0xFFFF) << 16) | (uint32_t)(tr & 0xFFFF);
  w[7] = sm ? s3m_hw_base(sm) : 0;
}

/* commit only the changed words; a new voice is written inactive-last, a dying
   voice is muted first, so no frame mixes two half-updated voices */
static void s3m_hw_commit_voice(int i, const uint32_t *w)
{
  int now = (w[4] & 1u) != 0;
  int have4 = (s3m_hw_have[i] >> 4) & 1;
  int need4 = !have4 || s3m_hw_shadow[i][4] != w[4];
  int k;

  if (!now) {
    if (need4) s3m_hw_commit_word(i, 4, w[4]);
    return;
  }
  if (s3m_hw_seek[i] && s3m_hw_act[i]) {
    s3m_hw_commit_word(i, 4, 0);
    need4 = 1;
  }
  for (k = 0; k < 8; k++) {
    if (k == 4) continue;
    if (!(s3m_hw_have[i] & (1u << k)) || s3m_hw_shadow[i][k] != w[k])
      s3m_hw_commit_word(i, k, w[k]);
  }
  if (need4) s3m_hw_commit_word(i, 4, w[4]);
}

static void s3m_hw_commit(void)
{
  uint32_t w[8];
  int total = 0, retry = 0, pass;
  if (!s3m_hw_batch) {
    MIX_CTRL = 5;
    s3m_hw_wait_idle();
  }
  for (pass = 0; pass < 2; pass++) {
    s3m_hw_commits = 0;
    for (int i = 0; i < S3M_HW_VOICES; i++) {
      s3m_hw_build(i, w);
      s3m_hw_commit_voice(i, w);
      s3m_hw_act[i] = (uint8_t)(w[4] & 1u);
    }
    total += s3m_hw_commits;
    if (!(MIX_STATUS & 8u)) break;
    if (retry || s3m_hw_lost_done) break;
    retry = 1;
    s3m_hw_lost_done = 1;
    for (int i = 0; i < S3M_HW_VOICES; i++) { s3m_hw_have[i] = 0; s3m_hw_seek[i] = 1; }
  }
  if (!s3m_hw_batch) MIX_CTRL = 1;
  s3m_hw_commits = (uint16_t)(total > 0xFFFF ? 0xFFFF : total);
}

/* advance the software position by the frames the FPGA just played */
static void s3m_hw_advance(int frames)
{
  s3m_module_t *m = &s3m_mod;
  for (int c = 0; c < m->chn && c < S3M_HW_VOICES; c++) {
    s3m_voice_t *v = &m->vox[c];
    const s3m_sample_t *sm;
    uint64_t p;
    uint32_t idx, end, llen_w = 0, loop_w = 0;
    int k;

    if (v->smp < 0 || v->smp >= m->nsmp) continue;
    sm = &m->smp[v->smp];
    if (!v->active || !sm->hw_data || !sm->len) continue;

    p = v->pos + v->step * (uint64_t)frames;
    idx = (uint32_t)(p >> 32);
    k = sm->hw_shift;
    end = sm->len;
    if ((sm->flags & 1) && sm->loop_len && !v->no_loop) {
      /* the RTL wraps at the decimated loop start/end; mirror that */
      uint32_t half = k ? (1u << (k - 1)) : 0u;
      uint32_t ls = sm->loop_start >> k;
      uint32_t ll = (sm->loop_len + half) >> k;
      uint32_t le = ls + ll;
      end = le << k;
      if (end > sm->len) end = sm->len;
      llen_w = ll << k;
      loop_w = ls << k;
    }
    if (idx >= end) {
      if (!llen_w) {
        v->active = 0;                 /* the FPGA reports done itself */
      } else {
        uint32_t over = idx - end;
        if (over >= llen_w) over %= llen_w;
        p = ((uint64_t)(loop_w + over) << 32) | (p & 0xFFFFFFFFu);
        v->pos = p;
      }
    } else {
      v->pos = p;
    }
  }
}

/* one tick length in Q16 frames at 48 kHz: 120000 / BPM */
static uint32_t s3m_hw_tick_q(void)
{
  uint32_t bpm = s3m_mod.bpm ? (uint32_t)s3m_mod.bpm : 125u;
  return (uint32_t)(((uint64_t)120000u << 16) / bpm);
}

/* Frames the engine played since the last tick (0xFC).  The mixer runs on its
 * own; every frame it played must reach the position model, or the model stays
 * behind and the next note's seek makes the mixer jump back (an audible
 * repeat).  A CPU stall makes the sequencer late, not the positions. */
static uint32_t s3m_hw_played(void)
{
  uint32_t delta = MIX_FRAMES - s3m_hw_frames_seen;
  s3m_hw_frames_seen += delta;
  return delta;
}

/* close the previous tick, run the sequencer, commit, schedule the next one */
static void s3m_hw_tick(void)
{
  uint64_t ppos[S3M_HW_VOICES];   /* 32.32, like s3m_voice_t.pos */
  s3m_module_t *m = &s3m_mod;
  int i, frames;

  if (s3m_hw_tick_open) {
    if (s3m_hw_batch) {
      s3m_hw_advance((int)s3m_hw_frames);
      s3m_hw_frames_seen = MIX_FRAMES;
    } else {
      s3m_hw_advance((int) s3m_hw_played());
    }
  }

  for (i = 0; i < S3M_HW_VOICES; i++) ppos[i] = m->vox[i].pos;
  s3m_seq_tick();

  for (i = 0; i < S3M_HW_VOICES; i++) {
    s3m_voice_t *v = &m->vox[i];
    const s3m_sample_t *sm = (v->smp >= 0 && v->smp < m->nsmp) ? &m->smp[v->smp] : 0;
    int act = (i < m->chn) && v->active && sm && sm->hw_data && sm->len;
    s3m_hw_seek[i] = (v->pos != ppos[i]) || (act && !s3m_hw_act[i]);
    if (s3m_hw_seek[i]) s3m_hw_have[i] = 0;   /* a seek resends every word */
  }

  s3m_hw_frac16 += s3m_hw_tick_q();
  frames = (int)(s3m_hw_frac16 >> 16);
  s3m_hw_frac16 &= 0xFFFFu;
  if (frames < 1) frames = 1;
  s3m_hw_frames = (uint32_t)frames;
  s3m_hw_tick_open = 1;

  if (s3m_active) {
    s3m_hw_commit();
    if (s3m_hw_batch) MIX_BATCH = (uint32_t)(frames & 0xFFFF);
  }

  s3m_hw_frac_us += (uint64_t)frames * 1000000u;
  s3m_hw_next_us += (uint32_t)(s3m_hw_frac_us / 48000u);
  s3m_hw_frac_us %= 48000u;
}

static void s3m_hw_service(void)
{
  if (s3m_hw_batch) {
    int guard = 0;
    while (!(MIX_BATCH & 0x1FFFFu) && audio_free() >= 4096 && guard++ < 4) {
      s3m_hw_tick();
      if (!s3m_active) break;
    }
    return;
  }
  uint32_t now = R_US;
  int guard = 0;

  if (R_IRQ_STAT & 1u) R_IRQ_STAT = 1;   /* the 0xB4 tick hint, polled */
  while ((int32_t)(now - s3m_hw_next_us) >= 0 && guard++ < 2) {
    s3m_hw_tick();
    if (!s3m_active) break;
  }
}

/* probe: does this bitstream have the mixer window? */
static int s3m_hw_probe(void)
{
  int ok;
  if (!audio_hw_mixer_enabled()) return 0;
  s3m_hw_wait_clear();
  MIX_CTRL = 1;
  ok = (MIX_CTRL & 1u) != 0;
  MIX_CTRL = 0;
  s3m_hw_wait_clear();
  return ok;
}

/* reset, wipe the voice table from the driver side, enable, arm the tick IRQ */
static void s3m_hw_setup(void)
{
  int v, cleared;
  MIX_CTRL = 2;
  {
    uint32_t t0 = R_US;
    while ((uint32_t)(R_US - t0) < 1000u) { }
  }
  MIX_CTRL = 0;
  s3m_hw_wait_clear();
  cleared = !(MIX_STATUS & 0x80u);
  MIX_ENGINE = 1;                        /* clear frames/dropped/sticky bits */
  {
    uint32_t t0 = R_CYCLES;
    while ((uint32_t)(R_CYCLES - t0) < 8u) { }   /* let eng_clr reach the core */
  }
  s3m_hw_frames_seen = MIX_FRAMES;
  s3m_hw_paused = 0;
  s3m_hw_lost_done = 0;
  for (v = 0; v < S3M_HW_VOICES; v++) {
    /* If the reset scan finished, W4=0 is already in every voice: mark it as
       known, so the first commit does not send 32 redundant W4 words. */
    s3m_hw_have[v] = (uint8_t)(cleared ? (1u << 4) : 0u);
    s3m_hw_act[v] = 0;
    s3m_hw_seek[v] = 0;
    s3m_hw_gl[v] = s3m_hw_gr[v] = 0;
    for (int k = 0; k < 8; k++) s3m_hw_shadow[v][k] = 0;
  }
  s3m_hw_ready = 1;
  s3m_hw_batch = (MIX_BATCH & 0x80000000u) != 0;
  MIX_CTRL = 1;
  if (s3m_hw_batch) MIX_BATCH = 0;
  R_IRQ_STAT = 1;
  R_IRQ_CTRL = (960u << 8) | 1u;         /* 48 kHz / 960 = the 50 Hz hint */
}

static void s3m_hw_stop(void)
{
  if (!s3m_hw_ready) return;
  s3m_hw_ready = 0;
  s3m_hw_paused = 0;
  s3m_hw_frames_seen = 0;
  if (s3m_hw_batch) {
    MIX_BATCH = 0;
    s3m_hw_wait_idle();
  }
  MIX_CTRL = 0;
  R_IRQ_CTRL = 0;
  R_IRQ_STAT = 1;
}

static void s3m_hw_pause(int on)
{
  if (!s3m_hw || !s3m_hw_ready) return;
  if (on) {
    if (s3m_hw_paused) return;
    s3m_hw_paused = 1;
    if (s3m_hw_batch) MIX_BATCH = 0;
    MIX_CTRL = 1;
    s3m_hw_wait_idle();
    MIX_CTRL = 0;
    s3m_hw_advance((int) (MIX_FRAMES - s3m_hw_frames_seen));
    s3m_hw_frames_seen = MIX_FRAMES;
    s3m_hw_tick_open = 0;
  } else {
    if (!s3m_hw_paused) return;
    s3m_hw_paused = 0;
    MIX_CTRL = 2;
    {
      uint32_t t0 = R_US;
      while ((uint32_t)(R_US - t0) < 1000u) { }
    }
    MIX_CTRL = 0;
    s3m_hw_wait_clear();
    {
      int cleared = !(MIX_STATUS & 0x80u);
      s3m_hw_frames_seen = 0;
      s3m_hw_lost_done = 0;
      for (int v = 0; v < S3M_HW_VOICES; v++) {
        s3m_hw_have[v] = (uint8_t)(cleared ? (1u << 4) : 0u);
        s3m_hw_act[v] = 0;
        s3m_hw_seek[v] = 1;
        s3m_hw_gl[v] = s3m_hw_gr[v] = 0;
        for (int k = 0; k < 8; k++) s3m_hw_shadow[v][k] = 0;
      }
    }
    s3m_hw_tick_open = 0;
    s3m_hw_frac16 = 0;
    s3m_hw_frac_us = 0;
    s3m_hw_next_us = R_US;
    MIX_CTRL = 1;
    if (s3m_hw_batch) MIX_BATCH = 0;
    s3m_hw_commit();
    s3m_hw_frames_seen = MIX_FRAMES;
  }
}

/* The whole S3M file lives in the SDRAM and so do its samples. All-or-nothing:
 * on a single incompatible sample the module keeps the software path and the
 * reason is left in s3m_hw_reason. Expanded copies (and decimated ones) go into
 * the free window after the sample data. */
static int s3m_hw_compat_expand(void)
{
  s3m_module_t *m = &s3m_mod;
  uintptr_t top, cur;
  uintptr_t arena_end = SDRAM_BASE + SDRAM_FILE_MAX;
  uint32_t need = 0;
  int s, j;

  s3m_hw_reason = 0;
  if (!s3m_file || s3m_file != (const uint8_t *)SDRAM_BASE || !s3m_file_size) {
    s3m_hw_reason = 4;
    return 0;
  }
  if (m->chn > S3M_HW_VOICES) { s3m_hw_reason = 7; return 0; }

  /* the arena starts after the file and after every sample copy the loader
     made; find the top of the sample data first */
  top = SDRAM_BASE + ((s3m_file_size + 15u) & ~15u);
  for (s = 0; s < m->nsmp && s < 99; s++) {
    s3m_sample_t *sm = &m->smp[s];
    uintptr_t a;
    uint32_t nlen, bytes;
    int k = 0;
    if (!sm->data || !sm->len) continue;
    if (sm->flags & 2) { s3m_hw_reason = 2; return 0; }   /* stereo */
    bytes = sm->is16 ? (sm->len * 2u) : sm->len;
    if (sm->is16) {
      /* signed 16-bit PCM is already the int16 stream the RTL plays; it cannot
         be decimated in place, so a sample over the 16-bit length field falls
         back to the software mixer */
      if (sm->len > 0xFFFFu) { s3m_hw_reason = 1; return 0; }
    }
    /* the state words hold a 16-bit length: decimate only the long samples by
       a power of two and scale the voice step, so the pitch stays the same */
    while (((sm->len + ((1u << k) - 1u)) >> k) > 0xFFFFu) k++;
    nlen = (sm->len + ((1u << k) - 1u)) >> k;
    if ((sm->flags & 1) && sm->loop_len) {
      uint32_t ll = (sm->loop_len + (k ? (1u << (k - 1)) : 0u)) >> k;
      uint32_t ls = sm->loop_start >> k;
      if (k && ll < 2) { s3m_hw_reason = 3; return 0; }   /* the loop would collapse */
      if (ls + ll > nlen) { s3m_hw_reason = 3; return 0; }
    }
    a = (uintptr_t)sm->data;
    if (a < SDRAM_BASE || a + bytes > arena_end) {
      s3m_hw_reason = 4;
      return 0;
    }
    if (a + bytes > top) top = a + bytes;
    sm->hw_shift = (uint8_t)k;
    if (sm->is16) {
      if ((a & 1u) != 0) { s3m_hw_reason = 4; return 0; }  /* word alignment */
      sm->hw_data = (const int16_t *) (const void *) sm->data;
    } else {
      need += (nlen * 2u + 7u) & ~7u;
    }
  }

  top = (top + 7u) & ~7u;
  if (need > arena_end - top) { s3m_hw_reason = 6; return 0; }
  /* the 24-bit sample address space cannot represent base+len at the very top
     (it would wrap to 0, i.e. "no limit"): keep one word of headroom */
  if (need && top + need >= arena_end) { s3m_hw_reason = 5; return 0; }

  cur = top;
  for (s = 0; s < m->nsmp && s < 99; s++) {
    s3m_sample_t *sm = &m->smp[s];
    int16_t *dst;
    uint32_t nlen;
    int k;
    if (!sm->data || !sm->len || sm->is16) continue;   /* 16-bit: no copy */
    k = sm->hw_shift;
    nlen = (sm->len + ((1u << k) - 1u)) >> k;
    if (!nlen) nlen = 1;
    cur = (cur + 7u) & ~7u;
    dst = (int16_t *)(uintptr_t)cur;
    if (!k) {
      for (j = 0; j < (int)sm->len; j++)
        dst[j] = (int16_t)(((int)sm->data[j] - 128) << 8);
    } else {
      /* box average of 1 << k source frames: cheap anti-aliasing, and the
         step is scaled by the same factor */
      uint32_t w = 1u << k;
      for (j = 0; j < (int)nlen; j++) {
        uint32_t base = (uint32_t)j * w, t;
        int sum = 0;
        for (t = 0; t < w; t++) {
          uint32_t idx = base + t;
          sum += (int)sm->data[idx < sm->len ? idx : sm->len - 1u] - 128;
        }
        {
          int half = (int)w / 2;
          int avg = (sum >= 0) ? (sum + half) / (int)w : (sum - half) / (int)w;
          dst[j] = (int16_t)(avg << 8);
        }
      }
    }
    sm->hw_data = dst;
    cur += nlen * 2u;
  }
  return 1;
}

#endif /* IT_HW_MIX */

/* The ST3.2 default pan table lives in the header only when the "pantable"
 * byte is 0xFC; a channel byte with bit 0x20 carries a pan position there,
 * otherwise the channel is centred. ST3 3.0x modules have no table at all: the
 * mixer's master-volume byte says whether the module is stereo, and then
 * channel bit 3 picks the side (the classic ST3 left/right split). */
static void s3m_init_panning(const uint8_t *buf, uint32_t size, s3m_module_t *m) {
  uint8_t dp = read8(buf, 0x35, size);
  uint8_t mv = read8(buf, 0x33, size);
  int stereo = (mv & 0x90) != 0;
  for (int i = 0; i < 32; i++) {
    uint8_t cp = read8(buf, 0x40 + i, size);
    int pan;
    if (dp == 0xFC) pan = (cp & 0x20) ? (cp & 0x0F) * 17 : 0x80;
    else pan = stereo ? ((cp & 0x08) ? 204 : 51) : 0x80;
    if (cp == 0xFF) pan = 0x80;
    m->panning[i] = pan;
  }
}

int s3m_fpga_start(const play_src_t *src, uint32_t size, play_progress_t progress) {
  s3m_release();
  if (!src || !size) { s3m_error("empty S3M"); return -1; }
  if (size > SDRAM_FILE_MAX) { s3m_error("S3M over 32 MB"); return -1; }
  
  uint8_t *buf;
  if (src->f) {
    uint32_t t0 = R_US;
    while (!(R_SDRAM & 1)) {
      if ((uint32_t)(R_US - t0) > 200000u) { s3m_error("SDRAM not ready"); return -1; }
    }
    buf = (uint8_t *) SDRAM_BASE;
    uint32_t off = 0;
    while (off < size) {
      uint32_t n = size - off;
      if (n > 4096) n = 4096;
      UINT got = 0;
      if (src_read((play_src_t *) src, off, buf + off, n, &got) != 0 || got == 0) {
        s3m_error("read error"); return -1;
      }
      off += got;
      if (progress && ((off >> 15) != ((off - got) >> 15) || off == size)) progress(off, size);
    }
  } else {
    buf = (uint8_t *) src->mem;
  }
  s3m_file = buf;
  s3m_file_size = size;
  
  if (size < 0x60) { s3m_error("S3M too small"); return -1; }
  if (memcmp(buf + 0x2c, "SCRM", 4)) { s3m_error("S3M invalid header"); return -1; }
  
  memcpy(s3m_mod.title, buf, 28);
  s3m_mod.title[28] = 0;
  
  uint16_t ordnum = read16le(buf, 0x20, size);
  uint16_t insnum = read16le(buf, 0x22, size);
  uint16_t patnum = read16le(buf, 0x24, size);
  
  if (ordnum > 256 || insnum > 99 || patnum > 99) {
    s3m_error("S3M limits exceeded");
    return -1;
  }
  
  s3m_mod.nins = insnum;
  s3m_mod.npat = patnum;
  s3m_mod.nsmp = insnum;
  
  for (int i = 0; i < ordnum; i++) s3m_mod.orders[i] = read8(buf, 0x60 + i, size);
  for (int i = ordnum; i < 256; i++) s3m_mod.orders[i] = 255;
  
  uint32_t ioff = 0x60 + ordnum;
  for (int i = 0; i < insnum; i++) {
    s3m_mod.ins_off[i] = read16le(buf, ioff + i*2, size);
  }
  
  uint32_t poff = ioff + insnum * 2;
  for (int i = 0; i < patnum; i++) {
    s3m_mod.pat_off[i] = read16le(buf, poff + i*2, size);
  }
  
  s3m_mod.chn = 0;
  
  /* The samples must not live in a small static buffer: a normal module has
     more than 32 KB of them. When the file itself is in the SDRAM (always on
     the device), the samples go into the free window right after it. */
  uint8_t *pcm_base;
  uint32_t pcm_size;
  {
    uint32_t used = (size + 15u) & ~15u;
    if (buf == (const uint8_t *) SDRAM_BASE && SDRAM_FILE_MAX > used) {
      pcm_base = (uint8_t *) SDRAM_BASE + used;
      pcm_size = SDRAM_FILE_MAX - used;
    } else {
      pcm_base = s3m_meta;
      pcm_size = S3M_META_BYTES;
    }
  }
  
  if (s3m_load_samples(buf, size, &s3m_mod, pcm_base, pcm_size,
                       (int) read8(buf, 0x2a, size)) < 0) return -1;
  if (s3m_load_patterns(buf, size, &s3m_mod) < 0) return -1;
  
  s3m_mod.gvol = read8(buf, 0x30, size) & 0x7f;
  s3m_mod.master_gain = s3m_master_gain(read8(buf, 0x33, size));
  s3m_mod.speed = read8(buf, 0x31, size);
  if (s3m_mod.speed < 1) s3m_mod.speed = 6;
  s3m_mod.bpm = read8(buf, 0x32, size);
  if (s3m_mod.bpm < 32) s3m_mod.bpm = 125;
  /* ST3 3.00 (and the "old effects" header bit) slides the volume on tick 0 */
  {
    uint16_t cwt = read16le(buf, 0x28, size);
    uint16_t flags = read16le(buf, 0x26, size);
    s3m_mod.old_slides = (cwt == 0x1300) || (flags & 0x40);
  }
  
  s3m_init_panning(buf, size, &s3m_mod);
  
  s3m_mod.pos_jump = -1;
  s3m_mod.pat_break = 0;
  s3m_mod.break_row = 0;
  s3m_mod.pat_delay = 0;
  s3m_mod.delay_hold = 0;
  s3m_mod.stop = 0;
  s3m_mod.ended = 0;
  memset(s3m_mod.ord_used, 0, sizeof(s3m_mod.ord_used));
  s3m_mod.loop_row = -1;
  s3m_mod.loop_count = 0;
  s3m_mod.loop_jump = -1;
  s3m_mod.order = 0;
  s3m_mod.row = 0;
  s3m_mod.tick = s3m_mod.speed > 0 ? s3m_mod.speed - 1 : 0;
  s3m_mod.tleft = s3m_mod.spt = 0;
  
  s3m_mod.sample_acc = 0;
  s3m_mod.samples_per_tick = 120000 / s3m_mod.bpm;
#ifdef HOST
  /* Host A/B only: the player starts one tick late (the FPGA path needs it),
     which shifts every comparison by ~19 ms.  With S3M_NO_START_DELAY the
     first tick runs on the first rendered frame. */
  if (getenv("S3M_NO_START_DELAY")) s3m_mod.sample_acc = s3m_mod.samples_per_tick;
#endif
#ifdef S3M_TRACE
  s3m_dbg_frames = 0;
#endif

#if IT_HW_MIX
  /* Decide before the first tick: expanded sample copies must exist before
     any voice state word is built. */
  s3m_hw = 0;
  if (s3m_hw_probe()) {
    if (s3m_hw_compat_expand()) s3m_hw = 1;
  } else {
    s3m_hw_reason = audio_hw_mixer_enabled() ? 8 : 0;
  }
#endif
  
  for (int i = 0; i < 32; i++) {
    s3m_mod.vox[i].active = 0;
    s3m_mod.vox[i].smp = -1;
    s3m_mod.vox[i].vol = 64;
    s3m_mod.vox[i].vol_out = 64;
    s3m_mod.vox[i].chan_vol = 64;
    s3m_mod.vox[i].pan = s3m_mod.panning[i];
    s3m_mod.vox[i].cut_tick = -1;
    s3m_mod.vox[i].note_delay = -1;
    s3m_mod.vox[i].finetune = 8;
    s3m_mod.vox[i].glissando = 0;
    s3m_mod.vox[i].vib_wave = s3m_mod.vox[i].trm_wave = 0;
    s3m_mod.vox[i].vib_noreset = s3m_mod.vox[i].trm_noreset = 0;
    s3m_mod.vox[i].trm_fine = 0;
    s3m_mod.vox[i].eff_mem = 0;
    s3m_mod.vox[i].prev_offset = 0;
    s3m_mod.vox[i].inc_zero = 0;
    s3m_mod.vox[i].mute_len = 0;
    s3m_mod.vox[i].vol_ramp = -1;
  }
  
  s3m_mod.active = 1;
  s3m_mod.ended = 0;
  s3m_mod.paused = 0;
  s3m_error("");
  
  s3m_active = 1;
  s3m_ended = 0;
  
#if IT_HW_MIX
  if (s3m_hw) {
    uint32_t q = s3m_hw_tick_q();
    s3m_hw_setup();
    s3m_hw_next_us = R_US;
    s3m_hw_frac_us = 0;
    s3m_hw_frac16 = q & 0xFFFFu;
    s3m_hw_frames = q >> 16;
    if (!s3m_hw_frames) s3m_hw_frames = 1;
    s3m_hw_tick_open = 1;
    for (int i = 0; i < S3M_HW_VOICES; i++) s3m_hw_seek[i] = 1;
    s3m_hw_commit();               /* the initial (silent) voice state */
    s3m_hw_frames_seen = MIX_FRAMES;  /* frames before the commit were silence */
    if (s3m_hw_batch) MIX_BATCH = (uint32_t)(s3m_hw_frames & 0xFFFFu);
    /* row 0 is decoded by the first sequencer tick, one tick period away,
       exactly as in the software path (which starts with tick = speed - 1) */
    s3m_hw_frac_us = (uint64_t)s3m_hw_frames * 1000000u;
    s3m_hw_next_us = R_US + (uint32_t)(s3m_hw_frac_us / 48000u);
    s3m_hw_frac_us %= 48000u;
  } else {
    fm_reset();
    fm_set_max_mixed(32);
  }
#else
  fm_reset();
  fm_set_max_mixed(32);
#endif
  
  return 0;
}

void s3m_fpga_service(void) {
#if IT_HW_MIX
  if (s3m_hw) {
    /* the FPGA mixes: only the sequencer tick and the MMIO commit run here */
    if (!s3m_paused) s3m_hw_service();
    if (!s3m_active) s3m_hw_stop();
    s3m_publish_vu();
    return;
  }
#endif
  if (!s3m_active || s3m_paused) return;

  int free = audio_free();
  if (free <= 0) return;
  int n = free > S3M_OUT_CHUNK ? S3M_OUT_CHUNK : free;

  int out_count = 0;

  for (int sample = 0; sample < n; sample++) {
    s3m_module_t *m = &s3m_mod;

    // Tick management with accumulator
    m->sample_acc++;
    if (m->sample_acc >= m->samples_per_tick) {
      m->sample_acc = 0;
      if (!s3m_seq_tick()) return;
    }

    int32_t mix_l, mix_r;
    s3m_mix_frame(&mix_l, &mix_r);
    s3m_out[2 * out_count] = (int16_t) mix_l;
    s3m_out[2 * out_count + 1] = (int16_t) mix_r;
    out_count++;
  }

  for (int i = 0; i < out_count; i++) {
    int32_t l = s3m_out[2 * i];
    int32_t r = s3m_out[2 * i + 1];
    int32_t v = s3m_volume;

    l = (l * v) >> 6;
    r = (r * v) >> 6;

    int32_t al = l < 0 ? -l : l;
    int32_t ar = r < 0 ? -r : r;
    if (al > s3m_peak_l) s3m_peak_l = al;
    if (ar > s3m_peak_r) s3m_peak_r = ar;
    s3m_last_l = l;
    s3m_last_r = r;

    mixer_write((int16_t)l, (int16_t)r);   /* also feed the spectrum analyzer */
  }

  s3m_publish_vu();
}

int s3m_fpga_active(void) { return s3m_active; }
int s3m_fpga_hw_active(void) {
#if IT_HW_MIX
  return s3m_active && s3m_hw;
#else
  return 0;
#endif
}
int s3m_fpga_finished(void) { return s3m_ended; }

void s3m_fpga_stop(void) {
  s3m_release();
}

static char *put_u(char *p, uint32_t v) {
  char t[10];
  int n = 0;
  if (!v) { *p++ = '0'; return p; }
  while (v) { t[n++] = (char) ('0' + v % 10); v /= 10; }
  while (n) *p++ = t[--n];
  return p;
}

const char *s3m_fpga_debug(void) {
  char *q = s3m_dbg;
  *q = 0;
  if (!s3m_active) return s3m_dbg;
#if IT_HW_MIX
  if (s3m_hw) {
    uint32_t st = MIX_STATUS;
    *q++ = 'H'; *q++ = ' '; *q++ = 'h'; q = put_u(q, s3m_hw_commits);
    *q++ = ' '; *q++ = 'd'; q = put_u(q, (st >> 8) & 0xFFFFu);
    if (st & 0x78u) { *q++ = ' '; *q++ = 't'; q = put_u(q, (st >> 3) & 0xFu); }
  } else if (s3m_hw_reason) {
    *q++ = 'r'; q = put_u(q, s3m_hw_reason);
  }
#else
  *q++ = 's'; *q++ = 'w';
#endif
  *q = 0;
  return s3m_dbg;
}

const char *s3m_fpga_error(void) { return s3m_err; }
const char *s3m_fpga_title(void) { return s3m_mod.title; }

int s3m_fpga_position(uint32_t *cur, uint32_t *total) {
  if (!s3m_active && !s3m_ended) return 0;
  int slen = 0;
  while (slen < 256 && s3m_mod.orders[slen] != 255) slen++;
  if (slen < 1) slen = 1;
  if (cur) *cur = (uint32_t)(s3m_mod.order * 64 + s3m_mod.row);
  if (total) *total = (uint32_t)(slen * 64);
  return 1;
}

void s3m_fpga_info(fmt_info_t *o) {
  o->channels = s3m_mod.chn;
  o->samples = s3m_mod.nsmp;
  o->order = s3m_mod.order;
  o->pattern = s3m_mod.orders[s3m_mod.order];
  o->row = s3m_mod.row;
  int slen = 0;
  while (slen < 256 && s3m_mod.orders[slen] != 255) slen++;
  o->song_len = slen > 0 ? slen : 1;
  o->speed = s3m_mod.speed;
  o->bpm = s3m_mod.bpm;
  o->size = s3m_file_size;
}

void s3m_fpga_audio(fmt_audio_t *o) {
  info_channel_reset();
  for (int i = 0; i < FMT_CHANNELS; i++) info_channel(i, s3m_vu[i]);
  o->level_l = s3m_last_l;
  o->level_r = s3m_last_r;
  o->peak_l = s3m_peak_l;
  o->peak_r = s3m_peak_r;
  o->volume = s3m_volume;
  o->paused = s3m_paused;
  for (int i = 0; i < FMT_CHANNELS; i++) o->vu[i] = s3m_vu[i];
  s3m_peak_l = s3m_peak_r = 0;
  analysis_bands(o->bands, FMT_BANDS);
}

int s3m_fpga_get_volume(void) { return s3m_volume; }

int s3m_fpga_set_volume(int v) {
  if (v < 0) v = 0;
  if (v > 128) v = 128;
  s3m_volume = v;
  return v;
}

int s3m_fpga_pause(int on) {
  if (on < 0) s3m_paused = !s3m_paused;
  else s3m_paused = on ? 1 : 0;
#if IT_HW_MIX
  /* the FPGA keeps playing otherwise; a resume resends the whole state */
  if (s3m_hw) s3m_hw_pause(s3m_paused);
#endif
  return s3m_paused;
}

int s3m_fpga_pattern_dump(fmt_pat_cell_t *dst, int max_rows, int ch_off, int max_ch) {
  if (!s3m_active || s3m_mod.order < 0 || s3m_mod.order >= 256) return 0;
  uint8_t ord_idx = (uint8_t)s3m_mod.orders[s3m_mod.order];
  if (ord_idx >= s3m_mod.npat || !s3m_mod.pat[ord_idx].data) return 0;
  int rows = 64 < max_rows ? 64 : max_rows;
  memset(dst, 0, (size_t)rows * (size_t)max_ch * sizeof(fmt_pat_cell_t));
  const uint8_t *d = s3m_mod.pat[ord_idx].data;
  uint32_t plen = s3m_mod.pat[ord_idx].len;
  uint32_t pos = 0;
  int r = 0;
  while (pos < plen && r < rows) {
    uint8_t what = d[pos++];
    if (what == 0) { r++; continue; }
    int ch = what & 0x1F;
    uint8_t note = 0, ins = 0, vol = 0, cmd = 0, info = 0;
    int has_ni = 0, has_v = 0, has_c = 0;
    if (what & 0x20) { if (pos + 2 <= plen) { note = d[pos]; ins = d[pos + 1]; has_ni = 1; } pos += 2; }
    if (what & 0x40) { if (pos + 1 <= plen) { vol = d[pos]; has_v = 1; } pos += 1; }
    if (what & 0x80) { if (pos + 2 <= plen) { cmd = d[pos]; info = d[pos + 1]; has_c = 1; } pos += 2; }
    if (ch >= ch_off && ch < ch_off + max_ch) {
      fmt_pat_cell_t *o = &dst[r * max_ch + (ch - ch_off)];
      if (has_ni) {
        if (note == 254) o->note = 254;
        else if (note < 254) {
          int n = ((note >> 4) & 15) * 12 + (note & 15) + 1;
          if (n >= 1 && n <= 120) o->note = (uint8_t)n;
        }
        o->ins = ins;
      }
      if (has_v && vol <= 64) o->vol = (uint8_t)(vol + 1);
      if (has_c && cmd >= 1 && cmd <= 26) {
        o->eff = (uint8_t)('A' + cmd - 1);
        o->par = info;
      }
    }
  }
  return rows;
}

static int s3m_copy_name(const uint8_t *src, int max_src, char *dst, int cap) {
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

int s3m_fpga_inst_name(int idx1, char *dst, int cap) {
  if (!s3m_active || !s3m_mod.mod || idx1 < 1 || idx1 > s3m_mod.nsmp || cap <= 0) return 0;
  uint32_t hoff = s3m_mod.ins_off[idx1 - 1] * 16u;
  if (!hoff || hoff + 0x4Cu > s3m_file_size) { dst[0] = 0; return 0; }
  int len = s3m_copy_name(s3m_mod.mod + hoff + 0x30u, 28, dst, cap);
  if (len == 0) len = s3m_copy_name(s3m_mod.mod + hoff + 1u, 12, dst, cap);
  return len;
}

static uint8_t s3m_fx_kind(uint8_t eff, uint8_t par) {
  switch (eff) {
    case 1:  return FMT_FX_SPEED;      // A
    case 2:  case 3: return FMT_FX_JUMP; // B, C
    case 4:  // D: volslide
      if ((par & 0x0F) == 0x0F && (par >> 4)) return FMT_FX_FVOLSL_UP;
      if ((par & 0xF0) == 0xF0 && (par & 0x0F)) return FMT_FX_FVOLSL_DN;
      return (par & 0xF0) ? FMT_FX_VOLSL_UP : (par ? FMT_FX_VOLSL_DN : FMT_FX_NONE);
    case 5:  // E: porta down
      if ((par & 0xF0) >= 0xE0) return FMT_FX_FPORTA_DN;
      return FMT_FX_PORTA_DN;
    case 6:  // F: porta up
      if ((par & 0xF0) >= 0xE0) return FMT_FX_FPORTA_UP;
      return FMT_FX_PORTA_UP;
    case 7:  return FMT_FX_PORTA_NOTE; // G
    case 8:  return FMT_FX_VIBRATO;    // H
    case 9:  return FMT_FX_TREMOR;     // I
    case 10: return par ? FMT_FX_ARPEGGIO : FMT_FX_NONE; // J
    case 11: return FMT_FX_VIB_VOL;    // K
    case 12: return FMT_FX_PORTA_VOL;  // L
    case 15: return FMT_FX_OFFSET;     // O
    case 16: return FMT_FX_PANSLIDE;   // P
    case 17: return FMT_FX_RETRIG;     // Q
    case 18: return FMT_FX_TREMOLO;    // R
    case 19: // Sxy
      switch (par >> 4) {
        case 0x8: return FMT_FX_PAN;
        case 0xC: return FMT_FX_CUT;
        case 0xD: return FMT_FX_DELAY;
        default:  return FMT_FX_NONE;
      }
    case 20: return FMT_FX_SPEED;      // T
    case 21: return FMT_FX_VIBRATO;    // U (fine vibrato)
    case 24: return FMT_FX_PAN;        // X
    default: return FMT_FX_NONE;
  }
}

int s3m_fpga_chan_state(fmt_chan_state_t *out, int max_ch) {
  if (!s3m_active) return 0;
  int n = s3m_mod.chn < max_ch ? s3m_mod.chn : max_ch;
  for (int i = 0; i < n; i++) {
    const s3m_voice_t *v = &s3m_mod.vox[i];
    out[i].active = (uint8_t)(v->active && !v->mute_len && !v->cut);
    int pan = v->surround ? 128 : v->pan;
    if (pan < 0) pan = 0; else if (pan > 255) pan = 255;
    out[i].pan = (uint8_t)pan;
    int vol = v->vol_out > 0 ? v->vol_out : v->vol;
    if (vol < 0) vol = 0; else if (vol > 64) vol = 64;
    out[i].vol = (uint8_t)vol;
    out[i].ins = (uint8_t)(v->ins > 0 ? v->ins : (v->smp >= 0 ? v->smp + 1 : 0));
    out[i].fx_kind = s3m_fx_kind(v->eff, v->par);
    out[i].eff = v->eff;
    out[i].par = v->par;
    out[i].pad = 0;
  }
  return n;
}

int s3m_fpga_chan_scope(int ch, int16_t *dst, int n) {
  if (!s3m_active || ch < 0 || ch >= s3m_mod.chn) return 0;
  const s3m_voice_t *v = &s3m_mod.vox[ch];
  if (!v->active || v->mute_len || v->cut || v->smp < 0 || v->smp >= s3m_mod.nsmp) return 0;
  const s3m_sample_t *sm = &s3m_mod.smp[v->smp];
  if (!sm->data || !sm->len || !v->step) return 0;
  int vol = v->vol_out > 0 ? v->vol_out : v->vol;
  if (vol <= 0) return 0;
  if (vol > 64) vol = 64;

  uint64_t pos = v->pos;
  uint64_t step = v->step;
  int loop = (sm->flags & 1) && sm->loop_len && !v->no_loop;
  uint32_t lend = sm->loop_start + sm->loop_len;
  if (lend > sm->len) lend = sm->len;
  for (int i = 0; i < n; i++) {
    uint32_t ip = (uint32_t)(pos >> 32);
    if (loop && ip >= lend) {
      ip = sm->loop_start + ((ip - sm->loop_start) % sm->loop_len);
      pos = ((uint64_t)ip << 32) | (pos & 0xFFFFFFFFull);
    } else if (ip >= sm->len) {
      for (; i < n; i++) dst[i] = 0;
      break;
    }
    int32_t s;
    if (sm->is16) s = ((const int16_t *)sm->data)[ip];
    else s = ((int32_t)sm->data[ip] - 128) * 256;
    dst[i] = (int16_t)((s * vol) >> 6);
    pos += step;
  }
  return n;
}
