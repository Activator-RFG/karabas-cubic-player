// SoundFont 2 (.sf2) 32-voice hardware wavetable synthesizer on Karabas Go FPGA HW_MIXER.
// - Streams 16-bit PCM directly from 32 MB SDRAM (zero CPU sample-mixing overhead)
// - Automatically box-filter decimates samples > 65535 frames into SDRAM so HW_MIXER plays full length
// - Full SF2 2.01 preset/instrument zone matching, global zones, DAHDSR envelopes, concave velocity/vol,
//   initialAttenuation, coarse/fine tuning, pitch bend (with RPN 0 range), sustain pedal (CC64),
//   drum bank 128, and hi-hat/percussion exclusiveClass choke groups!
#include <string.h>
#include <stdint.h>
#include "sf2_synth.h"
#include "mmio.h"
#include "fs.h"
#include "ui.h"

#define SF2_HW_POLL  40000
#define SF2_MAX_SMP  16384u
#define SF2_MAX_PATH 192

// ---- Pure-integer unaligned little-endian readers ----
static inline uint16_t rd16(const uint8_t *p) {
  return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}
static inline int16_t rds16(const uint8_t *p) {
  return (int16_t)rd16(p);
}
static inline uint32_t rd32(const uint8_t *p) {
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

// ---- Lookup tables (pure integer, zero floats!) ----
// 2^(k/12) in Q16.16 for k = 0..12
static const uint32_t sf2_semi_q16[13] = {
  65536u, 69433u, 73562u, 77936u, 82570u, 87480u,
  92682u, 98193u, 104032u, 110218u, 116772u, 123715u, 131072u
};

// 32768 * 10^(-dB / 20) for dB = 0..96 (exact 1 dB steps, linear interp for tenths)
static const uint16_t sf2_db_q15[97] = {
  32768, 29205, 26029, 23198, 20675, 18427, 16423, 14637, 13045, 11626,
  10362,  9235,  8231,  7336,  6538,  5827,  5193,  4629,  4125,  3677,
   3277,  2920,  2603,  2320,  2068,  1843,  1642,  1464,  1305,  1163,
   1036,   924,   823,   734,   654,   583,   519,   463,   413,   368,
    328,   292,   260,   232,   207,   184,   164,   146,   130,   116,
    104,    92,    82,    73,    65,    58,    52,    46,    41,    37,
     33,    29,    26,    23,    21,    18,    16,    15,    13,    12,
     10,     9,     8,     7,     7,     6,     5,     5,     4,     4,
      3,     3,     3,     2,     2,     2,     2,     1,     1,     1,
      1,     1,     1,     1,     1,     1,     0
};

// GM concave curve: -400 * log10(v / 127) in centibels (0..960)
static const uint16_t sf2_concave_cb[128] = {
  960, 842, 721, 651, 601, 562, 530, 503, 480, 460, 442, 425, 410, 396, 383, 371,
  360, 349, 339, 330, 321, 313, 305, 297, 290, 283, 276, 270, 264, 258, 252, 246,
  241, 236, 230, 225, 221, 216, 211, 207, 202, 198, 194, 190, 186, 182, 178, 174,
  171, 167, 164, 160, 157, 154, 150, 147, 144, 141, 138, 135, 132, 129, 126, 124,
  121, 118, 116, 113, 110, 108, 105, 103, 100,  98,  96,  93,  91,  89,  86,  84,
   82,  80,  78,  76,  74,  72,  70,  68,  66,  64,  62,  60,  58,  56,  54,  52,
   50,  49,  47,  45,  43,  42,  40,  38,  37,  35,  33,  32,  30,  29,  27,  26,
   24,  23,  21,  20,  18,  17,  15,  14,  12,  11,  10,   8,   7,   5,   4,   0
};

// Compute 2^(cents / 1200) in Q16.16 (clamped safely for -12000..+12000 cents)
static uint32_t sf2_cents_to_q16(int cents) {
  if (cents < -12000) return 64u;
  if (cents > 12000) return 0x40000000u;
  int oct = 0;
  while (cents < 0) { cents += 1200; oct--; }
  while (cents >= 1200) { cents -= 1200; oct++; }
  int semi = cents / 100;
  int rem  = cents - semi * 100;
  uint32_t a = sf2_semi_q16[semi];
  uint32_t b = sf2_semi_q16[semi + 1];
  uint32_t v = a + ((b - a) * (uint32_t)rem) / 100u;
  if (oct > 0) {
    if (oct >= 14) return 0x40000000u;
    v <<= (uint32_t)oct;
  } else if (oct < 0) {
    int sh = -oct;
    if (sh >= 16) return 1u;
    v >>= (uint32_t)sh;
    if (v == 0) v = 1u;
  }
  return v;
}

// Convert SF2 timecents to ticks at 200 Hz (5 ms per tick)
static uint32_t sf2_tc_to_ticks(int tc) {
  if (tc <= -11900) return 1u;
  if (tc > 6000) tc = 6000;
  uint32_t q16 = sf2_cents_to_q16(tc);
  uint32_t t = (uint32_t)(((uint64_t)q16 * 200ull + 32768ull) >> 16);
  if (t < 1u) t = 1u;
  if (t > 6000u) t = 6000u;
  return t;
}

// Convert attenuation in centibels (0..960) to Q15 gain (0..32768)
static uint32_t sf2_cb_to_q15(int cb) {
  if (cb <= 0) return 32768u;
  if (cb >= 960) return 0u;
  int db = cb / 10;
  int r  = cb - db * 10;
  uint32_t a = sf2_db_q15[db];
  uint32_t b = sf2_db_q15[db + 1];
  return a - ((a - b) * (uint32_t)r) / 10u;
}

// ---- Preprocessed sample descriptor (lives in SDRAM right after raw .sf2) ----
typedef struct {
  uint32_t hw_base;    // 24-bit SDRAM 16-bit sample index for HW_MIXER word 7
  uint32_t eff_rate;   // effective sample rate after decimation
  uint16_t len;        // 1..65535
  uint16_t lstart;     // loop start in decimated sample frames
  uint16_t lend;       // loop end in decimated sample frames
  uint8_t  orig_pitch; // MIDI root key (0..127, 255 -> 60)
  int8_t   pitch_corr; // cents
  uint8_t  decim_sh;   // right-shift applied to sample offsets (0..4)
  uint8_t  stype;      // 1=mono, 2=right, 4=left
  uint16_t pad;
} sf2_smp_t;

// ---- Bank state ----
static struct {
  int            loaded;
  char           path[SF2_MAX_PATH];
  char           name[48];
  char           err[48];
  uint32_t       sdram_base;
  uint32_t       file_size;
  uint32_t       cache_hash;
  const uint8_t *phdr, *pbag, *pgen;
  const uint8_t *inst, *ibag, *igen;
  const uint8_t *shdr;
  uint32_t       nphdr, npbag, npgen;
  uint32_t       ninst, nibag, nigen;
  uint32_t       nshdr;
  sf2_smp_t     *smp;
  uint32_t       nsmp;
  int            decim_cnt;
  uint16_t       gm_map[128];
  uint16_t       drum_map[128];
} B;

// ---- MIDI channel state (16 channels) ----
typedef struct {
  uint8_t prog;
  uint8_t bank_msb;
  uint8_t vol;        // CC7 (0..127)
  uint8_t expr;       // CC11 (0..127)
  uint8_t pan;        // CC10 (0..127)
  uint8_t sustain;    // CC64 >= 64
  uint8_t rpn_msb, rpn_lsb;
  uint8_t bend_semi;  // pitch bend sensitivity (semitones, default 2)
  int16_t bend;       // -8192..8191
} sf2_ch_t;

static sf2_ch_t C[16];

// ---- Voice state (32 HW_MIXER voices) ----
enum { ENV_OFF = 0, ENV_DELAY, ENV_ATTACK, ENV_HOLD, ENV_DECAY, ENV_SUSTAIN, ENV_RELEASE };

typedef struct {
  uint8_t  active;
  uint8_t  ch;
  uint8_t  key;
  uint8_t  vel;
  uint8_t  released;     // 1 once note-off occurred (or pending sustain release)
  uint8_t  sustained;    // 1 if note-off deferred by CC64
  uint8_t  loop_mode;    // 0=none, 1=loop, 3=loop until release
  uint8_t  excl_class;
  uint8_t  env_stage;
  uint8_t  need_seek;
  uint16_t age_ticks;    // 5 ms ticks elapsed since note-on
  uint32_t age;
  uint32_t hw_base;
  uint16_t len, lstart, lend;
  uint32_t eff_rate;
  int32_t  base_cents;   // key + root + coarse + fine + pitch_corr (without pitch bend)
  uint32_t step_q16;
  int16_t  inst_pan;     // -500..+500
  int16_t  base_cb;      // velocity + initialAttenuation centibels
  int16_t  sustain_cb;   // 0..960 cB
  uint32_t delay_t, atk_t, hold_t, dec_t, rel_t;
  uint32_t env_cnt;
  int32_t  env_cb_q8;    // Q8 centibels (0 .. 960<<8) during decay/sustain/release
  uint16_t atk_lin;      // 0..1024 during attack
  uint16_t last_gain;    // 0..32768 for VU & stealing
} sf2_voice_t;

static sf2_voice_t V[SF2_VOICES];
static uint32_t V_age_seq = 1;
static int V_hw_on = 0;
static int V_paused = 0;
static int V_master_vol = 64;

// HW_MIXER shadow state (exact protocol from it_fpga.c / mixer_tdm_bram.v)
static uint32_t H_shadow[SF2_VOICES][8];
static uint8_t  H_have[SF2_VOICES];
static uint8_t  H_act[SF2_VOICES];
static uint16_t H_gl[SF2_VOICES], H_gr[SF2_VOICES];

// ---- Helpers ----
static void sf2_set_err(const char *s) {
  int i = 0;
  for (; s && s[i] && i < (int)sizeof(B.err) - 1; i++) B.err[i] = s[i];
  B.err[i] = 0;
}

static uint32_t sf2_compute_hash(const uint8_t *base, uint32_t sz) {
  uint32_t h = 2166136261u ^ sz;
  if (sz < 32) return h;
  for (uint32_t i = 0; i < 16; i++) {
    uint32_t off = (uint32_t)(((uint64_t)i * (uint64_t)(sz - 4u)) / 15u);
    h ^= rd32(base + off);
    h *= 16777619u;
  }
  return h;
}

static int sf2_cache_valid(void) {
  if (!B.loaded || B.file_size < 64 || B.sdram_base < SF2_SDRAM_BASE ||
      B.sdram_base + B.file_size > SF2_SDRAM_END) return 0;
  const uint8_t *base = (const uint8_t *)(uintptr_t)B.sdram_base;
  if (memcmp(base, "RIFF", 4) != 0 || memcmp(base + 8, "sfbk", 4) != 0) return 0;
  return sf2_compute_hash(base, B.file_size) == B.cache_hash;
}

// ---- HW_MIXER low-level interface ----
static int hw_wait_idle(void) {
  for (int i = 0; i < 2000000; i++)
    if (!(MIX_STATUS & 1u)) return 1;
  return 0;
}

static void hw_wait_clear(void) {
  for (int i = 0; i < 4096; i++)
    if (!(MIX_STATUS & 0x80u)) return;
}

static void hw_commit_word(int voice, int word, uint32_t val) {
  int guard = SF2_HW_POLL;
  MIX_IDX = (uint32_t)(voice * 8 + word);
  MIX_DATA = val;
  MIX_COMMIT = 1;
  while ((MIX_COMMIT & 1u) && --guard) { }
  if (guard) {
    H_shadow[voice][word] = val;
    H_have[voice] |= (uint8_t)(1u << word);
  } else {
    H_have[voice] = 0;
  }
}

static void hw_commit_voice(int i, const uint32_t *w, int gain_changed) {
  int now = (w[4] & 1u) != 0;
  int have4 = (H_have[i] >> 4) & 1;
  int need4 = !have4 || H_shadow[i][4] != w[4];
  if (!now) {
    if (need4 || H_act[i]) hw_commit_word(i, 4, 0);
    return;
  }
  if (V[i].need_seek) {
    // New note on this slot: deactivate first, then UNCONDITIONALLY commit ALL words
    // (FPGA modifies BRAM words 0, 2, 5 internally, so H_shadow MUST NOT skip them!)
    if (H_act[i]) {
      hw_commit_word(i, 4, 0);
      H_act[i] = 0;
    }
    hw_commit_word(i, 0, w[0]);
    hw_commit_word(i, 1, w[1]);
    hw_commit_word(i, 2, w[2]);
    hw_commit_word(i, 3, w[3]);
    hw_commit_word(i, 5, w[5]);
    hw_commit_word(i, 6, w[6]);
    hw_commit_word(i, 7, w[7]);
    hw_commit_word(i, 4, w[4]);
    V[i].need_seek = 0;
    return;
  }
  // Ongoing active voice: never touch word 0 (FPGA owns live pos); commit changed step/loop/gain ramp
  if (!(H_have[i] & (1u << 1)) || H_shadow[i][1] != w[1])
    hw_commit_word(i, 1, w[1]);
  if (gain_changed) {
    // Always write w[2], w[5], w[6] unconditionally because FPGA updates BRAM words 2 & 5 every frame
    hw_commit_word(i, 2, w[2]);
    hw_commit_word(i, 5, w[5]);
    hw_commit_word(i, 6, w[6]);
  }
  if (need4) hw_commit_word(i, 4, w[4]);
}

static void hw_sync_all(int ramp_frames) {
  if (!V_hw_on) return;
  if (ramp_frames < 1) ramp_frames = 1;
  if (ramp_frames > 63) ramp_frames = 63;

  /* Freeze engine during multi-voice chord updates so all 32 SF2 voices
     commit atomically without mid-frame tearing or commit_lost. */
  MIX_CTRL = 5;
  for (int w = 0; w < 200000; w++) if (!(MIX_STATUS & 1u)) break;

  for (int i = 0; i < SF2_VOICES; i++) {
    sf2_voice_t *v = &V[i];
    uint32_t w[8];
    if (!v->active) {
      w[4] = 0;
      hw_commit_voice(i, w, 0);
      H_act[i] = 0;
      H_gl[i] = H_gr[i] = 0;
      continue;
    }

    // Compute total gain in Q15 (0..32768)
    uint32_t g15 = 0;
    if (!V_paused && v->env_stage != ENV_DELAY && v->env_stage != ENV_OFF) {
      sf2_ch_t *mc = &C[v->ch];
      int ch_cb = (int)sf2_concave_cb[mc->vol & 127] + (int)sf2_concave_cb[mc->expr & 127];
      int total_cb = v->base_cb + ch_cb;
      if (v->env_stage >= ENV_DECAY) total_cb += (v->env_cb_q8 >> 8);
      g15 = sf2_cb_to_q15(total_cb);
      if (v->env_stage == ENV_ATTACK) {
        g15 = (g15 * (uint32_t)v->atk_lin) >> 10;
      }
      g15 = (g15 * (uint32_t)V_master_vol) >> 6;
    }
    v->last_gain = (uint16_t)g15;

    // Combine MIDI CC10 pan (0..127 -> -500..+500) with SF2 instrument pan (-500..+500)
    int pan = (((int)C[v->ch].pan - 64) * 500) / 64 + (int)v->inst_pan;
    if (pan < -500) pan = -500;
    else if (pan > 500) pan = 500;
    uint32_t pl = (uint32_t)(500 - pan); // 0..1000
    uint32_t pr = (uint32_t)(500 + pan); // 0..1000

    // Scale to HW_MIXER Q7.8 gain (0x8000 = full scale; per-voice max center ~0x2400 -> clean 32-voice headroom!)
    uint32_t tl8 = (uint32_t)(((uint64_t)g15 * (uint64_t)pl * 18432ull) / 32768000ull);
    uint32_t tr8 = (uint32_t)(((uint64_t)g15 * (uint64_t)pr * 18432ull) / 32768000ull);
    if (tl8 > 0x7FFFu) tl8 = 0x7FFFu;
    if (tr8 > 0x7FFFu) tr8 = 0x7FFFu;

    int32_t cur_l = (H_act[i] && !v->need_seek) ? (int32_t)H_gl[i] : 0;
    int32_t cur_r = (H_act[i] && !v->need_seek) ? (int32_t)H_gr[i] : 0;
    int32_t dl = 0, dr = 0;
    int rl = 0;
    int gain_changed = ((int32_t)tl8 != cur_l || (int32_t)tr8 != cur_r);
    if (gain_changed) {
      dl = ((int32_t)tl8 - cur_l) / ramp_frames;
      dr = ((int32_t)tr8 - cur_r) / ramp_frames;
      if (dl > 4095) dl = 4095; else if (dl < -4095) dl = -4095;
      if (dr > 4095) dr = 4095; else if (dr < -4095) dr = -4095;
      rl = ramp_frames;
    }

    int loop = ((v->loop_mode == 1u) || (v->loop_mode == 3u && !v->released))
               && (v->lend > v->lstart) && (v->lend <= v->len);

    w[0] = 0; // start at sample 0 when need_seek
    w[1] = v->step_q16;
    w[2] = ((uint32_t)(cur_r & 0xFFFF) << 16) | (uint32_t)(cur_l & 0xFFFF);
    w[3] = ((uint32_t)v->lend << 16) | (uint32_t)v->lstart;
    w[4] = ((uint32_t)v->len << 16) | 1u | (loop ? 4u : 0u);
    w[5] = ((uint32_t)(rl & 0x3F) << 26) | ((uint32_t)(dr & 0x1FFF) << 13) | (uint32_t)(dl & 0x1FFF);
    w[6] = (tl8 << 16) | tr8;
    w[7] = v->hw_base & 0xFFFFFFu;

    hw_commit_voice(i, w, gain_changed);
    H_act[i] = 1;
    H_gl[i] = (uint16_t)tl8;
    H_gr[i] = (uint16_t)tr8;
  }
  MIX_CTRL = 1;
}

// ---- SF2 RIFF Parser ----
static int sf2_parse_sdram_at(uint32_t sdram_base, uint32_t file_size) {
  const uint8_t *base = (const uint8_t *)(uintptr_t)sdram_base;
  if (sdram_base < SF2_SDRAM_BASE || sdram_base + file_size > SF2_SDRAM_END ||
      file_size < 64 || memcmp(base, "RIFF", 4) != 0 || memcmp(base + 8, "sfbk", 4) != 0) {
    sf2_set_err("SF2: not a valid RIFF sfbk");
    return -1;
  }
  uint32_t riff_end = rd32(base + 4) + 8u;
  if (riff_end > file_size) riff_end = file_size;

  B.name[0] = 0;
  B.phdr = B.pbag = B.pgen = B.inst = B.ibag = B.igen = B.shdr = NULL;
  B.nphdr = B.npbag = B.npgen = B.ninst = B.nibag = B.nigen = B.nshdr = 0;
  uint32_t smpl_off = 0, smpl_len = 0;

  uint32_t p = 12;
  while (p + 8 <= riff_end) {
    uint32_t clen = rd32(base + p + 4);
    uint32_t cend = p + 8 + clen;
    if (cend > riff_end) cend = riff_end;
    if (memcmp(base + p, "LIST", 4) == 0 && p + 12 <= cend) {
      const uint8_t *lt = base + p + 8;
      uint32_t q = p + 12;
      if (memcmp(lt, "INFO", 4) == 0) {
        while (q + 8 <= cend) {
          uint32_t slen = rd32(base + q + 4);
          if (q + 8 + slen > cend) break;
          if (memcmp(base + q, "INAM", 4) == 0 && slen > 0) {
            int n = (int)(slen < sizeof(B.name) - 1 ? slen : sizeof(B.name) - 1);
            int o = 0;
            for (int k = 0; k < n && base[q + 8 + k]; k++) {
              uint8_t c = base[q + 8 + k];
              if (c >= 0x20 && c < 0x7F) B.name[o++] = (char)c;
            }
            while (o > 0 && B.name[o - 1] == ' ') o--;
            B.name[o] = 0;
          }
          q += 8 + ((slen + 1u) & ~1u);
        }
      } else if (memcmp(lt, "sdta", 4) == 0) {
        while (q + 8 <= cend) {
          uint32_t slen = rd32(base + q + 4);
          if (q + 8 + slen > cend) break;
          if (memcmp(base + q, "smpl", 4) == 0) {
            smpl_off = q + 8;
            smpl_len = slen;
          }
          q += 8 + ((slen + 1u) & ~1u);
        }
      } else if (memcmp(lt, "pdta", 4) == 0) {
        while (q + 8 <= cend) {
          uint32_t slen = rd32(base + q + 4);
          if (q + 8 + slen > cend) break;
          const uint8_t *sp = base + q + 8;
          if      (memcmp(base + q, "phdr", 4) == 0) { B.phdr = sp; B.nphdr = slen / 38u; }
          else if (memcmp(base + q, "pbag", 4) == 0) { B.pbag = sp; B.npbag = slen / 4u; }
          else if (memcmp(base + q, "pgen", 4) == 0) { B.pgen = sp; B.npgen = slen / 4u; }
          else if (memcmp(base + q, "inst", 4) == 0) { B.inst = sp; B.ninst = slen / 22u; }
          else if (memcmp(base + q, "ibag", 4) == 0) { B.ibag = sp; B.nibag = slen / 4u; }
          else if (memcmp(base + q, "igen", 4) == 0) { B.igen = sp; B.nigen = slen / 4u; }
          else if (memcmp(base + q, "shdr", 4) == 0) { B.shdr = sp; B.nshdr = slen / 46u; }
          q += 8 + ((slen + 1u) & ~1u);
        }
      }
    }
    p += 8 + ((clen + 1u) & ~1u);
  }

  if (!smpl_off || smpl_len < 4 || !B.phdr || !B.pbag || !B.pgen ||
      !B.inst || !B.ibag || !B.igen || !B.shdr || B.nphdr < 2 || B.nshdr < 2) {
    sf2_set_err("SF2: missing required chunks");
    return -1;
  }

  uint32_t smpl_total = smpl_len >> 1;
  uint32_t nsmp = B.nshdr - 1u;
  if (nsmp > SF2_MAX_SMP) nsmp = SF2_MAX_SMP;

  // Place sf2_smp_t table in SDRAM right after raw .sf2 file (4-byte aligned)
  uint32_t meta_addr = (sdram_base + file_size + 3u) & ~3u;
  uint32_t meta_bytes = nsmp * (uint32_t)sizeof(sf2_smp_t);
  if (meta_addr + meta_bytes > SF2_SDRAM_END) {
    sf2_set_err("SF2: out of SDRAM for sample table");
    return -1;
  }
  B.smp = (sf2_smp_t *)(uintptr_t)meta_addr;
  B.nsmp = nsmp;
  B.decim_cnt = 0;

  uint32_t decim_addr = (meta_addr + meta_bytes + 3u) & ~3u;
  uint32_t smpl_sdram = sdram_base + smpl_off;

  // Ensure smpl_sdram is even (RIFF chunks are always 2-byte aligned, so smpl_off is even!)
  for (uint32_t i = 0; i < nsmp; i++) {
    const uint8_t *sh = B.shdr + i * 46u;
    sf2_smp_t *dst = &B.smp[i];
    memset(dst, 0, sizeof(*dst));

    uint32_t s_start = rd32(sh + 20);
    uint32_t s_end   = rd32(sh + 24);
    uint32_t s_ls    = rd32(sh + 28);
    uint32_t s_le    = rd32(sh + 32);
    uint32_t s_rate  = rd32(sh + 36);
    uint8_t  pitch   = sh[40];
    int8_t   corr    = (int8_t)sh[41];
    uint16_t stype   = rd16(sh + 44);

    if (s_rate < 4000u || s_rate > 192000u) s_rate = 44100u;
    if (s_end > smpl_total) s_end = smpl_total;
    if (s_start >= s_end) continue;

    uint32_t raw_len = s_end - s_start;
    uint32_t rel_ls = (s_ls >= s_start && s_ls < s_end) ? (s_ls - s_start) : 0u;
    uint32_t rel_le = (s_le > s_ls && s_le <= s_end) ? (s_le - s_start) : 0u;

    dst->orig_pitch = (pitch <= 127u) ? pitch : 60u;
    dst->pitch_corr = corr;
    dst->stype = (uint8_t)(stype & 0x0Fu);

    if (raw_len <= 65535u) {
      dst->hw_base = ((smpl_sdram + s_start * 2u) - SDRAM_BASE) >> 1;
      dst->eff_rate = s_rate;
      dst->len = (uint16_t)raw_len;
      dst->lstart = (uint16_t)rel_ls;
      dst->lend = (uint16_t)rel_le;
      dst->decim_sh = 0;
    } else {
      // Box-filter downsample by 2^sh so sample fits HW_MIXER's 16-bit length
      uint8_t sh_bits = 1;
      while ((raw_len >> sh_bits) > 65535u && sh_bits < 4) sh_bits++;
      uint32_t new_len = raw_len >> sh_bits;
      if (new_len > 65535u) new_len = 65535u;
      uint32_t need_bytes = new_len * 2u;
      if (decim_addr + need_bytes <= SF2_SDRAM_END) {
        const int16_t *src = (const int16_t *)(uintptr_t)(smpl_sdram + s_start * 2u);
        int16_t *out = (int16_t *)(uintptr_t)decim_addr;
        uint32_t step = 1u << sh_bits;
        for (uint32_t k = 0; k < new_len; k++) {
          int32_t acc = 0;
          const int16_t *sp = src + (k << sh_bits);
          for (uint32_t j = 0; j < step; j++) acc += sp[j];
          out[k] = (int16_t)(acc >> sh_bits);
        }
        dst->hw_base = (decim_addr - SDRAM_BASE) >> 1;
        decim_addr = (decim_addr + need_bytes + 3u) & ~3u;
        dst->eff_rate = s_rate >> sh_bits;
        if (dst->eff_rate < 1000u) dst->eff_rate = 1000u;
        dst->len = (uint16_t)new_len;
        dst->lstart = (uint16_t)(rel_ls >> sh_bits);
        dst->lend = (uint16_t)(rel_le >> sh_bits);
        dst->decim_sh = sh_bits;
        B.decim_cnt++;
      } else {
        // Fallback if SDRAM decimation headroom exhausted: clamp cleanly
        dst->hw_base = ((smpl_sdram + s_start * 2u) - SDRAM_BASE) >> 1;
        dst->eff_rate = s_rate;
        dst->len = 65535u;
        dst->lstart = (uint16_t)(rel_ls < 65535u ? rel_ls : 0u);
        dst->lend = (uint16_t)(rel_le <= 65535u ? rel_le : 65535u);
        dst->decim_sh = 0;
      }
    }
  }

  // Build fast GM melodic (bank 0) & drum (bank 128) preset tables
  for (int i = 0; i < 128; i++) { B.gm_map[i] = 0xFFFFu; B.drum_map[i] = 0xFFFFu; }
  for (uint32_t i = 0; i < B.nphdr - 1u; i++) {
    const uint8_t *ph = B.phdr + i * 38u;
    uint16_t prog = rd16(ph + 20);
    uint16_t bank = rd16(ph + 22);
    if (bank == 0 && prog < 128 && B.gm_map[prog] == 0xFFFFu) B.gm_map[prog] = (uint16_t)i;
    else if (bank == 128 && prog < 128 && B.drum_map[prog] == 0xFFFFu) B.drum_map[prog] = (uint16_t)i;
  }

  B.sdram_base = sdram_base;
  B.file_size = file_size;
  B.cache_hash = sf2_compute_hash(base, file_size);
  B.loaded = 1;
  B.err[0] = 0;
  return 0;
}

int sf2_parse_sdram(uint32_t file_size) {
  return sf2_parse_sdram_at(SF2_SDRAM_BASE, file_size);
}

// ---- Public Bank Management ----
void sf2_set_saved_path(const char *path) {
  if (!path) { B.path[0] = 0; return; }
  str_ncpy(B.path, path, sizeof(B.path));
}

int sf2_load_file(const char *path, play_progress_t progress) {
  if (!path || !path[0]) { sf2_set_err("SF2: no bank selected"); return -1; }
  uint32_t t0 = R_US;
  while (!(R_SDRAM & 1)) {
    if ((uint32_t)(R_US - t0) > 200000u) { sf2_set_err("SF2: SDRAM not ready"); return -1; }
  }

  static FIL f;
  if (fs_open(path, &f) != 0) { sf2_set_err("SF2: can't open file"); return -1; }
  uint32_t sz = (uint32_t)f_size(&f);
  if (sz < 64) { f_close(&f); sf2_set_err("SF2: file too small"); return -1; }
  if (sz > SF2_MAX_BYTES) { f_close(&f); sf2_set_err("SF2: bank > 23 MB"); return -1; }

  // Top-align the SF2 bank right below OPL4_ROM_CACHE (0x11A00000) so normal XM/IT/VGM tracks
  // loaded at SDRAM_BASE (0x10000000) never overwrite the cached SoundFont!
  uint32_t extra = (sz >> 3) + (192u * 1024u);
  if (extra > (2u * 1024u * 1024u + 256u * 1024u)) extra = 2u * 1024u * 1024u + 256u * 1024u;
  uint32_t win = SF2_SDRAM_END - SF2_SDRAM_BASE;
  uint32_t base = (sz + extra < win) ? ((SF2_SDRAM_END - sz - extra) & ~3u) : SF2_SDRAM_BASE;

  B.loaded = 0;
  uint8_t *dst = (uint8_t *)(uintptr_t)base;
  uint32_t off = 0;
  while (off < sz) {
    uint32_t n = sz - off;
    if (n > 8192u) n = 8192u;
    UINT got = 0;
    if (f_read(&f, dst + off, n, &got) != FR_OK || got == 0) {
      f_close(&f);
      sf2_set_err("SF2: SD2 read error");
      return -1;
    }
    off += got;
    if (progress && ((off >> 16) != ((off - got) >> 16) || off == sz)) progress(off, sz);
  }
  f_close(&f);

  str_ncpy(B.path, path, sizeof(B.path));
  return sf2_parse_sdram_at(base, sz);
}

int sf2_ensure_loaded(play_progress_t progress) {
  if (sf2_cache_valid()) return 0;
  if (!B.path[0]) { sf2_set_err("SF2: no bank selected"); return -1; }
  return sf2_load_file(B.path, progress);
}

int         sf2_is_loaded(void)    { return sf2_cache_valid(); }
int         sf2_has_path(void)     { return B.path[0] != 0; }
const char *sf2_bank_path(void)    { return B.path; }
const char *sf2_bank_name(void)    { return B.name[0] ? B.name : B.path; }
uint32_t    sf2_bank_size(void)    { return B.loaded ? B.file_size : 0u; }
int         sf2_preset_count(void) { return B.loaded && B.nphdr > 1 ? (int)(B.nphdr - 1u) : 0; }
int         sf2_sample_count(void) { return B.loaded ? (int)B.nsmp : 0; }
int         sf2_decim_count(void)  { return B.loaded ? B.decim_cnt : 0; }
const char *sf2_error(void)        { return B.err; }

int sf2_active_voices(void) {
  int n = 0;
  for (int i = 0; i < SF2_VOICES; i++) if (V[i].active) n++;
  return n;
}

// ---- SF2 Generator Evaluation & Voice Spawning ----
typedef struct {
  int32_t start_off, end_off, ls_off, le_off;
  int16_t pan;
  int16_t delay_tc, atk_tc, hold_tc, dec_tc, rel_tc;
  int16_t sustain_cb;
  int16_t init_atten;
  int16_t coarse_tune, fine_tune;
  int16_t scale_tune;
  int16_t root_key;
  uint8_t loop_mode;
  uint8_t excl_class;
  uint8_t key_lo, key_hi;
  uint8_t vel_lo, vel_hi;
  int32_t target_id; // instrument ID (preset zone) or sample ID (inst zone), -1 if global
} sf2_gen_t;

static void gen_init_inst(sf2_gen_t *g) {
  memset(g, 0, sizeof(*g));
  g->delay_tc = -12000;
  g->atk_tc   = -12000;
  g->hold_tc  = -12000;
  g->dec_tc   = -12000;
  g->rel_tc   = -12000;
  g->scale_tune = 100;
  g->root_key = -1;
  g->key_lo = 0; g->key_hi = 127;
  g->vel_lo = 0; g->vel_hi = 127;
  g->target_id = -1;
}

static void gen_init_preset(sf2_gen_t *g) {
  memset(g, 0, sizeof(*g));
  g->key_lo = 0; g->key_hi = 127;
  g->vel_lo = 0; g->vel_hi = 127;
  g->target_id = -1;
}

static void gen_apply(sf2_gen_t *g, uint16_t oper, uint16_t raw, int is_preset) {
  int16_t sv = (int16_t)raw;
  switch (oper) {
    case 0:  g->start_off += sv; break;
    case 1:  g->end_off   += sv; break;
    case 2:  g->ls_off    += sv; break;
    case 3:  g->le_off    += sv; break;
    case 4:  g->start_off += (int32_t)sv * 32768; break;
    case 12: g->end_off   += (int32_t)sv * 32768; break;
    case 17: g->pan       = sv; break;
    case 33: g->delay_tc  = sv; break;
    case 34: g->atk_tc    = sv; break;
    case 35: g->hold_tc   = sv; break;
    case 36: g->dec_tc    = sv; break;
    case 37: g->sustain_cb = sv; break;
    case 38: g->rel_tc    = sv; break;
    case 41: if (is_preset) g->target_id = (int32_t)raw; break;
    case 43: g->key_lo = (uint8_t)(raw & 0xFFu); g->key_hi = (uint8_t)(raw >> 8); break;
    case 44: g->vel_lo = (uint8_t)(raw & 0xFFu); g->vel_hi = (uint8_t)(raw >> 8); break;
    case 45: g->ls_off    += (int32_t)sv * 32768; break;
    case 48: g->init_atten = sv; break;
    case 50: g->le_off    += (int32_t)sv * 32768; break;
    case 51: g->coarse_tune = sv; break;
    case 52: g->fine_tune = sv; break;
    case 53: if (!is_preset) g->target_id = (int32_t)raw; break;
    case 54: if (!is_preset) g->loop_mode = (uint8_t)(raw & 3u); break;
    case 56: g->scale_tune = sv; break;
    case 57: if (!is_preset) g->excl_class = (uint8_t)(raw & 0xFFu); break;
    case 58: if (!is_preset) g->root_key = sv; break;
    default: break;
  }
}

static uint32_t calc_voice_step(const sf2_voice_t *v) {
  int bend_cents = ((int)C[v->ch].bend * (int)C[v->ch].bend_semi * 100) / 8192;
  uint32_t ratio = sf2_cents_to_q16(v->base_cents + bend_cents);
  uint32_t st = (uint32_t)(((uint64_t)v->eff_rate * (uint64_t)ratio) / 48000ull);
  if (st < 1u) st = 1u;
  if (st > 0x08000000u) st = 0x08000000u;
  return st;
}

static int alloc_voice(void) {
  for (int i = 0; i < SF2_VOICES; i++) {
    if (!V[i].active) return i;
  }
  // Steal quietest releasing voice first, else quietest overall
  int best = -1;
  uint32_t best_score = 0xFFFFFFFFu;
  for (int i = 0; i < SF2_VOICES; i++) {
    uint32_t sc = (uint32_t)V[i].last_gain + (V[i].env_stage == ENV_RELEASE ? 0u : 65536u);
    if (sc < best_score) { best_score = sc; best = i; }
  }
  return best >= 0 ? best : 0;
}

static void spawn_zone(int ch, uint8_t key, uint8_t vel, const sf2_gen_t *ig, const sf2_gen_t *pg) {
  if (ig->target_id < 0 || (uint32_t)ig->target_id >= B.nsmp) return;
  const sf2_smp_t *s = &B.smp[ig->target_id];
  if (s->len < 2) return;

  // Choke exclusiveClass voices on the same channel (e.g. closed hi-hat cuts open hi-hat!)
  if (ig->excl_class > 0) {
    for (int i = 0; i < SF2_VOICES; i++) {
      if (V[i].active && V[i].ch == ch && V[i].excl_class == ig->excl_class) {
        V[i].released = 1;
        V[i].sustained = 0;
        V[i].env_stage = ENV_RELEASE;
        V[i].rel_t = 2; // fast 10 ms choke
      }
    }
  }

  int vi = alloc_voice();
  sf2_voice_t *v = &V[vi];
  memset(v, 0, sizeof(*v));

  int32_t start_off = ig->start_off >> s->decim_sh;
  int32_t end_off   = ig->end_off   >> s->decim_sh;
  int32_t ls_off    = ig->ls_off    >> s->decim_sh;
  int32_t le_off    = ig->le_off    >> s->decim_sh;

  int32_t s_base = (int32_t)s->hw_base + start_off;
  int32_t s_len  = (int32_t)s->len - start_off + end_off;
  int32_t s_ls   = (int32_t)s->lstart - start_off + ls_off;
  int32_t s_le   = (int32_t)s->lend   - start_off + le_off;
  if (s_base < 0) s_base = (int32_t)s->hw_base;
  if (s_len < 2) return;
  if (s_len > 65535) s_len = 65535;
  if (s_ls < 0) s_ls = 0;
  if (s_le > s_len) s_le = s_len;
  if (s_le <= s_ls) s_ls = s_le = 0;

  int root = (ig->root_key >= 0 && ig->root_key <= 127) ? ig->root_key : (int)s->orig_pitch;
  int scale = ig->scale_tune + pg->scale_tune;
  int coarse = ig->coarse_tune + pg->coarse_tune;
  int fine = ig->fine_tune + pg->fine_tune + (int)s->pitch_corr;
  int pan = ig->pan + pg->pan;
  if (pan < -500) pan = -500; else if (pan > 500) pan = 500;

  // Initial attenuation: EMU8k/FluidSynth 0.4x scaling matches standard GM SF2 banks
  int atten = ig->init_atten + pg->init_atten;
  if (atten < 0) atten = 0;
  atten = (atten * 2) / 5;

  int sus_cb = ig->sustain_cb + pg->sustain_cb;
  if (sus_cb < 0) sus_cb = 0; else if (sus_cb > 960) sus_cb = 960;

  v->active = 1;
  v->ch = (uint8_t)ch;
  v->key = key;
  v->vel = vel;
  v->loop_mode = ig->loop_mode;
  v->excl_class = ig->excl_class;
  v->need_seek = 1;
  v->age = V_age_seq++;
  v->hw_base = (uint32_t)s_base;
  v->len = (uint16_t)s_len;
  v->lstart = (uint16_t)s_ls;
  v->lend = (uint16_t)s_le;
  v->eff_rate = s->eff_rate;
  v->base_cents = ((int)key - root) * scale + coarse * 100 + fine;
  v->step_q16 = calc_voice_step(v);
  v->inst_pan = (int16_t)pan;
  v->base_cb = (int16_t)((int)sf2_concave_cb[vel & 127] + atten);
  v->sustain_cb = (int16_t)sus_cb;

  v->delay_t = sf2_tc_to_ticks(ig->delay_tc + pg->delay_tc);
  v->atk_t   = sf2_tc_to_ticks(ig->atk_tc   + pg->atk_tc);
  v->hold_t  = sf2_tc_to_ticks(ig->hold_tc  + pg->hold_tc);
  v->dec_t   = sf2_tc_to_ticks(ig->dec_tc   + pg->dec_tc);
  v->rel_t   = sf2_tc_to_ticks(ig->rel_tc   + pg->rel_tc);
  if (v->rel_t < 2u) v->rel_t = 2u; // minimum 10 ms release prevents clicks
  // Guard one-shot percussion/pluck zones that set sustain=1000 cB without a decayVolEnv
  if (v->dec_t <= 1u && v->sustain_cb >= 900 && v->loop_mode == 0u) {
    v->sustain_cb = 0;
  }

  // Skip instant delay/attack/hold stages
  if (v->delay_t > 1u) {
    v->env_stage = ENV_DELAY;
    v->env_cnt = v->delay_t;
  } else if (v->atk_t > 1u) {
    v->env_stage = ENV_ATTACK;
    v->env_cnt = 0;
    v->atk_lin = 64;
  } else if (v->hold_t > 1u) {
    v->env_stage = ENV_HOLD;
    v->env_cnt = v->hold_t;
  } else {
    v->env_stage = ENV_DECAY;
    v->env_cb_q8 = 0;
  }
}

static uint16_t find_preset(int bank, int prog) {
  if (!B.loaded) return 0xFFFFu;
  prog &= 127;
  if (bank == 128) {
    if (B.drum_map[prog] != 0xFFFFu) return B.drum_map[prog];
    if (B.drum_map[0] != 0xFFFFu) return B.drum_map[0];
    return 0xFFFFu;
  }
  if (bank != 0) {
    for (uint32_t i = 0; i < B.nphdr - 1u; i++) {
      const uint8_t *ph = B.phdr + i * 38u;
      if (rd16(ph + 22) == (uint16_t)bank && rd16(ph + 20) == (uint16_t)prog)
        return (uint16_t)i;
    }
  }
  if (B.gm_map[prog] != 0xFFFFu) return B.gm_map[prog];
  return B.gm_map[0];
}

static void sf2_note_on(int ch, uint8_t key, uint8_t vel) {
  if (!B.loaded || !V_hw_on) return;
  int bank = (ch == 9) ? 128 : (int)C[ch].bank_msb;
  uint16_t pi = find_preset(bank, C[ch].prog);
  if (pi == 0xFFFFu || (uint32_t)pi + 1u >= B.nphdr) return;

  uint16_t pb0 = rd16(B.phdr + (uint32_t)pi * 38u + 24u);
  uint16_t pb1 = rd16(B.phdr + ((uint32_t)pi + 1u) * 38u + 24u);
  if (pb1 > B.npbag) pb1 = (uint16_t)B.npbag;
  if (pb0 >= pb1) return;

  sf2_gen_t pglob;
  gen_init_preset(&pglob);
  int have_pglob = 0;

  for (uint16_t pb = pb0; pb < pb1; pb++) {
    uint16_t pg0 = rd16(B.pbag + (uint32_t)pb * 4u);
    uint16_t pg1 = ((uint32_t)pb + 1u < B.npbag) ? rd16(B.pbag + ((uint32_t)pb + 1u) * 4u) : (uint16_t)B.npgen;
    if (pg1 > B.npgen) pg1 = (uint16_t)B.npgen;

    sf2_gen_t pg = have_pglob ? pglob : (sf2_gen_t){0};
    if (!have_pglob) gen_init_preset(&pg);
    pg.target_id = -1;
    for (uint16_t k = pg0; k < pg1; k++) {
      const uint8_t *ge = B.pgen + (uint32_t)k * 4u;
      gen_apply(&pg, rd16(ge), rd16(ge + 2), 1);
    }
    if (pg.target_id < 0) {
      if (pb == pb0) { pglob = pg; have_pglob = 1; }
      continue;
    }
    if (key < pg.key_lo || key > pg.key_hi || vel < pg.vel_lo || vel > pg.vel_hi) continue;

    uint32_t ii = (uint32_t)pg.target_id;
    if (ii + 1u >= B.ninst) continue;
    uint16_t ib0 = rd16(B.inst + ii * 22u + 20u);
    uint16_t ib1 = rd16(B.inst + (ii + 1u) * 22u + 20u);
    if (ib1 > B.nibag) ib1 = (uint16_t)B.nibag;

    sf2_gen_t iglob;
    gen_init_inst(&iglob);
    int have_iglob = 0;

    for (uint16_t ib = ib0; ib < ib1; ib++) {
      uint16_t ig0 = rd16(B.ibag + (uint32_t)ib * 4u);
      uint16_t ig1 = ((uint32_t)ib + 1u < B.nibag) ? rd16(B.ibag + ((uint32_t)ib + 1u) * 4u) : (uint16_t)B.nigen;
      if (ig1 > B.nigen) ig1 = (uint16_t)B.nigen;

      sf2_gen_t ig;
      if (have_iglob) ig = iglob; else gen_init_inst(&ig);
      ig.target_id = -1;
      for (uint16_t k = ig0; k < ig1; k++) {
        const uint8_t *ge = B.igen + (uint32_t)k * 4u;
        gen_apply(&ig, rd16(ge), rd16(ge + 2), 0);
      }
      if (ig.target_id < 0) {
        if (ib == ib0) { iglob = ig; have_iglob = 1; }
        continue;
      }
      if (key < ig.key_lo || key > ig.key_hi || vel < ig.vel_lo || vel > ig.vel_hi) continue;
      spawn_zone(ch, key, vel, &ig, &pg);
    }
  }
}

static void sf2_note_off(int ch, uint8_t key) {
  for (int i = 0; i < SF2_VOICES; i++) {
    sf2_voice_t *v = &V[i];
    if (v->active && v->ch == ch && v->key == key && !v->released) {
      if (C[ch].sustain) {
        v->sustained = 1;
      } else {
        if (v->env_stage == ENV_ATTACK && v->atk_lin < 1024u) {
          v->env_cb_q8 = (int32_t)((1024u - v->atk_lin) * 90u);
        }
        v->released = 1;
        v->env_stage = ENV_RELEASE;
      }
    }
  }
}

// ---- Lifecycle & Public MIDI API ----
static void reset_channels(void) {
  memset(C, 0, sizeof(C));
  for (int c = 0; c < 16; c++) {
    C[c].vol = 100;
    C[c].expr = 127;
    C[c].pan = 64;
    C[c].bend_semi = 2;
  }
}

void sf2_hw_start(int master_vol64) {
  sf2_hw_stop();
  V_master_vol = master_vol64 < 0 ? 0 : (master_vol64 > 64 ? 64 : master_vol64);
  V_paused = 0;
  reset_channels();
  memset(V, 0, sizeof(V));
  memset(H_shadow, 0, sizeof(H_shadow));
  memset(H_have, 0, sizeof(H_have));
  memset(H_act, 0, sizeof(H_act));
  memset(H_gl, 0, sizeof(H_gl));
  memset(H_gr, 0, sizeof(H_gr));

  MIX_CTRL = 0;
  hw_wait_idle();
  MIX_ENGINE = 1;
  hw_wait_clear();
  for (int i = 0; i < SF2_VOICES; i++) hw_commit_word(i, 4, 0);
  MIX_CTRL = 1;
  V_hw_on = 1;
}

void sf2_hw_stop(void) {
  if (V_hw_on) {
    for (int i = 0; i < SF2_VOICES; i++) {
      V[i].active = 0;
      hw_commit_word(i, 4, 0);
      H_act[i] = 0;
    }
    hw_wait_idle();
    MIX_CTRL = 0;
    hw_wait_idle();
    V_hw_on = 0;
  }
  memset(V, 0, sizeof(V));
}

void sf2_hw_pause(int paused) {
  V_paused = paused ? 1 : 0;
  if (V_hw_on) hw_sync_all(32);
}

void sf2_set_master_volume(int vol64) {
  if (vol64 < 0) vol64 = 0; else if (vol64 > 64) vol64 = 64;
  V_master_vol = vol64;
}

void sf2_midi_event(uint8_t status, uint8_t d0, uint8_t d1) {
  if (!V_hw_on) return;
  uint8_t hi = status & 0xF0u;
  int ch = status & 0x0Fu;
  sf2_ch_t *mc = &C[ch];

  if (hi == 0x90u && d1 > 0) {
    sf2_note_on(ch, d0 & 127u, d1 & 127u);
  } else if (hi == 0x80u || (hi == 0x90u && d1 == 0)) {
    sf2_note_off(ch, d0 & 127u);
  } else if (hi == 0xC0u) {
    mc->prog = d0 & 127u;
  } else if (hi == 0xE0u) {
    mc->bend = (int16_t)(((int)(d1 & 127u) << 7) | (int)(d0 & 127u)) - 8192;
    for (int i = 0; i < SF2_VOICES; i++) {
      if (V[i].active && V[i].ch == ch) V[i].step_q16 = calc_voice_step(&V[i]);
    }
  } else if (hi == 0xB0u) {
    switch (d0) {
      case 0:  mc->bank_msb = d1 & 127u; break;
      case 7:  mc->vol = d1 & 127u; break;
      case 10: mc->pan = d1 & 127u; break;
      case 11: mc->expr = d1 & 127u; break;
      case 64:
        mc->sustain = (d1 >= 64u) ? 1u : 0u;
        if (!mc->sustain) {
          for (int i = 0; i < SF2_VOICES; i++) {
            if (V[i].active && V[i].ch == ch && V[i].sustained) {
              V[i].sustained = 0;
              V[i].released = 1;
              V[i].env_stage = ENV_RELEASE;
            }
          }
        }
        break;
      case 100: mc->rpn_lsb = d1 & 127u; break;
      case 101: mc->rpn_msb = d1 & 127u; break;
      case 6: // RPN Data Entry MSB -> Pitch Bend Sensitivity (RPN 0,0)
        if (mc->rpn_msb == 0 && mc->rpn_lsb == 0 && d1 > 0 && d1 <= 24)
          mc->bend_semi = d1;
        break;
      case 120: // All Sound Off
        for (int i = 0; i < SF2_VOICES; i++)
          if (V[i].active && V[i].ch == ch) V[i].active = 0;
        break;
      case 121: // Reset All Controllers
        mc->expr = 127; mc->sustain = 0; mc->bend = 0; mc->bend_semi = 2;
        break;
      case 123: // All Notes Off
        for (int i = 0; i < SF2_VOICES; i++)
          if (V[i].active && V[i].ch == ch && !V[i].released) {
            V[i].released = 1; V[i].sustained = 0; V[i].env_stage = ENV_RELEASE;
          }
        break;
      default: break;
    }
  }
}

void sf2_sync_hw(void) {
  if (!V_hw_on || V_paused) return;
  hw_sync_all(24);
}

void sf2_tick_5ms(void) {
  if (!V_hw_on || V_paused) return;

  for (int i = 0; i < SF2_VOICES; i++) {
    sf2_voice_t *v = &V[i];
    if (!v->active) continue;
    if (v->age_ticks < 60000u) v->age_ticks++;

    // Detect finished non-looping hardware voices using FPGA's exact live done flag (MIX_STATUS bit 2)
    int looping = (v->loop_mode == 1u) || (v->loop_mode == 3u && !v->released);
    if (!looping && !v->need_seek && H_act[i] && v->age_ticks >= 2u) {
      MIX_IDX = (uint32_t)(i * 8);
      (void)MIX_IDX;
      if (MIX_STATUS & 4u) {
        v->active = 0;
        continue;
      }
    }

    switch (v->env_stage) {
      case ENV_DELAY:
        if (v->env_cnt > 1u) v->env_cnt--;
        else if (v->atk_t > 1u) { v->env_stage = ENV_ATTACK; v->env_cnt = 0; v->atk_lin = 0; }
        else if (v->hold_t > 1u) { v->env_stage = ENV_HOLD; v->env_cnt = v->hold_t; }
        else { v->env_stage = ENV_DECAY; v->env_cb_q8 = 0; }
        break;
      case ENV_ATTACK:
        v->env_cnt++;
        if (v->env_cnt >= v->atk_t) {
          v->atk_lin = 1024;
          if (v->hold_t > 1u) { v->env_stage = ENV_HOLD; v->env_cnt = v->hold_t; }
          else { v->env_stage = ENV_DECAY; v->env_cb_q8 = 0; }
        } else {
          v->atk_lin = (uint16_t)((v->env_cnt * 1024u) / v->atk_t);
        }
        break;
      case ENV_HOLD:
        if (v->env_cnt > 1u) v->env_cnt--;
        else { v->env_stage = ENV_DECAY; v->env_cb_q8 = 0; }
        break;
      case ENV_DECAY: {
        int32_t step = (960 << 8) / (int32_t)v->dec_t;
        if (step < 1) step = 1;
        v->env_cb_q8 += step;
        int32_t sus_q8 = (int32_t)v->sustain_cb << 8;
        if (v->env_cb_q8 >= sus_q8) {
          v->env_cb_q8 = sus_q8;
          v->env_stage = ENV_SUSTAIN;
        }
        if (v->env_cb_q8 >= (960 << 8)) {
          v->active = 0;
        }
        break;
      }
      case ENV_SUSTAIN:
        // If sustain is completely silent (e.g. piano/guitar with 1000 cB sustain), release slot
        if (v->sustain_cb >= 950) v->active = 0;
        break;
      case ENV_RELEASE: {
        int32_t step = (960 << 8) / (int32_t)v->rel_t;
        if (step < 1) step = 1;
        v->env_cb_q8 += step;
        if (v->env_cb_q8 >= (960 << 8)) v->active = 0;
        break;
      }
      default:
        v->active = 0;
        break;
    }
  }

  // Smooth 48-frame (1 ms) hardware volume ramp per 5 ms tick -> zero clicks!
  hw_sync_all(48);
}

void sf2_get_channel_vu(uint8_t vu16[16]) {
  memset(vu16, 0, 16);
  for (int i = 0; i < SF2_VOICES; i++) {
    if (!V[i].active) continue;
    uint32_t g = (uint32_t)V[i].last_gain >> 6; // ~0..512
    if (g > 255u) g = 255u;
    if ((uint8_t)g > vu16[V[i].ch]) vu16[V[i].ch] = (uint8_t)g;
  }
}

int sf2_inst_name(int bank, int prog, char *dst, int cap) {
  if (!B.loaded || !dst || cap <= 0) return 0;
  uint16_t pi = find_preset(bank, prog);
  if (pi == 0xFFFFu || (uint32_t)pi >= B.nphdr) return 0;
  const uint8_t *ph = B.phdr + (uint32_t)pi * 38u;
  int o = 0;
  for (int k = 0; k < 20 && ph[k] && o < cap - 1; k++) {
    uint8_t c = ph[k];
    if (c >= 0x20 && c < 0x7F) dst[o++] = (char)c;
  }
  while (o > 0 && dst[o - 1] == ' ') o--;
  dst[o] = 0;
  return o;
}
