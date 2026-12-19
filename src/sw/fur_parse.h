// Furnace (.fur) binary parser & data structures (SDRAM-backed, zero SRAM bloat).
// Supports:
//   - Zlib-compressed and uncompressed .fur ("-Furnace module-")
//   - New INF2/SNG2 (>=v240) and legacy INFO/SONG (<v240) with compound chip flattening
//   - New INS2 (>=v127) and legacy INST (<v127) instruments (FM, Macros, O1..O4, GB, SM, LD)
//   - New PATN (>=v157) and legacy PATR (<v157) patterns (up to 8 effect columns)
//   - WAVE wavetables and SMP2/SMPL 8-bit/16-bit PCM samples
//   - FLAG chip configuration strings (clock, chipType, stereo)
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include "mmio.h"

#define FUR_FILE_MAX     0x00200000u            // 2 MB raw file at SDRAM_BASE (below SF2 @ 0x10200000)
#define FUR_INFLATE_ADDR (SDRAM_BASE + 0x01A00000u) // 0x11A00000: 2 MB inflated .fur workspace
#define FUR_INFLATE_CAP  0x00200000u
#define FUR_ARENA_ADDR   (SDRAM_BASE + 0x01C00000u) // 0x11C00000: 4 MB parsed song arena (fits 1300+ pats + ADPCM)
#define FUR_ARENA_CAP    0x00400000u

#define FUR_MAX_CHIPS    16
#define FUR_MAX_CH       32
#define FUR_MAX_ORDERS   256
#define FUR_MAX_ROWS     256
#define FUR_MAX_PATS     256
#define FUR_MAX_INS      256
#define FUR_MAX_WAVES    128
#define FUR_MAX_SAMPLES  128
#define FUR_MAX_FX       4   // store up to 4 effect columns per cell (covers 99.9% of Furnace tracks)
#define FUR_MAX_MACRO_LEN 256

#define FUR_NOTE_NONE      255
#define FUR_NOTE_OFF       180
#define FUR_NOTE_REL       181
#define FUR_NOTE_MACRO_REL 182

// Internal normalized chip types mapped to our HW/SW backends
enum {
  FCHIP_NONE = 0,
  FCHIP_AY,          // AY-3-8910 / YM2149 / AY8930 (3 ch)
  FCHIP_SN,          // SN76489 / Sega PSG / T6W28 (4 ch)
  FCHIP_YM2612,      // YM2612 / OPN2 (6 ch, ch5 supports DAC)
  FCHIP_YM2203,      // YM2203 / OPN (3 FM + 3 SSG)
  FCHIP_YM2608,      // YM2608 / OPNA (6 FM + 3 SSG + rhythm/ADPCM)
  FCHIP_YM2610,      // YM2610 / OPNB (4 FM + 3 SSG + ADPCM)
  FCHIP_OPL,         // OPL / OPL2 (9 ch or 11 drums)
  FCHIP_OPL3,        // OPL3 (18 ch or 20 drums)
  FCHIP_OPLL,        // YM2413 / OPLL / VRC7 (9 ch / 11 drums / 6 VRC7)
  FCHIP_SAA,         // Philips SAA1099 (6 ch)
  FCHIP_GB,          // Game Boy DMG (4 ch)
  FCHIP_NES,         // NES APU 2A03 (5 ch)
  FCHIP_SCC,         // Konami SCC / SCC+ (5 ch)
  FCHIP_PCE,         // PC Engine HuC6280 (6 ch)
  FCHIP_PCM,         // Amiga / PCM DAC (N ch)
};

// Macro indices stored per instrument
enum {
  FMAC_VOL = 0,
  FMAC_ARP,
  FMAC_DUTY,
  FMAC_WAVE,
  FMAC_PITCH,
  FMAC_EX1,
  FMAC_EX2,
  FMAC_EX3,
  FMAC_ALG,
  FMAC_FB,
  FMAC_PANL,
  FMAC_PANR,
  FMAC_OP0_TL,
  FMAC_OP1_TL,
  FMAC_OP2_TL,
  FMAC_OP3_TL,
  FMAC_COUNT
};

typedef struct {
  uint16_t len;
  uint8_t  loop;    // 0xFF = none
  uint8_t  rel;     // 0xFF = none
  uint8_t  mode;
  uint8_t  type;    // 0=seq, 1=ADSR, 2=LFO
  uint8_t  delay;
  uint8_t  speed;
  int32_t *val;     // allocated in SDRAM arena
} fur_macro_t;

typedef struct {
  uint8_t am, ar, dr, mult, rr, sl, tl, dt2, rs, dt, d2r, ssg;
  uint8_t ksl, sus, vib, ws, ksr, egt, kvs, enabled;
} fur_fm_op_t;

typedef struct {
  uint8_t alg, fb, fms, ams, ops, opll_preset, block;
  fur_fm_op_t op[4];
} fur_fm_t;

typedef struct {
  uint8_t  type;
  char     name[32];
  fur_fm_t fm;
  uint8_t  gb_vol, gb_dir, gb_len, gb_sound_len, gb_flags;
  int16_t  init_sample;
  int16_t  init_wave;
  uint8_t  sm_flags; // bit0=useMap, bit1=useSample, bit2=useWave
  uint8_t  sm_map_len; // 0, 120 (<246), or 180 (>=246)
  uint8_t *sm_map_note; // note to play (in Furnace 0..179)
  int16_t *sm_map_smp;  // sample index (-1 = none)
  uint8_t  opl_drums_fixed;
  uint16_t opl_kick_freq, opl_snare_freq, opl_tom_freq;
  fur_macro_t mac[FMAC_COUNT];
} fur_inst_t;

typedef struct {
  uint16_t width;
  uint16_t height;
  uint8_t *data; // normalized 0..height
} fur_wave_t;

typedef struct {
  uint32_t len;       // in samples
  uint32_t c4_rate;
  int32_t  loop_start;
  int32_t  loop_end;
  uint8_t  depth;     // 8 or 16
  uint8_t  loop_dir;
  const uint8_t *raw; // pointer directly into inflated .fur buffer!
} fur_sample_t;

typedef struct {
  uint8_t note;              // 0..179, FUR_NOTE_OFF/REL/MACRO_REL, or FUR_NOTE_NONE (255)
  uint8_t ins;               // 0..254, 255=none
  uint8_t vol;               // 0..127, 255=none
  uint8_t nfx;               // 0..FUR_MAX_FX
  uint8_t fx[FUR_MAX_FX];
  uint8_t val[FUR_MAX_FX];
} fur_cell_t;

typedef struct {
  uint16_t    sys_id;        // original Furnace system ID
  uint8_t     kind;          // FCHIP_*
  uint8_t     nch;           // channel count in song
  uint8_t     ch_base;       // starting global channel index
  uint8_t     backend_idx;   // index into F_ay[], F_opn[], F_saa[], F_sn[]
  uint8_t     ssg_idx;       // secondary AY backend index for YM2203/YM2608/YM2610
  uint8_t     is_drums;      // 1 if OPL/OPLL drums variant
  uint8_t     is_ext;        // 1 if extended Ch3/Ch2 mode
  uint32_t    clock;         // chip clock in Hz
  uint8_t     chip_sub;      // e.g. 0=AY-3-8910, 1=YM2149, etc.
} fur_chip_t;

typedef struct {
  uint8_t *base;
  uint32_t cap;
  uint32_t pos;
} fur_arena_t;

typedef struct {
  uint16_t version;
  char     title[64];
  char     author[48];
  char     sys_name[32];

  uint32_t hz_x100;         // tick rate * 100 (e.g. 6000 for 60 Hz, 5000 for 50 Hz)
  uint32_t tuning_x100;     // A-4 tuning * 100 (default 44000 = 440.00 Hz)
  uint16_t pat_len;         // rows per pattern (1..256)
  uint16_t orders_len;      // orders count (1..256)
  uint8_t  time_base;       // multiplier - 1 (for <240)
  uint8_t  speed_len;       // 1..16
  uint16_t speeds[16];      // ticks per row
  uint16_t vtempo_n, vtempo_d;
  uint8_t  linear_pitch;    // 0=non-linear, 1/2=linear

  uint8_t  nchips;
  fur_chip_t chips[FUR_MAX_CHIPS];
  uint8_t  nch;             // total active channels (clamped to FUR_MAX_CH)
  uint8_t  file_nch;        // total channels in file
  uint8_t  ch_chip[FUR_MAX_CH];
  uint8_t  ch_sub[FUR_MAX_CH];

  uint8_t  orders[FUR_MAX_CH][FUR_MAX_ORDERS];
  uint8_t  eff_cols[FUR_MAX_CH];

  uint16_t nins;
  fur_inst_t *ins[FUR_MAX_INS];

  uint16_t nwaves;
  fur_wave_t *waves[FUR_MAX_WAVES];

  uint16_t nsamples;
  fur_sample_t *samples[FUR_MAX_SAMPLES];

  // Patterns: pat_table[ch][pat_idx] -> array of pat_len fur_cell_t (allocated on demand in SDRAM arena)
  fur_cell_t *pats[FUR_MAX_CH][FUR_MAX_PATS];
} fur_song_t;

// ---- Safe unaligned readers ----
static inline uint16_t fur_u16(const uint8_t *p) {
  return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}
static inline int16_t fur_s16(const uint8_t *p) {
  return (int16_t)fur_u16(p);
}
static inline uint32_t fur_u32(const uint8_t *p) {
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static inline int32_t fur_s32(const uint8_t *p) {
  return (int32_t)fur_u32(p);
}

// Pure-integer IEEE-754 float32 -> positive fixed-point value * 100 (e.g. 60.0f -> 6000)
static uint32_t fur_f32_x100(const uint8_t *p) {
  uint32_t bits = fur_u32(p);
  if ((bits & 0x7FFFFFFFu) == 0 || (bits & 0x80000000u)) return 0;
  int exp = (int)((bits >> 23) & 0xFFu) - 127;
  uint32_t mant = (bits & 0x7FFFFFu) | 0x800000u; // Q23
  if (exp < -10 || exp > 20) return 0;
  uint64_t val = (uint64_t)mant * 100u;
  int shift = 23 - exp;
  if (shift > 0) val = (val + ((uint64_t)1u << (shift - 1))) >> shift;
  else if (shift < 0) val <<= (-shift);
  return (uint32_t)val;
}

typedef struct {
  const uint8_t *buf;
  uint32_t len;
  uint32_t pos;
} fur_rd_t;

static inline int fur_avail(const fur_rd_t *r, uint32_t n) {
  return r->pos <= r->len && n <= r->len - r->pos;
}
static inline uint8_t fur_rc(fur_rd_t *r) {
  return fur_avail(r, 1) ? r->buf[r->pos++] : 0;
}
static inline uint16_t fur_rs(fur_rd_t *r) {
  if (!fur_avail(r, 2)) { r->pos = r->len; return 0; }
  uint16_t v = fur_u16(r->buf + r->pos); r->pos += 2; return v;
}
static inline uint32_t fur_ri(fur_rd_t *r) {
  if (!fur_avail(r, 4)) { r->pos = r->len; return 0; }
  uint32_t v = fur_u32(r->buf + r->pos); r->pos += 4; return v;
}
static inline void fur_skip(fur_rd_t *r, uint32_t n) {
  r->pos = (n <= r->len - r->pos) ? (r->pos + n) : r->len;
}
static void fur_rstr(fur_rd_t *r, char *dst, int cap) {
  int o = 0;
  while (r->pos < r->len) {
    uint8_t c = r->buf[r->pos++];
    if (c == 0) break;
    if (dst && o < cap - 1) dst[o++] = (c >= 0x20 && c < 0x7F) ? (char)c : ' ';
  }
  if (dst) {
    while (o > 0 && dst[o - 1] == ' ') o--;
    dst[o] = 0;
  }
}

static void *fur_arena_alloc(fur_arena_t *a, uint32_t bytes) {
  uint32_t p = (a->pos + 3u) & ~3u;
  if (p > a->cap || bytes > a->cap - p) return NULL;
  a->pos = p + bytes;
  return a->base + p;
}
static void *fur_arena_zalloc(fur_arena_t *a, uint32_t bytes) {
  void *p = fur_arena_alloc(a, bytes);
  if (p) memset(p, 0, bytes);
  return p;
}

// Map Furnace chip ID to nominal channel count and internal backend kind
static void fur_classify_chip(uint16_t sys_id, uint8_t *out_kind, uint8_t *out_nch,
                              uint32_t *out_clk, uint8_t *out_drums, uint8_t *out_ext) {
  *out_kind = FCHIP_NONE; *out_nch = 0; *out_clk = 1789773u; *out_drums = 0; *out_ext = 0;
  switch (sys_id) {
    case 0x03: *out_kind = FCHIP_SN; *out_nch = 4; *out_clk = 3579545u; break;
    case 0xBF: *out_kind = FCHIP_SN; *out_nch = 4; *out_clk = 3072000u; break; // T6W28
    case 0x04: *out_kind = FCHIP_GB; *out_nch = 4; *out_clk = 4194304u; break;
    case 0x05: *out_kind = FCHIP_PCE; *out_nch = 6; *out_clk = 3579545u; break;
    case 0x06: case 0xF1: *out_kind = FCHIP_NES; *out_nch = 5; *out_clk = 1789773u; break;
    case 0x80: case 0x9A: *out_kind = FCHIP_AY; *out_nch = 3; *out_clk = 1789773u; break;
    case 0x81: *out_kind = FCHIP_PCM; *out_nch = 4; *out_clk = 3546895u; break; // Amiga
    case 0xC0: *out_kind = FCHIP_PCM; *out_nch = 1; *out_clk = 44100u; break;   // PCM DAC
    case 0x83: *out_kind = FCHIP_YM2612; *out_nch = 6; *out_clk = 7670454u; break;
    case 0xA0: *out_kind = FCHIP_YM2612; *out_nch = 9; *out_clk = 7670454u; *out_ext = 1; break;
    case 0xBE: *out_kind = FCHIP_YM2612; *out_nch = 7; *out_clk = 7670454u; break;
    case 0xBD: *out_kind = FCHIP_YM2612; *out_nch = 11; *out_clk = 7670454u; *out_ext = 1; break;
    case 0xC1: *out_kind = FCHIP_YM2612; *out_nch = 10; *out_clk = 7670454u; *out_ext = 1; break;
    case 0x8D: *out_kind = FCHIP_YM2203; *out_nch = 6; *out_clk = 3579545u; break;
    case 0xB6: *out_kind = FCHIP_YM2203; *out_nch = 9; *out_clk = 3579545u; *out_ext = 1; break;
    case 0xC3: *out_kind = FCHIP_YM2203; *out_nch = 10; *out_clk = 3579545u; *out_ext = 1; break;
    case 0x8E: *out_kind = FCHIP_YM2608; *out_nch = 16; *out_clk = 7987200u; break;
    case 0xB7: *out_kind = FCHIP_YM2608; *out_nch = 19; *out_clk = 7987200u; *out_ext = 1; break;
    case 0xA5: *out_kind = FCHIP_YM2610; *out_nch = 14; *out_clk = 8000000u; break;
    case 0xA6: *out_kind = FCHIP_YM2610; *out_nch = 17; *out_clk = 8000000u; *out_ext = 1; break;
    case 0x9E: *out_kind = FCHIP_YM2610; *out_nch = 16; *out_clk = 8000000u; break;
    case 0xDE: *out_kind = FCHIP_YM2610; *out_nch = 19; *out_clk = 8000000u; *out_ext = 1; break;
    case 0x89: *out_kind = FCHIP_OPLL; *out_nch = 9; *out_clk = 3579545u; break;
    case 0xA7: *out_kind = FCHIP_OPLL; *out_nch = 11; *out_clk = 3579545u; *out_drums = 1; break;
    case 0x9D: *out_kind = FCHIP_OPLL; *out_nch = 6; *out_clk = 3579545u; break; // VRC7
    case 0x8F: case 0x90: *out_kind = FCHIP_OPL; *out_nch = 9; *out_clk = 3579545u; break;
    case 0xA2: case 0xA3: *out_kind = FCHIP_OPL; *out_nch = 11; *out_clk = 3579545u; *out_drums = 1; break;
    case 0x91: *out_kind = FCHIP_OPL3; *out_nch = 18; *out_clk = 14318180u; break;
    case 0xA4: *out_kind = FCHIP_OPL3; *out_nch = 20; *out_clk = 14318180u; *out_drums = 1; break;
    case 0x97: *out_kind = FCHIP_SAA; *out_nch = 6; *out_clk = 8000000u; break;
    case 0xE9: *out_kind = FCHIP_SAA; *out_nch = 8; *out_clk = 8000000u; break;
    case 0xA1: case 0xB4: *out_kind = FCHIP_SCC; *out_nch = 5; *out_clk = 1789773u; break;
    // Known unsupported chips: keep exact nominal channel counts so orders/patterns stay aligned!
    case 0x07: case 0x47: case 0xF0: *out_nch = 3; break; // C64 SID
    case 0x82: case 0x98: *out_nch = 8; break;            // YM2151 / OPZ
    case 0x84: case 0xAD: case 0xC6: case 0xCD: *out_nch = 2; break;
    case 0x85: case 0x94: case 0x96: case 0xA8: case 0xAA: case 0xC7: *out_nch = 4; break;
    case 0x86: case 0x8A: case 0x93: case 0x99: case 0xAB: case 0xFC: *out_nch = 1; break;
    case 0x87: case 0x8C: case 0x95: case 0xB5: case 0xB8: case 0xBA: case 0xBB: case 0xBC: *out_nch = 8; break;
    case 0x88: case 0x8B: case 0xB9: case 0xC8: case 0xCB: *out_nch = 3; break;
    case 0x9C: case 0x9F: case 0xD5: *out_nch = 6; break;
    case 0xCA: *out_nch = 5; break;
    case 0x9B: case 0xB0: case 0xCF: case 0xD6: case 0xD8: *out_nch = 16; break;
    case 0xAC: *out_nch = 17; break;
    case 0xB2: *out_nch = 10; break;
    case 0xB3: *out_nch = 12; break;
    case 0xAE: *out_nch = 42; break;
    case 0xAF: *out_nch = 44; break;
    case 0xD1: *out_nch = 18; break;
    case 0xE0: *out_nch = 19; break;
    case 0xCE: *out_nch = 24; break;
    case 0x92: *out_nch = 28; break;
    case 0xB1: *out_nch = 32; break;
    default: *out_nch = 1; break;
  }
}

// Parse text chip flags (e.g. "clockSel=1\nchipType=1\n")
static void fur_apply_chip_flags(fur_chip_t *c, const char *txt) {
  if (!c || !txt || !txt[0]) return;
  const char *p = txt;
  while (*p) {
    const char *ls = p;
    while (*p && *p != '\n' && *p != '\r') p++;
    const char *le = p;
    while (*p == '\n' || *p == '\r') p++;
    const char *eq = ls;
    while (eq < le && *eq != '=') eq++;
    if (eq >= le) continue;
    int klen = (int)(eq - ls);
    int val = 0;
    const char *vp = eq + 1;
    int neg = 0;
    if (vp < le && *vp == '-') { neg = 1; vp++; }
    while (vp < le && *vp >= '0' && *vp <= '9') { val = val * 10 + (*vp - '0'); vp++; }
    if (neg) val = -val;

    if (klen == 8 && memcmp(ls, "clockSel", 8) == 0) {
      if (c->kind == FCHIP_AY) {
        // Furnace AY clockSel table
        static const uint32_t ay_clks[15] = {
          1789773u, 1773400u, 1750000u, 2000000u, 1500000u,
          1000000u,  894887u, 3579545u, 1789773u, 1250000u,
          1536000u, 1666667u, 1789773u, 1000000u, 2000000u
        };
        if (val >= 0 && val < 15) c->clock = ay_clks[val];
      } else if (c->kind == FCHIP_YM2203) {
        static const uint32_t opn_clks[6] = {
          3579545u, 4000000u, 3000000u, 3993600u, 1500000u, 1750000u
        };
        if (val >= 0 && val < 6) c->clock = opn_clks[val];
      } else if (c->kind == FCHIP_SN) {
        static const uint32_t sn_clks[7] = {
          3579545u, 3546895u, 4000000u, 1789773u, 3000000u, 2000000u, 447443u
        };
        if (val >= 0 && val < 7) c->clock = sn_clks[val];
      } else if (c->kind == FCHIP_SAA) {
        if (val == 1) c->clock = 7159090u;
        else if (val == 2) c->clock = 7093790u;
        else c->clock = 8000000u;
      } else if (c->kind == FCHIP_YM2612) {
        if (val == 1) c->clock = 7600489u;
        else if (val == 2) c->clock = 8000000u;
        else c->clock = 7670454u;
      }
    } else if (klen == 8 && memcmp(ls, "chipType", 8) == 0) {
      c->chip_sub = (uint8_t)(val & 0xFF);
    }
  }
}

static void fur_parse_macro_list(fur_rd_t *r, uint32_t end_pos, fur_inst_t *ins,
                                 int op_idx, uint16_t iver, fur_arena_t *arena) {
  if (r->pos + 2 > end_pos) return;
  uint16_t mhdr_len = fur_rs(r);
  if (mhdr_len < 8) mhdr_len = 8;
  while (r->pos < end_pos) {
    uint8_t code = fur_rc(r);
    if (code == 255) break;
    if (r->pos + 7 > end_pos) break;
    uint8_t len   = fur_rc(r);
    uint8_t loop  = fur_rc(r);
    uint8_t rel   = fur_rc(r);
    uint8_t mode  = fur_rc(r);
    uint8_t otw   = fur_rc(r);
    uint8_t delay = fur_rc(r);
    uint8_t speed = fur_rc(r);
    if (mhdr_len > 8) fur_skip(r, mhdr_len - 8u);
    uint8_t ws_code = (otw >> 6) & 3;
    uint32_t ws = (ws_code == 0 || ws_code == 1) ? 1u : (ws_code == 2 ? 2u : 4u);
    uint32_t bytes = (uint32_t)len * ws;
    if (r->pos + bytes > end_pos) { r->pos = end_pos; break; }

    int dst_idx = -1;
    if (op_idx < 0) {
      switch (code) {
        case 0: dst_idx = FMAC_VOL; break;
        case 1: dst_idx = FMAC_ARP; break;
        case 2: dst_idx = FMAC_DUTY; break;
        case 3: dst_idx = FMAC_WAVE; break;
        case 4: dst_idx = FMAC_PITCH; break;
        case 5: dst_idx = FMAC_EX1; break;
        case 6: dst_idx = FMAC_EX2; break;
        case 7: dst_idx = FMAC_EX3; break;
        case 8: dst_idx = FMAC_ALG; break;
        case 9: dst_idx = FMAC_FB; break;
        case 12: dst_idx = FMAC_PANL; break;
        case 13: dst_idx = FMAC_PANR; break;
      }
    } else if (op_idx < 4 && code == 6) { // Operator TL macro
      dst_idx = FMAC_OP0_TL + op_idx;
    }

    if (dst_idx >= 0 && len > 0) {
      int32_t *vals = (int32_t *)fur_arena_alloc(arena, (uint32_t)len * sizeof(int32_t));
      if (vals) {
        for (uint32_t i = 0; i < len; i++) {
          if (ws_code == 0) vals[i] = (int32_t)fur_rc(r);
          else if (ws_code == 1) vals[i] = (int32_t)(int8_t)fur_rc(r);
          else if (ws_code == 2) vals[i] = (int32_t)(int16_t)fur_rs(r);
          else vals[i] = (int32_t)fur_ri(r);
        }
        fur_macro_t *m = &ins->mac[dst_idx];
        m->len = len;
        m->loop = loop;
        m->rel = rel;
        m->mode = mode;
        m->type = (otw >> 1) & 3;
        m->delay = delay;
        m->speed = speed ? speed : 1;
        m->val = vals;
        // Convert legacy (< v245) ADSR/LFO macro parameters into unified Q8 format (newIns.md:346-357)
        if ((m->type == 1 || m->type == 2) && len >= 16 && iver < 245) {
          int32_t bot = vals[0];
          int32_t top = vals[1];
          if (bot > top) {
            bot = top + ((255 + (bot - top) * 255) / 256);
            vals[0] = bot;
          }
          int32_t rng = (top >= bot) ? (top - bot) : (bot - top);
          if (m->type == 1) {
            vals[2] = (vals[2] * rng * 256) / 255;
            vals[4] = (vals[4] * rng * 256) / 255;
            vals[5] = bot + (((top - bot) * vals[5]) / 255);
            vals[7] = (vals[7] * rng * 256) / 255;
            vals[8] = (vals[8] * rng * 256) / 255;
          } else {
            int32_t wf = vals[12];
            int32_t sp = vals[11];
            if (wf == 0)      vals[11] = (rng * sp) / 2;
            else if (wf == 1) vals[11] = (rng * sp) / 4;
            else              vals[11] = sp * 64;
          }
        }
      } else {
        fur_skip(r, bytes);
      }
    } else {
      fur_skip(r, bytes);
    }
  }
}

static fur_inst_t *fur_parse_inst(const uint8_t *buf, uint32_t len, uint32_t off,
                                  uint16_t song_ver, fur_arena_t *arena) {
  if (!off || off + 8 > len) return NULL;
  fur_rd_t r = { buf, len, off };
  uint8_t magic[4];
  for (int i = 0; i < 4; i++) magic[i] = fur_rc(&r);
  uint32_t blk_sz = fur_ri(&r);
  uint32_t blk_end = (blk_sz > 0 && r.pos + blk_sz <= len) ? (r.pos + blk_sz) : len;

  fur_inst_t *ins = (fur_inst_t *)fur_arena_zalloc(arena, sizeof(fur_inst_t));
  if (!ins) return NULL;
  ins->init_sample = -1;
  ins->init_wave = -1;
  ins->gb_vol = 15;
  ins->gb_sound_len = 64;
  ins->fm.ops = 4;
  for (int o = 0; o < 4; o++) {
    ins->fm.op[o].ar = 31;
    ins->fm.op[o].rr = 15;
    ins->fm.op[o].mult = 1;
    ins->fm.op[o].enabled = 1;
  }

  if (memcmp(magic, "INS2", 4) == 0) {
    uint16_t iver = fur_rs(&r);
    ins->type = (uint8_t)fur_rs(&r);
    while (r.pos + 4 <= blk_end) {
      uint8_t f0 = fur_rc(&r), f1 = fur_rc(&r);
      uint16_t flen = fur_rs(&r);
      if (f0 == 'E' && f1 == 'N') break;
      uint32_t fend = (r.pos + flen <= blk_end) ? (r.pos + flen) : blk_end;
      if (f0 == 'N' && f1 == 'A') {
        fur_rstr(&r, ins->name, (int)sizeof(ins->name));
      } else if (f0 == 'F' && f1 == 'M') {
        uint8_t fl = fur_rc(&r);
        uint8_t op_cnt = fl & 0x0F;
        if (op_cnt > 4) op_cnt = 4;
        ins->fm.ops = op_cnt ? op_cnt : 4;
        static const uint8_t op_en_map[4] = { 0, 2, 1, 3 };
        uint8_t b0 = fur_rc(&r), b1 = fur_rc(&r), b2 = fur_rc(&r);
        ins->fm.alg = (b0 >> 4) & 7;
        ins->fm.fb  = b0 & 7;
        ins->fm.ams = (b1 >> 3) & 3;
        ins->fm.fms = b1 & 7;
        ins->fm.opll_preset = b2 & 0x1F;
        if (iver >= 224 && r.pos < fend) ins->fm.block = fur_rc(&r) & 0x0F;
        for (int o = 0; o < op_cnt && r.pos + 8 <= fend; o++) {
          uint8_t d0 = fur_rc(&r), d1 = fur_rc(&r), d2 = fur_rc(&r), d3 = fur_rc(&r);
          uint8_t d4 = fur_rc(&r), d5 = fur_rc(&r), d6 = fur_rc(&r), d7 = fur_rc(&r);
          fur_fm_op_t *op = &ins->fm.op[o];
          op->ksr  = (d0 >> 7) & 1;
          op->dt   = (d0 >> 4) & 7;
          op->mult = d0 & 15;
          op->sus  = (d1 >> 7) & 1;
          op->tl   = d1 & 127;
          op->rs   = (d2 >> 6) & 3;
          op->vib  = (d2 >> 5) & 1;
          op->ar   = d2 & 31;
          op->am   = (d3 >> 7) & 1;
          op->ksl  = (d3 >> 5) & 3;
          op->dr   = d3 & 31;
          op->egt  = (d4 >> 7) & 1;
          op->kvs  = (d4 >> 5) & 3;
          op->d2r  = d4 & 31;
          op->sl   = (d5 >> 4) & 15;
          op->rr   = d5 & 15;
          op->ssg  = d6 & 15;
          op->dt2  = (d7 >> 3) & 3;
          op->ws   = d7 & 7;
          if (op_cnt == 2) op->enabled = (fl >> (4 + o)) & 1;
          else op->enabled = (fl >> (4 + op_en_map[o])) & 1;
        }
      } else if (f0 == 'M' && f1 == 'A') {
        fur_parse_macro_list(&r, fend, ins, -1, iver, arena);
      } else if (f0 == 'O' && f1 >= '1' && f1 <= '4') {
        fur_parse_macro_list(&r, fend, ins, (int)(f1 - '1'), iver, arena);
      } else if (f0 == 'W' && f1 == 'S') {
        if (r.pos + 4 <= fend) {
          int32_t w0 = (int32_t)fur_ri(&r);
          if (w0 >= 0 && w0 < FUR_MAX_WAVES) ins->init_wave = (int16_t)w0;
        }
      } else if (f0 == 'G' && f1 == 'B') {
        uint8_t ep = fur_rc(&r);
        ins->gb_len = (ep >> 5) & 7;
        ins->gb_dir = (ep >> 4) & 1;
        ins->gb_vol = ep & 15;
        ins->gb_sound_len = fur_rc(&r);
        ins->gb_flags = fur_rc(&r);
      } else if (f0 == 'S' && f1 == 'M') {
        ins->init_sample = (int16_t)fur_rs(&r);
        ins->sm_flags = fur_rc(&r);
        fur_rc(&r); // waveform length
        if ((ins->sm_flags & 1) && r.pos < fend) {
          uint32_t entries = (iver >= 246) ? 180u : 120u;
          uint32_t avail = (fend - r.pos) / 4u;
          if (entries > avail) entries = avail;
          if (entries > 0) {
            ins->sm_map_note = (uint8_t *)fur_arena_alloc(arena, entries);
            ins->sm_map_smp  = (int16_t *)fur_arena_alloc(arena, entries * sizeof(int16_t));
            if (ins->sm_map_note && ins->sm_map_smp) {
              ins->sm_map_len = (uint8_t)entries;
              for (uint32_t e = 0; e < entries; e++) {
                uint16_t mn = fur_rs(&r);
                int16_t  ms = (int16_t)fur_rs(&r);
                if (iver < 246 && mn < 120) mn = (uint16_t)(mn + 60u); // C-0=0 -> C-0=60
                ins->sm_map_note[e] = (mn < 180u) ? (uint8_t)mn : 108u;
                ins->sm_map_smp[e]  = ms;
              }
            }
          }
        }
      } else if (f0 == 'L' && f1 == 'D') {
        ins->opl_drums_fixed = fur_rc(&r);
        ins->opl_kick_freq = fur_rs(&r);
        ins->opl_snare_freq = fur_rs(&r);
        ins->opl_tom_freq = fur_rs(&r);
      }
      r.pos = fend;
    }
    return ins;
  } else if (memcmp(magic, "INST", 4) == 0) {
    uint16_t iver = fur_rs(&r);
    if (iver == 0) iver = song_ver;
    ins->type = fur_rc(&r);
    fur_rc(&r); // reserved
    fur_rstr(&r, ins->name, (int)sizeof(ins->name));
    // FM data
    ins->fm.alg = fur_rc(&r);
    ins->fm.fb  = fur_rc(&r);
    ins->fm.fms = fur_rc(&r);
    ins->fm.ams = fur_rc(&r);
    ins->fm.ops = fur_rc(&r);
    if (ins->fm.ops != 2 && ins->fm.ops != 4) ins->fm.ops = 4;
    ins->fm.opll_preset = fur_rc(&r);
    fur_skip(&r, 2);
    for (int o = 0; o < 4; o++) {
      fur_fm_op_t *op = &ins->fm.op[o];
      op->am   = fur_rc(&r); op->ar   = fur_rc(&r); op->dr  = fur_rc(&r); op->mult = fur_rc(&r);
      op->rr   = fur_rc(&r); op->sl   = fur_rc(&r); op->tl  = fur_rc(&r); op->dt2  = fur_rc(&r);
      op->rs   = fur_rc(&r); op->dt   = fur_rc(&r); op->d2r = fur_rc(&r); op->ssg  = fur_rc(&r);
      fur_skip(&r, 2); // dam, dvb
      op->egt  = fur_rc(&r); op->ksl  = fur_rc(&r); op->sus = fur_rc(&r); op->vib  = fur_rc(&r);
      op->ws   = fur_rc(&r); op->ksr  = fur_rc(&r);
      op->enabled = (iver >= 114) ? fur_rc(&r) : (fur_rc(&r), 1);
      op->kvs     = (iver >= 115) ? fur_rc(&r) : (fur_rc(&r), 2);
      fur_skip(&r, 10);
    }
    // GB data
    ins->gb_vol = fur_rc(&r);
    ins->gb_dir = fur_rc(&r);
    ins->gb_len = fur_rc(&r);
    ins->gb_sound_len = fur_rc(&r);
    // C64 data (23 bytes)
    fur_skip(&r, 23);
    // Amiga data (16 bytes)
    ins->init_sample = (int16_t)fur_rs(&r);
    uint8_t am_mode = fur_rc(&r);
    ins->sm_flags = (ins->type == 4 || ins->init_sample >= 0) ? ((iver >= 82 && am_mode == 1) ? 4 : 2) : 0;
    fur_skip(&r, 13);
    // Standard macros: 8 lengths + 8 loops + 4 header bytes + 8 data arrays
    uint32_t mlen[8], mloop[8];
    for (int i = 0; i < 8; i++) mlen[i] = (i < 4 || iver >= 17) ? fur_ri(&r) : 0;
    for (int i = 0; i < 8; i++) mloop[i] = (i < 4 || iver >= 17) ? fur_ri(&r) : 0xFFFFFFFFu;
    uint8_t arp_mode = fur_rc(&r);
    fur_skip(&r, 3);
    static const int map8[8] = { FMAC_VOL, FMAC_ARP, FMAC_DUTY, FMAC_WAVE, FMAC_PITCH, FMAC_EX1, FMAC_EX2, FMAC_EX3 };
    for (int i = 0; i < 8; i++) {
      uint32_t n = mlen[i];
      if (n > 256) n = 256;
      if (n > 0 && fur_avail(&r, n * 4u)) {
        int32_t *vals = (int32_t *)fur_arena_alloc(arena, n * sizeof(int32_t));
        if (vals) {
          for (uint32_t k = 0; k < n; k++) {
            int32_t v = (int32_t)fur_ri(&r);
            if (i == 1 && iver < 31) v -= 12;
            if (i == 1 && iver < 112 && arp_mode) v |= 0x40000000;
            vals[k] = v;
          }
          fur_macro_t *m = &ins->mac[map8[i]];
          m->len = (uint16_t)n;
          m->loop = (mloop[i] < n) ? (uint8_t)mloop[i] : 0xFF;
          m->rel = 0xFF;
          m->speed = 1;
          m->val = vals;
        } else {
          fur_skip(&r, mlen[i] * 4u);
        }
      } else {
        fur_skip(&r, mlen[i] * 4u);
      }
    }
    return ins;
  }
  return NULL;
}

static fur_wave_t *fur_parse_wave(const uint8_t *buf, uint32_t len, uint32_t off, fur_arena_t *arena) {
  if (!off || off + 20 > len) return NULL;
  fur_rd_t r = { buf, len, off };
  uint8_t magic[4];
  for (int i = 0; i < 4; i++) magic[i] = fur_rc(&r);
  if (memcmp(magic, "WAVE", 4) != 0) return NULL;
  fur_ri(&r); // size
  fur_rstr(&r, NULL, 0);
  uint32_t w = fur_ri(&r);
  fur_ri(&r); // reserved
  uint32_t h = fur_ri(&r);
  if (w == 0 || w > 256 || h == 0 || h > 255 || !fur_avail(&r, w * 4u)) return NULL;
  fur_wave_t *wv = (fur_wave_t *)fur_arena_zalloc(arena, sizeof(fur_wave_t));
  if (!wv) return NULL;
  wv->width = (uint16_t)w;
  wv->height = (uint16_t)h;
  wv->data = (uint8_t *)fur_arena_alloc(arena, w);
  if (!wv->data) return NULL;
  for (uint32_t i = 0; i < w; i++) {
    uint32_t v = fur_ri(&r);
    if (v > h) v = h;
    wv->data[i] = (uint8_t)v;
  }
  return wv;
}

static fur_sample_t *fur_parse_sample(const uint8_t *buf, uint32_t len, uint32_t off,
                                      uint16_t song_ver, fur_arena_t *arena) {
  if (!off || off + 24 > len) return NULL;
  fur_rd_t r = { buf, len, off };
  uint8_t magic[4];
  for (int i = 0; i < 4; i++) magic[i] = fur_rc(&r);
  fur_ri(&r); // block size
  fur_sample_t *s = (fur_sample_t *)fur_arena_zalloc(arena, sizeof(fur_sample_t));
  if (!s) return NULL;
  s->loop_start = -1; s->loop_end = -1;

  if (memcmp(magic, "SMP2", 4) == 0) {
    fur_rstr(&r, NULL, 0);
    s->len = fur_ri(&r);
    uint32_t comp_rate = fur_ri(&r);
    s->c4_rate = fur_ri(&r);
    if (s->c4_rate == 0) s->c4_rate = comp_rate ? comp_rate : 8363u;
    s->depth = fur_rc(&r);
    s->loop_dir = fur_rc(&r);
    fur_skip(&r, 2); // flags, flags2
    s->loop_start = (int32_t)fur_ri(&r);
    s->loop_end = (int32_t)fur_ri(&r);
    fur_skip(&r, 16); // presence bitfields
    uint32_t bytes = (s->depth == 16) ? (s->len * 2u) :
                     ((s->depth == 4 || s->depth == 6) ? ((s->len + 1u) >> 1) : s->len);
    if ((s->depth == 8 || s->depth == 16) && s->len > 0 && fur_avail(&r, bytes)) {
      s->raw = r.buf + r.pos;
    } else if (s->depth == 6 && s->len > 0 && fur_avail(&r, bytes)) {
      // Decode Yamaha ADPCM-B (4-bit) into 8-bit signed PCM in SDRAM arena
      int8_t *pcm = (int8_t *)fur_arena_alloc(arena, s->len);
      if (pcm) {
        static const int16_t ymb_tab[8] = { 57, 57, 57, 57, 77, 102, 128, 153 };
        int32_t hist = 0, step = 127;
        const uint8_t *src = r.buf + r.pos;
        for (uint32_t i = 0; i < s->len; i++) {
          uint8_t nib = (i & 1u) ? (src[i >> 1] & 0x0Fu) : ((src[i >> 1] >> 4) & 0x0Fu);
          int32_t d = nib & 7;
          int32_t diff = ((1 + (d << 1)) * step) >> 3;
          hist = (nib & 8) ? (hist - diff) : (hist + diff);
          if (hist > 32767) hist = 32767; else if (hist < -32768) hist = -32768;
          step = (step * ymb_tab[d]) >> 6;
          if (step < 127) step = 127; else if (step > 24576) step = 24576;
          pcm[i] = (int8_t)(hist >> 8);
        }
        s->depth = 8;
        s->raw = (const uint8_t *)pcm;
      } else {
        s->len = 0;
      }
    } else if (s->depth == 4 && s->len > 0 && fur_avail(&r, bytes)) {
      // Decode QSound ADPCM (4-bit) into 8-bit signed PCM in SDRAM arena
      int8_t *pcm = (int8_t *)fur_arena_alloc(arena, s->len);
      if (pcm) {
        static const int16_t bs_tab[16] = {
          154, 154, 128, 102, 77, 58, 58, 58,
           58,  58,  58,  58, 77, 102, 128, 154
        };
        int32_t hist = 0, step = 10;
        const uint8_t *src = r.buf + r.pos;
        for (uint32_t i = 0; i < s->len; i++) {
          int8_t b = (int8_t)src[i >> 1];
          int8_t nib = (i & 1u) ? (int8_t)((int8_t)(b << 4) >> 4) : (int8_t)(b >> 4);
          int32_t an = nib < 0 ? -nib : nib;
          int32_t diff = ((1 + (an << 1)) * step) >> 1;
          hist += (nib <= 0) ? -diff : diff;
          if (hist > 32767) hist = 32767; else if (hist < -32768) hist = -32768;
          step = (step * bs_tab[8 + nib]) >> 6;
          if (step < 1) step = 1; else if (step > 2000) step = 2000;
          pcm[i] = (int8_t)(hist >> 8);
        }
        s->depth = 8;
        s->raw = (const uint8_t *)pcm;
      } else {
        s->len = 0;
      }
    } else {
      s->len = 0;
    }
    return s;
  } else if (memcmp(magic, "SMPL", 4) == 0) {
    fur_rstr(&r, NULL, 0);
    s->len = fur_ri(&r);
    uint32_t comp_rate = fur_ri(&r);
    fur_skip(&r, 4); // vol, pitch
    s->depth = fur_rc(&r);
    fur_rc(&r);
    uint16_t c4 = fur_rs(&r);
    s->c4_rate = (song_ver >= 32 && c4) ? (uint32_t)c4 : (comp_rate ? comp_rate : 8363u);
    s->loop_start = (song_ver >= 19) ? (int32_t)fur_ri(&r) : (fur_ri(&r), -1);
    s->loop_end = (s->loop_start >= 0) ? (int32_t)s->len : -1;
    uint32_t bytes = (song_ver < 58 || s->depth == 16) ? (s->len * 2u) : s->len;
    if (song_ver < 58) s->depth = 16;
    if ((s->depth == 8 || s->depth == 16) && s->len > 0 && fur_avail(&r, bytes)) {
      s->raw = r.buf + r.pos;
    } else {
      s->len = 0;
    }
    return s;
  }
  return NULL;
}

static void fur_parse_pattern(const uint8_t *buf, uint32_t len, uint32_t off,
                              fur_song_t *song, fur_arena_t *arena) {
  if (!off || off + 12 > len) return;
  fur_rd_t r = { buf, len, off };
  uint8_t magic[4];
  for (int i = 0; i < 4; i++) magic[i] = fur_rc(&r);
  fur_ri(&r); // block size

  if (memcmp(magic, "PATN", 4) == 0) {
    uint8_t subs = fur_rc(&r);
    uint8_t ch   = fur_rc(&r);
    uint16_t pidx = fur_rs(&r);
    if (subs != 0 || ch >= song->nch || pidx >= FUR_MAX_PATS) return;
    fur_rstr(&r, NULL, 0); // pattern name

    fur_cell_t *cells = (fur_cell_t *)fur_arena_alloc(arena, (uint32_t)song->pat_len * sizeof(fur_cell_t));
    if (!cells) return;
    for (uint32_t i = 0; i < song->pat_len; i++) {
      cells[i].note = FUR_NOTE_NONE;
      cells[i].ins = 255;
      cells[i].vol = 255;
      cells[i].nfx = 0;
    }

    for (uint32_t row = 0; row < song->pat_len && r.pos < r.len; row++) {
      uint8_t mask = fur_rc(&r);
      if (mask == 0xFF) break;
      if (mask & 0x80) {
        row += (uint32_t)(mask & 0x7F) + 1u;
        continue;
      }
      uint16_t emask = 0;
      if (mask & 32) emask |= (uint16_t)fur_rc(&r);
      if (mask & 64) emask |= (uint16_t)((uint16_t)fur_rc(&r) << 8);
      if (mask & 8)  emask |= 1u;
      if (mask & 16) emask |= 2u;

      fur_cell_t *c = &cells[row];
      if (mask & 1) {
        uint8_t nv = fur_rc(&r);
        if (nv == 183) { fur_skip(&r, 4); c->note = FUR_NOTE_NONE; }
        else if (nv <= 182) c->note = nv;
      }
      if (mask & 2) c->ins = fur_rc(&r);
      if (mask & 4) c->vol = fur_rc(&r);

      uint8_t fx_raw[8], val_raw[8];
      uint8_t has_fx[8];
      for (int k = 0; k < 8; k++) { fx_raw[k] = 0xFF; val_raw[k] = 0; has_fx[k] = 0; }
      for (int k = 0; k < 16; k++) {
        if (emask & (1u << k)) {
          uint8_t b = fur_rc(&r);
          if ((k & 1) == 0) { fx_raw[k >> 1] = b; has_fx[k >> 1] = 1; }
          else { val_raw[k >> 1] = b; }
        }
      }
      for (int k = 0; k < 8 && c->nfx < FUR_MAX_FX; k++) {
        if (has_fx[k]) {
          c->fx[c->nfx] = fx_raw[k];
          c->val[c->nfx] = val_raw[k];
          c->nfx++;
        }
      }
    }
    song->pats[ch][pidx] = cells;
  } else if (memcmp(magic, "PATR", 4) == 0) {
    uint16_t ch = fur_rs(&r);
    uint16_t pidx = fur_rs(&r);
    uint16_t subs = (song->version >= 95) ? fur_rs(&r) : (fur_rs(&r), 0);
    fur_rs(&r); // reserved
    if (subs != 0 || ch >= song->nch || pidx >= FUR_MAX_PATS) return;

    fur_cell_t *cells = (fur_cell_t *)fur_arena_alloc(arena, (uint32_t)song->pat_len * sizeof(fur_cell_t));
    if (!cells) return;
    int ecols = song->eff_cols[ch];
    if (ecols < 1) ecols = 1;
    if (ecols > 8) ecols = 8;

    for (uint32_t row = 0; row < song->pat_len; row++) {
      fur_cell_t *c = &cells[row];
      c->note = FUR_NOTE_NONE; c->ins = 255; c->vol = 255; c->nfx = 0;
      int16_t note = (int16_t)fur_rs(&r);
      int16_t oct  = (int16_t)fur_rs(&r);
      int16_t ins  = (int16_t)fur_rs(&r);
      int16_t vol  = (int16_t)fur_rs(&r);
      if (note == 100) c->note = FUR_NOTE_OFF;
      else if (note == 101) c->note = FUR_NOTE_REL;
      else if (note == 102) c->note = FUR_NOTE_MACRO_REL;
      else if (note != 0 || oct != 0) {
        int8_t soct = (int8_t)(oct & 0xFF);
        int n = (int)soct * 12 + (int)note + 60;
        if (note == 12) n = ((int)soct + 1) * 12 + 60;
        if (n < 0) n = 0;
        if (n > 179) n = 179;
        c->note = (uint8_t)n;
      }
      if (ins >= 0 && ins < 255) c->ins = (uint8_t)ins;
      if (vol >= 0 && vol < 255) c->vol = (uint8_t)vol;
      for (int k = 0; k < ecols; k++) {
        int16_t fx = (int16_t)fur_rs(&r);
        int16_t fv = (int16_t)fur_rs(&r);
        if (fx >= 0 && c->nfx < FUR_MAX_FX) {
          c->fx[c->nfx] = (uint8_t)fx;
          c->val[c->nfx] = (fv >= 0) ? (uint8_t)fv : 0;
          c->nfx++;
        }
      }
    }
    song->pats[ch][pidx] = cells;
  }
}

static void fur_add_chip(fur_song_t *song, uint16_t sys_id, uint8_t forced_nch) {
  if (song->nchips >= FUR_MAX_CHIPS) return;
  uint8_t kind = 0, nch = 0, drums = 0, ext = 0;
  uint32_t clk = 0;
  fur_classify_chip(sys_id, &kind, &nch, &clk, &drums, &ext);
  if (forced_nch > 0) nch = forced_nch;
  if (nch == 0) return;

  fur_chip_t *c = &song->chips[song->nchips];
  memset(c, 0, sizeof(*c));
  c->sys_id = sys_id;
  c->kind = kind;
  c->nch = nch;
  c->ch_base = song->file_nch;
  c->is_drums = drums;
  c->is_ext = ext;
  c->clock = clk;

  for (uint8_t k = 0; k < nch; k++) {
    uint32_t gch = (uint32_t)song->file_nch + k;
    if (gch < FUR_MAX_CH) {
      song->ch_chip[gch] = song->nchips;
      song->ch_sub[gch] = k;
    }
  }
  song->file_nch = (uint8_t)((song->file_nch + nch <= 255) ? (song->file_nch + nch) : 255);
  song->nchips++;
}

static int fur_parse_song(const uint8_t *buf, uint32_t len, fur_song_t *song, fur_arena_t *arena) {
  memset(song, 0, sizeof(*song));
  if (!buf || len < 36 || memcmp(buf, "-Furnace module-", 16) != 0) return -1;
  song->version = fur_u16(buf + 16);
  uint32_t info_ptr = fur_u32(buf + 20);
  if (info_ptr + 8 > len) return -2;

  song->hz_x100 = 6000u;
  song->tuning_x100 = 44000u;
  song->vtempo_n = 150;
  song->vtempo_d = 150;
  song->speed_len = 1;
  song->speeds[0] = 6;
  song->linear_pitch = 2;

  // Temporary pointer arrays stored in arena (small)
  uint32_t *ins_ptrs = NULL, *wave_ptrs = NULL, *smp_ptrs = NULL, *pat_ptrs = NULL;
  uint32_t *flag_ptrs = NULL, *sub_ptrs = NULL;
  uint32_t n_ins = 0, n_wave = 0, n_smp = 0, n_pat = 0, n_flag = 0, n_sub = 0;

  fur_rd_t r = { buf, len, info_ptr };
  uint8_t magic[4];
  for (int i = 0; i < 4; i++) magic[i] = fur_rc(&r);
  fur_ri(&r); // block size

  if (memcmp(magic, "INF2", 4) == 0) {
    // Modern INF2 format (>= v240)
    fur_rstr(&r, song->title, (int)sizeof(song->title));
    fur_rstr(&r, song->author, (int)sizeof(song->author));
    fur_rstr(&r, song->sys_name, (int)sizeof(song->sys_name));
    fur_rstr(&r, NULL, 0); // category
    fur_rstr(&r, NULL, 0); fur_rstr(&r, NULL, 0); fur_rstr(&r, NULL, 0); fur_rstr(&r, NULL, 0);
    {
      uint32_t tun = fur_f32_x100(r.buf + r.pos);
      if (tun >= 30000u && tun <= 60000u) song->tuning_x100 = tun;
    }
    fur_skip(&r, 4 + 1 + 4); // tuning, autoSystem, masterVol
    uint16_t tot_ch = fur_rs(&r);
    uint16_t n_sys = fur_rs(&r);
    if (n_sys == 0 || tot_ch == 0) return -3;
    for (uint16_t i = 0; i < n_sys; i++) {
      uint16_t sid = fur_rs(&r);
      uint16_t sch = fur_rs(&r);
      fur_skip(&r, 12); // vol, pan, panFR
      fur_add_chip(song, sid, (uint8_t)(sch > 64 ? 64 : sch));
    }
    song->nch = (song->file_nch > FUR_MAX_CH) ? FUR_MAX_CH : song->file_nch;
    // Patchbay
    uint32_t pconns = fur_ri(&r);
    fur_skip(&r, pconns * 4u + 1u);
    // Song elements
    while (r.pos < r.len) {
      uint8_t et = fur_rc(&r);
      if (et == 0) break;
      uint32_t cnt = fur_ri(&r);
      if (cnt > 65536 || !fur_avail(&r, cnt * 4u)) break;
      uint32_t *arr = (uint32_t *)fur_arena_alloc(arena, cnt * 4u);
      for (uint32_t i = 0; i < cnt; i++) {
        uint32_t p = fur_ri(&r);
        if (arr) arr[i] = p;
      }
      if (et == 1) { sub_ptrs = arr; n_sub = cnt; }
      else if (et == 2) { flag_ptrs = arr; n_flag = cnt; }
      else if (et == 4) { ins_ptrs = arr; n_ins = cnt; }
      else if (et == 5) { wave_ptrs = arr; n_wave = cnt; }
      else if (et == 6) { smp_ptrs = arr; n_smp = cnt; }
      else if (et == 7) { pat_ptrs = arr; n_pat = cnt; }
    }
    // Parse first subsong (SNG2)
    if (!sub_ptrs || n_sub == 0 || sub_ptrs[0] + 16 > len) return -4;
    fur_rd_t sr = { buf, len, sub_ptrs[0] };
    uint8_t sm[4]; for (int i = 0; i < 4; i++) sm[i] = fur_rc(&sr);
    if (memcmp(sm, "SNG2", 4) != 0) return -5;
    fur_ri(&sr);
    uint32_t hz = fur_f32_x100(sr.buf + sr.pos); fur_skip(&sr, 4);
    if (hz >= 1000 && hz <= 40000) song->hz_x100 = hz;
    fur_skip(&sr, 2); // arpLen, effectDivider
    song->pat_len = fur_rs(&sr);
    song->orders_len = fur_rs(&sr);
    fur_skip(&sr, 2); // hlA, hlB
    song->vtempo_n = fur_rs(&sr);
    song->vtempo_d = fur_rs(&sr);
    song->speed_len = fur_rc(&sr);
    if (song->speed_len < 1 || song->speed_len > 16) song->speed_len = 1;
    for (int i = 0; i < 16; i++) song->speeds[i] = fur_rs(&sr);
    fur_rstr(&sr, NULL, 0); // subsong name
    fur_rstr(&sr, NULL, 0); // subsong comment
    if (song->pat_len == 0 || song->pat_len > FUR_MAX_ROWS) song->pat_len = 64;
    if (song->orders_len == 0 || song->orders_len > FUR_MAX_ORDERS) return -6;
    for (uint32_t ch = 0; ch < song->file_nch; ch++) {
      for (uint32_t o = 0; o < song->orders_len; o++) {
        uint8_t v = fur_rc(&sr);
        if (ch < FUR_MAX_CH) song->orders[ch][o] = v;
      }
    }
    for (uint32_t ch = 0; ch < song->file_nch; ch++) {
      uint8_t ec = fur_rc(&sr);
      if (ch < FUR_MAX_CH) song->eff_cols[ch] = ec ? ec : 1;
    }
  } else if (memcmp(magic, "INFO", 4) == 0) {
    // Legacy INFO format (< v240)
    song->time_base = fur_rc(&r);
    uint8_t sp1 = fur_rc(&r);
    uint8_t sp2 = fur_rc(&r);
    song->speed_len = (sp1 != sp2 && sp2 > 0) ? 2 : 1;
    song->speeds[0] = sp1 ? sp1 : 6;
    song->speeds[1] = sp2 ? sp2 : song->speeds[0];
    fur_rc(&r); // arpLen
    uint32_t hz = fur_f32_x100(r.buf + r.pos); fur_skip(&r, 4);
    if (hz >= 1000 && hz <= 40000) song->hz_x100 = hz;
    song->pat_len = fur_rs(&r);
    song->orders_len = fur_rs(&r);
    fur_skip(&r, 2); // hlA, hlB
    n_ins = fur_rs(&r);
    n_wave = fur_rs(&r);
    n_smp = fur_rs(&r);
    n_pat = fur_ri(&r);

    uint8_t raw_sys[32];
    for (int i = 0; i < 32; i++) raw_sys[i] = fur_rc(&r);
    fur_skip(&r, 32 + 32); // chip vol, chip pan
    uint32_t raw_flags[32];
    for (int i = 0; i < 32; i++) raw_flags[i] = fur_ri(&r);

    int raw_nchips = 0;
    for (int i = 0; i < 32 && raw_sys[i] != 0; i++) {
      uint8_t sid = raw_sys[i];
      // Flatten legacy compound systems (exact format.md lines 298-314!)
      if (sid == 0x02) { fur_add_chip(song, 0x83, 6); fur_add_chip(song, 0x03, 4); }
      else if (sid == 0x42) { fur_add_chip(song, 0xA0, 9); fur_add_chip(song, 0x03, 4); }
      else if (sid == 0x43) { fur_add_chip(song, 0x03, 4); fur_add_chip(song, 0x89, 9); }
      else if (sid == 0x46) { fur_add_chip(song, 0x06, 5); fur_add_chip(song, 0x9D, 6); }
      else if (sid == 0x08) { fur_add_chip(song, 0x82, 8); fur_add_chip(song, 0x9B, 5); }
      else if (sid == 0x09) { fur_add_chip(song, 0xA5, 13); }
      else if (sid == 0x49) { fur_add_chip(song, 0xA6, 16); }
      else if (sid == 0xA9) { fur_add_chip(song, 0x9B, 5); }
      else { fur_add_chip(song, sid, 0); }
      raw_nchips++;
    }
    if (song->nchips == 0 || song->file_nch == 0) return -3;
    song->nch = (song->file_nch > FUR_MAX_CH) ? FUR_MAX_CH : song->file_nch;

    if (song->version >= 119) {
      flag_ptrs = (uint32_t *)fur_arena_alloc(arena, (uint32_t)raw_nchips * 4u);
      if (flag_ptrs) {
        for (int i = 0; i < raw_nchips; i++) flag_ptrs[i] = raw_flags[i];
        n_flag = (uint32_t)raw_nchips;
      }
    }

    fur_rstr(&r, song->title, (int)sizeof(song->title));
    fur_rstr(&r, song->author, (int)sizeof(song->author));
    {
      uint32_t tun = fur_f32_x100(r.buf + r.pos);
      if (tun >= 30000u && tun <= 60000u) song->tuning_x100 = tun;
    }
    fur_skip(&r, 4); // A-4 tuning
    // 20 compatibility flag bytes
    fur_rc(&r); // limit slides
    uint8_t lp = fur_rc(&r);
    if (song->version >= 36) song->linear_pitch = lp;
    fur_skip(&r, 18);

    // Pointers to instruments, wavetables, samples, patterns
    if (n_ins > FUR_MAX_INS) n_ins = FUR_MAX_INS;
    if (n_ins > 0) {
      ins_ptrs = (uint32_t *)fur_arena_alloc(arena, n_ins * 4u);
      for (uint32_t i = 0; i < n_ins; i++) { uint32_t p = fur_ri(&r); if (ins_ptrs) ins_ptrs[i] = p; }
    }
    if (n_wave > 0) {
      wave_ptrs = (uint32_t *)fur_arena_alloc(arena, n_wave * 4u);
      for (uint32_t i = 0; i < n_wave; i++) { uint32_t p = fur_ri(&r); if (wave_ptrs) wave_ptrs[i] = p; }
    }
    if (n_smp > 0) {
      smp_ptrs = (uint32_t *)fur_arena_alloc(arena, n_smp * 4u);
      for (uint32_t i = 0; i < n_smp; i++) { uint32_t p = fur_ri(&r); if (smp_ptrs) smp_ptrs[i] = p; }
    }
    if (n_pat > 0 && n_pat < 65536) {
      pat_ptrs = (uint32_t *)fur_arena_alloc(arena, n_pat * 4u);
      for (uint32_t i = 0; i < n_pat; i++) { uint32_t p = fur_ri(&r); if (pat_ptrs) pat_ptrs[i] = p; }
    }

    if (song->pat_len == 0 || song->pat_len > FUR_MAX_ROWS) song->pat_len = 64;
    if (song->orders_len == 0 || song->orders_len > FUR_MAX_ORDERS) return -6;
    for (uint32_t ch = 0; ch < song->file_nch; ch++) {
      for (uint32_t o = 0; o < song->orders_len; o++) {
        uint8_t v = fur_rc(&r);
        if (ch < FUR_MAX_CH) song->orders[ch][o] = v;
      }
    }
    for (uint32_t ch = 0; ch < song->file_nch; ch++) {
      uint8_t ec = fur_rc(&r);
      if (ch < FUR_MAX_CH) song->eff_cols[ch] = ec ? ec : 1;
    }
    // Parse optional trailing INFO metadata (virtual tempo, speed pattern >= 139)
    if (song->version >= 39) {
      fur_skip(&r, (uint32_t)song->file_nch * 2u); // hide + collapse
      for (uint32_t ch = 0; ch < song->file_nch; ch++) fur_rstr(&r, NULL, 0);
      for (uint32_t ch = 0; ch < song->file_nch; ch++) fur_rstr(&r, NULL, 0);
      fur_rstr(&r, NULL, 0); // comment
    }
    if (song->version >= 59) fur_skip(&r, 4); // masterVol
    if (song->version >= 70) fur_skip(&r, 28); // extended compat flags (28 bytes)
    if (song->version >= 96) {
      song->vtempo_n = fur_rs(&r);
      song->vtempo_d = fur_rs(&r);
    }
    if (song->version >= 95) {
      fur_rstr(&r, NULL, 0); fur_rstr(&r, NULL, 0);
      uint8_t add_subs = fur_rc(&r);
      fur_skip(&r, 3u + (uint32_t)add_subs * 4u);
    }
    if (song->version >= 103) {
      fur_rstr(&r, song->sys_name, (int)sizeof(song->sys_name));
      fur_rstr(&r, NULL, 0);
      fur_rstr(&r, NULL, 0); fur_rstr(&r, NULL, 0); fur_rstr(&r, NULL, 0); fur_rstr(&r, NULL, 0);
    }
    if (song->version >= 135) {
      fur_skip(&r, (uint32_t)raw_nchips * 12u); // extra chip settings
      uint32_t pconns = fur_ri(&r);
      fur_skip(&r, pconns * 4u);
      if (song->version >= 136) fur_rc(&r); // auto patchbay
    }
    if (song->version >= 138) fur_skip(&r, 8); // compat flags 2
    if (song->version >= 139 && fur_avail(&r, 17)) {
      uint8_t sl = fur_rc(&r);
      if (sl >= 1 && sl <= 16) {
        song->speed_len = sl;
        for (int i = 0; i < 16; i++) song->speeds[i] = fur_rc(&r);
      } else {
        fur_skip(&r, 16);
      }
    }
    // Apply timeBase multiplier for < 240
    if (song->time_base > 0) {
      for (int i = 0; i < song->speed_len; i++) {
        song->speeds[i] = (uint16_t)(song->speeds[i] * ((uint16_t)song->time_base + 1u));
      }
    }
  } else {
    return -2;
  }

  if (song->vtempo_n == 0) song->vtempo_n = 150;
  if (song->vtempo_d == 0) song->vtempo_d = 150;
  if (song->speeds[0] == 0) song->speeds[0] = 6;

  // Read FLAG blocks
  for (uint32_t i = 0; i < n_flag && i < song->nchips; i++) {
    uint32_t fp = flag_ptrs[i];
    if (fp && fp + 9 <= len && memcmp(buf + fp, "FLAG", 4) == 0) {
      fur_rd_t fr = { buf, len, fp + 8u };
      char fbuf[256];
      int o = 0;
      while (fr.pos < fr.len && o < 255) {
        uint8_t c = fr.buf[fr.pos++];
        if (c == 0) break;
        fbuf[o++] = (char)c;
      }
      fbuf[o] = 0;
      fur_apply_chip_flags(&song->chips[i], fbuf);
    }
  }

  // Parse instruments, wavetables, samples, patterns
  song->nins = (uint16_t)(n_ins > FUR_MAX_INS ? FUR_MAX_INS : n_ins);
  for (uint32_t i = 0; i < song->nins; i++) {
    song->ins[i] = fur_parse_inst(buf, len, ins_ptrs[i], song->version, arena);
  }
  song->nwaves = (uint16_t)(n_wave > FUR_MAX_WAVES ? FUR_MAX_WAVES : n_wave);
  for (uint32_t i = 0; i < song->nwaves; i++) {
    song->waves[i] = fur_parse_wave(buf, len, wave_ptrs[i], arena);
  }
  song->nsamples = (uint16_t)(n_smp > FUR_MAX_SAMPLES ? FUR_MAX_SAMPLES : n_smp);
  for (uint32_t i = 0; i < song->nsamples; i++) {
    song->samples[i] = fur_parse_sample(buf, len, smp_ptrs[i], song->version, arena);
  }
  for (uint32_t i = 0; i < n_pat; i++) {
    fur_parse_pattern(buf, len, pat_ptrs[i], song, arena);
  }

  // Verify at least one supported chip exists
  int supported = 0;
  for (int i = 0; i < song->nchips; i++) {
    if (song->chips[i].kind != FCHIP_NONE) supported++;
  }
  if (!supported) return -7;
  return 0;
}
