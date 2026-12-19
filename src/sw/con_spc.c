// Super Nintendo (.spc) console backend:
// Full SPC700 CPU (1.024 MHz, all 256 opcodes, 3 hardware timers) +
// S-DSP (32 kHz -> 24 kHz exact 4:3, 8-ch BRR ADPCM, 4-pt Gaussian interp,
// ADSR/GAIN envelopes, Pitch Mod, LFSR Noise, 8-tap Echo FIR in 64 KB ARAM).
#include <string.h>
#include <stdint.h>
#include "con_fpga.h"

#define SP_C 0x01u
#define SP_Z 0x02u
#define SP_I 0x04u
#define SP_H 0x08u
#define SP_B 0x10u
#define SP_P 0x20u
#define SP_V 0x40u
#define SP_N 0x80u

// S-DSP rate table scaled by 3/4 for native 24 kHz S-DSP (exact SNES envelope timing!)
static const uint16_t dsp_rate_24k[32] = {
     0, 1536, 1152,  960,  768,  576,  480,  384,
   288,  240,  192,  144,  120,   96,   72,   60,
    48,   36,   30,   24,   18,   15,   12,    9,
     8,    6,    5,    4,    3,    2,    2,    1
};

static const uint8_t spc_ipl[64] = {
  0xCD,0xEF,0xBD,0xE8,0x00,0xC6,0x1D,0xD0,0xFC,0x8F,0xAA,0xF4,0x8F,0xBB,0xF5,0x78,
  0xCC,0xF4,0xD0,0xFB,0x2F,0x19,0xEB,0xF4,0xD0,0xFC,0x7E,0xF4,0xD0,0x0B,0xE4,0xF5,
  0xCB,0xF4,0xD7,0x00,0xFC,0xD0,0xF3,0xAB,0x01,0x10,0xEF,0x7E,0xF4,0x10,0xEB,0xBA,
  0xF6,0xDA,0x00,0xBA,0xF4,0xC4,0xF4,0xDD,0x5D,0xD0,0xDB,0x1F,0x00,0x00,0xC0,0xFF
};

typedef struct {
  int16_t  blk[17];    // blk[0]=prev last sample, blk[1..16]=16 decoded BRR samples (0..15 interp, zero &15!)
  int16_t  p1, p2;     // BRR filter history
  uint16_t brr_addr;   // next 9-byte BRR block address in ARAM
  uint8_t  brr_hdr;    // header of currently playing block (bit0=END, bit1=LOOP)
  uint8_t  end_stop;   // 1 if current block is END+!LOOP (stop after playing its 16 samples!)
  uint32_t interp_pos; // 16.12 fixed point sample phase inside current 16-sample block (0..0xFFFF)
  int32_t  env;        // 0..2047
  uint16_t env_cnt;    // countdown for envelope rate (zero division!)
  uint8_t  env_mode;   // 0=Release, 1=Attack, 2=Decay, 3=Sustain
  uint8_t  kon_delay;
  int16_t  out;        // last mono sample for PMON
  uint8_t  vu;
} dsp_voice_t;

static struct {
  uint8_t  a, x, y, sp, psw;
  uint16_t pc;
  int32_t  cyc;
} SPC;

static struct {
  uint8_t  ctrl;       // $F1
  uint8_t  dsp_addr;   // $F2
  uint8_t  port_in[4]; // $F4..$F7
  uint8_t  extra_ram[64];
  // 3 Hardware Timers (T0/T1 = 128 cyc, T2 = 16 cyc)
  uint8_t  tmr_target[3];
  uint8_t  tmr_stage[3];
  uint8_t  tmr_out[3];
  int32_t  tmr_cyc[3];
  int32_t  tmr_last_cyc;
  int32_t  cyc_rem;
  uint8_t  poll_zeros;
} SIO;

static struct {
  uint8_t     reg[128];
  dsp_voice_t v[8];
  uint16_t    noise_cnt;
  int16_t     noise;
  // 8-tap Echo FIR
  int16_t     echo_hist_l[8], echo_hist_r[8];
  int         echo_hpos;
  uint32_t    echo_off, echo_len;
  int16_t     pmon_buf[CON_BLK];
  int32_t     lp_l, lp_r;
} DSP;

static uint32_t SPC_samps_played, SPC_total_samps;
static uint8_t  SPC_active;

static inline int16_t clamp16(int32_t v) { return (v > 32767) ? 32767 : (v < -32768) ? -32768 : (int16_t)v; }
static inline int16_t clamp15(int32_t v) { return (v > 16383) ? 16383 : (v < -16384) ? -16384 : (int16_t)v; }

// ---- S-DSP Full 16-Sample BRR Block Decoder (4x fewer calls, lifted filter, zero ring modulo!) ----
static inline int16_t brr_clip15(int32_t s) {
  if (s > 32767) s = 32767; else if (s < -32768) s = -32768;
  return (int16_t)((int16_t)(s << 1) >> 1);
}

static void dsp_decode_brr_16(dsp_voice_t *v) {
  uint16_t addr = v->brr_addr;
  uint8_t hdr = con_ram[addr];
  v->brr_hdr = hdr;
  v->end_stop = (uint8_t)((hdr & 3u) == 1u);
  int shift  = hdr >> 4;
  int filter = (hdr >> 2) & 3;
  int32_t p1 = v->p1;
  int32_t p2 = v->p2;
  int16_t * const dst = v->blk;
  dst[0] = (int16_t)p1; // seamless boundary interpolation from previous block's last sample!

  const uint8_t * const ram = con_ram;
  if (filter == 0) {
    for (int bi = 0; bi < 8; bi++) {
      uint8_t b = ram[(uint16_t)(addr + 1u + bi)];
      int32_t n0 = (int8_t)b >> 4;
      int32_t n1 = (int8_t)(b << 4) >> 4;
      int16_t s0 = (shift <= 12) ? (int16_t)((n0 << shift) >> 1) : (int16_t)(n0 < 0 ? -2048 : 0);
      int16_t s1 = (shift <= 12) ? (int16_t)((n1 << shift) >> 1) : (int16_t)(n1 < 0 ? -2048 : 0);
      dst[1 + bi * 2] = s0;
      dst[2 + bi * 2] = s1;
      p2 = s0; p1 = s1;
    }
  } else if (filter == 1) {
    for (int bi = 0; bi < 8; bi++) {
      uint8_t b = ram[(uint16_t)(addr + 1u + bi)];
      int32_t n0 = (int8_t)b >> 4;
      int32_t n1 = (int8_t)(b << 4) >> 4;
      int32_t s0 = (shift <= 12) ? ((n0 << shift) >> 1) : (n0 < 0 ? -2048 : 0);
      s0 = brr_clip15(s0 + p1 + ((-p1) >> 4));
      dst[1 + bi * 2] = (int16_t)s0;
      p2 = p1; p1 = s0;
      int32_t s1 = (shift <= 12) ? ((n1 << shift) >> 1) : (n1 < 0 ? -2048 : 0);
      s1 = brr_clip15(s1 + p1 + ((-p1) >> 4));
      dst[2 + bi * 2] = (int16_t)s1;
      p2 = p1; p1 = s1;
    }
  } else if (filter == 2) {
    for (int bi = 0; bi < 8; bi++) {
      uint8_t b = ram[(uint16_t)(addr + 1u + bi)];
      int32_t n0 = (int8_t)b >> 4;
      int32_t n1 = (int8_t)(b << 4) >> 4;
      int32_t s0 = (shift <= 12) ? ((n0 << shift) >> 1) : (n0 < 0 ? -2048 : 0);
      s0 = brr_clip15(s0 + (p1 << 1) + ((-((p1 << 1) + p1)) >> 5) - p2 + (p2 >> 4));
      dst[1 + bi * 2] = (int16_t)s0;
      p2 = p1; p1 = s0;
      int32_t s1 = (shift <= 12) ? ((n1 << shift) >> 1) : (n1 < 0 ? -2048 : 0);
      s1 = brr_clip15(s1 + (p1 << 1) + ((-((p1 << 1) + p1)) >> 5) - p2 + (p2 >> 4));
      dst[2 + bi * 2] = (int16_t)s1;
      p2 = p1; p1 = s1;
    }
  } else {
    for (int bi = 0; bi < 8; bi++) {
      uint8_t b = ram[(uint16_t)(addr + 1u + bi)];
      int32_t n0 = (int8_t)b >> 4;
      int32_t n1 = (int8_t)(b << 4) >> 4;
      int32_t s0 = (shift <= 12) ? ((n0 << shift) >> 1) : (n0 < 0 ? -2048 : 0);
      s0 = brr_clip15(s0 + (p1 << 1) + ((-(p1 * 13)) >> 6) - p2 + ((p2 + (p2 << 1)) >> 4));
      dst[1 + bi * 2] = (int16_t)s0;
      p2 = p1; p1 = s0;
      int32_t s1 = (shift <= 12) ? ((n1 << shift) >> 1) : (n1 < 0 ? -2048 : 0);
      s1 = brr_clip15(s1 + (p1 << 1) + ((-(p1 * 13)) >> 6) - p2 + ((p2 + (p2 << 1)) >> 4));
      dst[2 + bi * 2] = (int16_t)s1;
      p2 = p1; p1 = s1;
    }
  }
  v->p1 = (int16_t)p1;
  v->p2 = (int16_t)p2;
}

static void dsp_start_voice(int ch) {
  dsp_voice_t *v = &DSP.v[ch];
  uint8_t srcn = DSP.reg[ch * 16 + 4];
  uint16_t dir = (uint16_t)(((uint16_t)DSP.reg[0x5D] << 8) + (uint16_t)srcn * 4u);
  v->brr_addr = (uint16_t)con_ram[dir] | ((uint16_t)con_ram[(uint16_t)(dir + 1u)] << 8);
  v->p1 = 0;
  v->p2 = 0;
  v->end_stop = 0;
  dsp_decode_brr_16(v);
  v->interp_pos = 0;
  v->env = 0;
  v->env_cnt = 0;
  v->env_mode = 1; // Attack
  v->kon_delay = 0;
  DSP.reg[0x7C] &= (uint8_t)~(1u << ch); // clear ENDX bit
}

static inline int dsp_cnt_tick(uint16_t *cnt, int rate) {
  if (rate <= 0) return 0;
  if (rate >= 31) return 1;
  if (*cnt == 0) { *cnt = (uint16_t)(dsp_rate_24k[rate] - 1u); return 1; }
  (*cnt)--;
  return 0;
}

static void dsp_write(uint8_t r, uint8_t v) {
  if (r >= 128u) return;
  if (r == 0x7Cu) { DSP.reg[0x7C] = 0; return; } // ENDX write clears all bits
  DSP.reg[r] = v;
  if (r == 0x4Cu) { // KON
    for (int c = 0; c < 8; c++) if (v & (1u << c)) dsp_start_voice(c);
  } else if (r == 0x5Cu) { // KOFF
    for (int c = 0; c < 8; c++) if (v & (1u << c)) DSP.v[c].env_mode = 0;
  } else if (r == 0x7Du) { // EDL (full 24 kHz echo: 1536 bytes = 384 frames = exact 16 ms per step)
    DSP.echo_len = (uint32_t)(v & 0x0Fu) * 1536u;
    if (DSP.echo_len == 0) DSP.echo_len = 4u;
  }
}

__attribute__((noinline))
static int dsp_adv_brr_block(dsp_voice_t *v, int c, const uint8_t *vr) {
  if (v->brr_hdr & 1u) {
    DSP.reg[0x7C] |= (uint8_t)(1u << c);
    if (v->brr_hdr & 2u) {
      uint16_t dir = (uint16_t)(((uint16_t)DSP.reg[0x5D] << 8) + (uint16_t)vr[4] * 4u + 2u);
      v->brr_addr = (uint16_t)con_ram[dir] | ((uint16_t)con_ram[(uint16_t)(dir + 1u)] << 8);
    } else {
      memset(v->blk, 0, sizeof(v->blk));
      return 1; // END without LOOP -> stop voice
    }
  } else {
    v->brr_addr = (uint16_t)(v->brr_addr + 9u);
  }
  dsp_decode_brr_16(v);
  return 0;
}

__attribute__((noinline))
static void dsp_render_24k(int32_t *bl, int32_t *br, int n) {
  int32_t main_l[CON_BLK], main_r[CON_BLK];
  int32_t echo_l[CON_BLK], echo_r[CON_BLK];
  memset(main_l, 0, (size_t)n * sizeof(int32_t));
  memset(main_r, 0, (size_t)n * sizeof(int32_t));

  uint8_t pmon = DSP.reg[0x2D];
  uint8_t non  = DSP.reg[0x3D];
  uint8_t eon  = DSP.reg[0x4D];
  int echo_wr_en = !(DSP.reg[0x6C] & 0x20u);
  int echo_on = (DSP.reg[0x2C] != 0 || DSP.reg[0x3C] != 0 || echo_wr_en);
  if (echo_on) {
    memset(echo_l, 0, (size_t)n * sizeof(int32_t));
    memset(echo_r, 0, (size_t)n * sizeof(int32_t));
  }

  // Advance noise LFSR once per sample only if any voice uses noise
  int16_t nbuf[CON_BLK];
  if (non) {
    int nrate = DSP.reg[0x6C] & 0x1Fu;
    int16_t nz = DSP.noise;
    for (int i = 0; i < n; i++) {
      if (dsp_cnt_tick(&DSP.noise_cnt, nrate)) {
        int fb = ((nz << 13) ^ (nz << 14)) & 0x4000;
        nz = (int16_t)(((nz >> 1) & 0x3FFF) | fb);
      }
      nbuf[i] = (int16_t)(nz << 1);
    }
    DSP.noise = nz;
  }

  // Voice-outer, sample-inner block loop (keeps hot voice state in RV32IM registers!)
  for (int c = 0; c < 8; c++) {
    dsp_voice_t *v = &DSP.v[c];
    uint8_t *vr = &DSP.reg[c * 16];
    int next_pmon = (c < 7) && ((pmon & (1u << (c + 1))) != 0);

    // Fast skip completely silent voice!
    if (v->env <= 0 && v->env_mode == 0) {
      v->vu = 0;
      vr[8] = 0; vr[9] = 0;
      if (next_pmon) memset(DSP.pmon_buf, 0, (size_t)n * sizeof(int16_t));
      continue;
    }

    int32_t vol_l = (int8_t)vr[0];
    int32_t vol_r = (int8_t)vr[1];
    int32_t base_pitch = (int32_t)((uint16_t)vr[2] | ((uint16_t)(vr[3] & 0x3Fu) << 8));
    // Exact 4/3 pitch ratio for native 24 kHz S-DSP (32-bit multiply, zero uint64!)
    uint32_t pitch24 = ((uint32_t)base_pitch * 87381u) >> 16;
    int use_pmon  = (c > 0) && ((pmon & (1u << c)) != 0);
    int use_noise = (non & (1u << c)) != 0;
    int use_echo  = echo_on && ((eon & (1u << c)) != 0);

    uint8_t adsr1 = vr[5], adsr2 = vr[6], gain_reg = vr[7];
    int32_t env = v->env;
    uint16_t ecnt = v->env_cnt;
    uint8_t emode = v->env_mode;
    uint32_t ipos = v->interp_pos;
    int16_t * const vbuf = v->blk;
    int32_t pk = 0;
    // Fold 15->16 bit <<1 into gl/gr (saves a shift on every single sample!)
    int32_t gl = (env * vol_l) >> 3;
    int32_t gr = (env * vol_r) >> 3;

    // Advance BRR decoder via cold helper (keeps dsp_render_24k < 3 KB in VexRiscv I-cache!)
    #define DSP_ADV_BRR() do { \
      do { \
        ipos -= 0x10000u; \
        if (dsp_adv_brr_block(v, c, vr)) { env = 0; emode = 0; gl = 0; gr = 0; break; } \
      } while (ipos >= 0x10000u); \
    } while (0)

    // Route echo voices ONLY to echo_l/r and dry voices ONLY to main_l/r (halves inner-loop RAM ops!)
    int32_t * const dst_l = use_echo ? echo_l : main_l;
    int32_t * const dst_r = use_echo ? echo_r : main_r;

    // Render in 8-sample sub-blocks: envelope & VU meter run ONCE per 8 samples (3 kHz!)
    int i = 0;
    while (i < n) {
      int sub = n - i;
      if (sub > 8) sub = 8;
      int i_end = i + sub;
      int32_t last_vl = 0, last_vr = 0;

      if (!use_pmon && !use_noise && !next_pmon) {
        if ((gl | gr) == 0) {
          ipos += pitch24 * (uint32_t)sub;
          if (__builtin_expect(ipos >= 0x10000u, 0)) DSP_ADV_BRR();
          i = i_end;
        } else if (gl == gr) {
          for (; i < i_end; i++) {
            int pos = (int)(ipos >> 12);
            int32_t s0 = vbuf[pos];
            int32_t samp = s0 + (((vbuf[pos + 1] - s0) * (int)((ipos >> 4) & 0xFFu)) >> 8);
            int32_t vl = (samp * gl) >> 14;
            dst_l[i] += vl; dst_r[i] += vl;
            last_vl = vl; last_vr = vl;
            ipos += pitch24;
            if (__builtin_expect(ipos >= 0x10000u, 0)) DSP_ADV_BRR();
          }
        } else {
          for (; i < i_end; i++) {
            int pos = (int)(ipos >> 12);
            int32_t s0 = vbuf[pos];
            int32_t samp = s0 + (((vbuf[pos + 1] - s0) * (int)((ipos >> 4) & 0xFFu)) >> 8);
            int32_t vl = (samp * gl) >> 14;
            int32_t vr_s = (samp * gr) >> 14;
            dst_l[i] += vl; dst_r[i] += vr_s;
            last_vl = vl; last_vr = vr_s;
            ipos += pitch24;
            if (__builtin_expect(ipos >= 0x10000u, 0)) DSP_ADV_BRR();
          }
        }
      } else {
        for (; i < i_end; i++) {
          uint32_t step = pitch24;
          if (use_pmon) {
            int32_t p = base_pitch + (((DSP.pmon_buf[i] >> 5) * base_pitch) >> 10);
            if (p < 0) p = 0; else if (p > 0x3FFF) p = 0x3FFF;
            step = ((uint32_t)p * 87381u) >> 16;
          }
          int32_t samp;
          if (use_noise) {
            samp = nbuf[i] >> 1;
          } else {
            int pos = (int)(ipos >> 12);
            int32_t s0 = vbuf[pos];
            samp = s0 + (((vbuf[pos + 1] - s0) * (int)((ipos >> 4) & 0xFFu)) >> 8);
          }
          if (next_pmon) DSP.pmon_buf[i] = (int16_t)(((samp << 1) * env) >> 11);
          int32_t vl = (samp * gl) >> 14;
          int32_t vr_s = (samp * gr) >> 14;
          dst_l[i] += vl; dst_r[i] += vr_s;
          last_vl = vl; last_vr = vr_s;
          ipos += step;
          if (__builtin_expect(ipos >= 0x10000u, 0)) DSP_ADV_BRR();
        }
      }
      int32_t av = (last_vl < 0 ? -last_vl : last_vl) + (last_vr < 0 ? -last_vr : last_vr);
      if (av > pk) pk = av;

      // Update envelope ONCE per 8-sample sub-block (3 kHz!)
      int32_t old_env = env;
      if (emode == 0) {
        env -= 85; // ~11 * 8 release
        if (env <= 0) { env = 0; break; }
      } else if (adsr1 & 0x80u) {
        int rate = (emode == 1) ? (((adsr1 & 0x0Fu) << 1) + 1)
                 : (emode == 2) ? ((((adsr1 >> 4) & 7u) << 1) + 16)
                                : (adsr2 & 0x1Fu);
        if (rate) {
          if (ecnt < (uint16_t)sub) {
            uint16_t pr = dsp_rate_24k[rate];
            int hits = (pr <= sub) ? (sub / pr) : 1;
            ecnt = (pr > sub) ? (uint16_t)(pr - sub) : 0u;
            while (hits--) {
              if (emode == 1) {
                env += (rate == 31) ? 1024 : 32;
                if (env >= 2047) { env = 2047; emode = 2; ecnt = 0; break; }
              } else if (emode == 2) {
                env -= ((env - 1) >> 8) + 1;
                int sl = (((adsr2 >> 5) & 7) + 1) * 256;
                if (env <= sl) { emode = 3; ecnt = 0; break; }
              } else {
                env -= ((env - 1) >> 8) + 1;
              }
            }
          } else {
            ecnt -= (uint16_t)sub;
          }
        }
        if (env < 0) env = 0;
      } else {
        if (!(gain_reg & 0x80u)) {
          env = (int32_t)(gain_reg & 0x7Fu) << 4;
        } else {
          int rate = gain_reg & 0x1Fu;
          if (rate) {
            if (ecnt < (uint16_t)sub) {
              uint16_t pr = dsp_rate_24k[rate];
              int hits = (pr <= sub) ? (sub / pr) : 1;
              ecnt = (pr > sub) ? (uint16_t)(pr - sub) : 0u;
              int mode = (gain_reg >> 5) & 3;
              while (hits--) {
                if (mode == 0) env -= 32;
                else if (mode == 1) env -= ((env - 1) >> 8) + 1;
                else if (mode == 2) env += 32;
                else env += (env < 0x600) ? 32 : 8;
              }
            } else {
              ecnt -= (uint16_t)sub;
            }
          }
          if (env < 0) env = 0; else if (env > 2047) env = 2047;
        }
      }
      if (env != old_env) {
        gl = (env * vol_l) >> 3;
        gr = (env * vol_r) >> 3;
      }
    }
    #undef DSP_ADV_BRR

    v->env = env; v->env_cnt = ecnt; v->env_mode = emode; v->interp_pos = ipos;
    v->vu = (uint8_t)(pk > 16320 ? 255 : (pk >> 6));
    vr[8] = (uint8_t)(env >> 4);
    vr[9] = (uint8_t)(v->out >> 8);
  }

  // Final mix + 8-tap Echo FIR (half-rate 12 kHz FIR for warm <6 kHz SNES reverb, 2x faster!)
  int muted = (DSP.reg[0x6C] & 0x40u) != 0;
  int32_t mvol_l = (int8_t)DSP.reg[0x0C];
  int32_t mvol_r = (int8_t)DSP.reg[0x1C];
  int32_t evol_l = (int8_t)DSP.reg[0x2C];
  int32_t evol_r = (int8_t)DSP.reg[0x3C];
  int32_t efb    = (int8_t)DSP.reg[0x0D];
  uint16_t ebase = (uint16_t)DSP.reg[0x6D] << 8;

  int32_t lp_l = DSP.lp_l, lp_r = DSP.lp_r;
  if (echo_on) {
    // Pack non-zero FIR taps once per block (many SNES songs use sparse FIR filters!)
    int8_t  nz_c[8];
    uint8_t nz_t[8];
    int     nz_n = 0;
    for (int t = 0; t < 8; t++) {
      int8_t cf = (int8_t)DSP.reg[t * 16 + 0x0F];
      if (cf) { nz_c[nz_n] = cf; nz_t[nz_n] = (uint8_t)(t + 1); nz_n++; }
    }
    int hpos = DSP.echo_hpos;
    uint32_t eoff = DSP.echo_off, elen = DSP.echo_len;
    int32_t fl = 0, fr = 0;

    for (int i = 0; i < n; i++) {
      uint16_t eaddr = (uint16_t)(ebase + eoff);
      int16_t *ep = (int16_t *)(con_ram + eaddr);
      DSP.echo_hist_l[hpos] = ep[0] >> 1;
      DSP.echo_hist_r[hpos] = ep[1] >> 1;

      int32_t sl = 0, sr = 0;
      if (nz_n == 1) {
        int idx = (hpos + nz_t[0]) & 7;
        int32_t cf = nz_c[0];
        sl = DSP.echo_hist_l[idx] * cf;
        sr = DSP.echo_hist_r[idx] * cf;
      } else {
        for (int k = 0; k < nz_n; k++) {
          int idx = (hpos + nz_t[k]) & 7;
          int32_t cf = nz_c[k];
          sl += DSP.echo_hist_l[idx] * cf;
          sr += DSP.echo_hist_r[idx] * cf;
        }
      }
      hpos = (hpos + 1) & 7;
      fl = clamp16(sl >> 6); fr = clamp16(sr >> 6);

      int32_t el = echo_l[i], er = echo_r[i];
      if (echo_wr_en) {
        ep[0] = clamp16(el + ((fl * efb) >> 7)) & ~1;
        ep[1] = clamp16(er + ((fr * efb) >> 7)) & ~1;
      }
      eoff += 4u;
      if (eoff >= elen) eoff = 0;

      if (!muted) {
        int32_t ol = (((main_l[i] + el) * mvol_l) >> 7) + ((fl * evol_l) >> 7);
        int32_t or_ = (((main_r[i] + er) * mvol_r) >> 7) + ((fr * evol_r) >> 7);
        ol += ol >> 1; or_ += or_ >> 1;
        lp_l += ((ol - lp_l) * 3) >> 2;
        lp_r += ((or_ - lp_r) * 3) >> 2;
        bl[i] += clamp16(lp_l);
        br[i] += clamp16(lp_r);
      }
    }
    DSP.echo_hpos = hpos;
    DSP.echo_off = eoff;
  } else if (!muted) {
    for (int i = 0; i < n; i++) {
      int32_t ol = (main_l[i] * mvol_l) >> 7;
      int32_t or_ = (main_r[i] * mvol_r) >> 7;
      ol += ol >> 1; or_ += or_ >> 1;
      lp_l += ((ol - lp_l) * 3) >> 2;
      lp_r += ((or_ - lp_r) * 3) >> 2;
      bl[i] += clamp16(lp_l);
      br[i] += clamp16(lp_r);
    }
  }
  DSP.lp_l = lp_l;
  DSP.lp_r = lp_r;
}

static inline void spc_sync_timers(int32_t cur_cyc) {
  int32_t dc = cur_cyc - SIO.tmr_last_cyc;
  if (dc <= 0) return;
  SIO.tmr_last_cyc = cur_cyc;
  uint8_t ctl = SIO.ctrl;
  if (ctl & 1u) {
    SIO.tmr_cyc[0] -= dc;
    while (SIO.tmr_cyc[0] <= 0) {
      SIO.tmr_cyc[0] += 128;
      if (++SIO.tmr_stage[0] == SIO.tmr_target[0]) { SIO.tmr_stage[0] = 0; SIO.tmr_out[0] = (uint8_t)((SIO.tmr_out[0] + 1u) & 0x0Fu); }
    }
  }
  if (ctl & 2u) {
    SIO.tmr_cyc[1] -= dc;
    while (SIO.tmr_cyc[1] <= 0) {
      SIO.tmr_cyc[1] += 128;
      if (++SIO.tmr_stage[1] == SIO.tmr_target[1]) { SIO.tmr_stage[1] = 0; SIO.tmr_out[1] = (uint8_t)((SIO.tmr_out[1] + 1u) & 0x0Fu); }
    }
  }
  if (ctl & 4u) {
    SIO.tmr_cyc[2] -= dc;
    while (SIO.tmr_cyc[2] <= 0) {
      SIO.tmr_cyc[2] += 16;
      if (++SIO.tmr_stage[2] == SIO.tmr_target[2]) { SIO.tmr_stage[2] = 0; SIO.tmr_out[2] = (uint8_t)((SIO.tmr_out[2] + 1u) & 0x0Fu); }
    }
  }
}

// ---- SPC700 CPU Core (fast inline RAM path, cold noinline I/O helpers; SIO isolated from SPC!) ----
__attribute__((noinline))
static uint32_t spc_io_rd_cold(uint8_t r, int32_t cnow) {
  switch (r) {
    case 0x2: return SIO.dsp_addr;
    case 0x3: return DSP.reg[SIO.dsp_addr & 0x7Fu];
    case 0x4: case 0x5: case 0x6: case 0x7: return SIO.port_in[r - 4u];
    case 0xD: case 0xE: case 0xF: {
      spc_sync_timers(cnow);
      uint8_t v = SIO.tmr_out[r - 0xDu];
      SIO.tmr_out[r - 0xDu] = 0;
      uint32_t adv = 0;
      if (v == 0) {
        if (++SIO.poll_zeros >= 2u && cnow < 0) {
          // Safe idle skip: advance only up to the EARLIEST enabled timer expiration!
          int32_t min_skip = 0x7FFFFFFF;
          for (int t = 0; t < 3; t++) {
            if (SIO.ctrl & (1u << t)) {
              int32_t per = (t == 2) ? 16 : 128;
              uint32_t rem_st = (uint32_t)(uint8_t)(SIO.tmr_target[t] - SIO.tmr_stage[t]);
              if (rem_st == 0) rem_st = 256u;
              int32_t sk = SIO.tmr_cyc[t] + (int32_t)(rem_st - 1u) * per;
              if (sk < min_skip) min_skip = sk;
            }
          }
          if (min_skip < 0x7FFFFFFF && min_skip > 16) {
            int32_t a = min_skip - 8;
            if (a > -cnow) a = -cnow;
            if (a > 0) adv = (uint32_t)a;
          }
        }
      } else {
        SIO.poll_zeros = 0;
      }
      return (uint32_t)v | (adv << 8);
    }
    default: return con_ram[0x00F0u | r];
  }
}

__attribute__((noinline))
static void spc_io_wr_cold(uint8_t r, uint8_t v, int32_t cur_cyc) {
  switch (r) {
    case 0x1: // CONTROL
      SIO.poll_zeros = 0;
      spc_sync_timers(cur_cyc);
      for (int t = 0; t < 3; t++) {
        if ((v & (1u << t)) && !(SIO.ctrl & (1u << t))) {
          SIO.tmr_stage[t] = 0; SIO.tmr_out[t] = 0;
          SIO.tmr_cyc[t] = (t == 2) ? 16 : 128;
        }
      }
      if (v & 0x10u) { SIO.port_in[0] = SIO.port_in[1] = 0; }
      if (v & 0x20u) { SIO.port_in[2] = SIO.port_in[3] = 0; }
      SIO.ctrl = v;
      break;
    case 0x2: SIO.dsp_addr = v; break;
    case 0x3:
      SIO.poll_zeros = 0;
      if (!(SIO.dsp_addr & 0x80u)) dsp_write(SIO.dsp_addr, v);
      break;
    case 0xA: case 0xB: case 0xC:
      SIO.poll_zeros = 0;
      spc_sync_timers(cur_cyc);
      SIO.tmr_target[r - 0xAu] = v;
      break;
    default:
      // Writes to $F4..$F7 (SNES main-CPU output ports) do NOT affect timers/DSP;
      // don't clear SIO.poll_zeros so N-SPC main loops that poll $F4..$F7 + $FD idle-skip cleanly!
      break;
  }
}

static uint8_t spc_rd(uint16_t a) {
  if (__builtin_expect((a & 0xFFF0u) == 0x00F0u, 0)) {
    uint32_t rv = spc_io_rd_cold((uint8_t)(a & 0x0Fu), SPC.cyc);
    SPC.cyc += (int32_t)(rv >> 8);
    return (uint8_t)rv;
  }
  if (__builtin_expect(a >= 0xFFC0u && (SIO.ctrl & 0x80u), 0)) return spc_ipl[a - 0xFFC0u];
  return con_ram[a];
}

static void spc_wr(uint16_t a, uint8_t v) {
  con_ram[a] = v;
  if (__builtin_expect((a & 0xFFF0u) == 0x00F0u, 0)) spc_io_wr_cold((uint8_t)(a & 0x0Fu), v, SPC.cyc);
}

static inline uint16_t spc_dp(uint8_t d) { return (uint16_t)(((SPC.psw & SP_P) ? 0x0100u : 0x0000u) | d); }
static inline uint8_t spc_f8(void) { return con_ram[SPC.pc++]; }
static uint16_t spc_f16(void) {
  uint16_t p = SPC.pc;
  SPC.pc = (uint16_t)(p + 2u);
  return (uint16_t)con_ram[p] | ((uint16_t)con_ram[(uint16_t)(p + 1u)] << 8);
}
static uint16_t spc_rd16_dp(uint8_t d) {
  uint16_t a0 = spc_dp(d), a1 = spc_dp((uint8_t)(d + 1u));
  if (__builtin_expect((a0 & 0xFFF0u) != 0x00F0u && (a1 & 0xFFF0u) != 0x00F0u, 1))
    return (uint16_t)con_ram[a0] | ((uint16_t)con_ram[a1] << 8);
  return (uint16_t)spc_rd(a0) | ((uint16_t)spc_rd(a1) << 8);
}
static inline void     spc_push(uint8_t v) { con_ram[0x0100u | SPC.sp--] = v; }
static inline uint8_t  spc_pop(void) { return con_ram[0x0100u | ++SPC.sp]; }
static inline void     spc_nz(uint8_t v) { SPC.psw = (uint8_t)((SPC.psw & ~(SP_N | SP_Z)) | (v & SP_N) | (v == 0 ? SP_Z : 0)); }

static inline uint8_t spc_adc(uint8_t a, uint8_t b) {
  uint32_t c = SPC.psw & SP_C, r = (uint32_t)a + b + c;
  SPC.psw &= (uint8_t)~(SP_C | SP_H | SP_V | SP_N | SP_Z);
  if (r > 0xFFu) SPC.psw |= SP_C;
  if (((a ^ b ^ r) & 0x10u)) SPC.psw |= SP_H;
  if (~(a ^ b) & (a ^ r) & 0x80u) SPC.psw |= SP_V;
  uint8_t r8 = (uint8_t)r; spc_nz(r8); return r8;
}
static inline uint8_t spc_sbc(uint8_t a, uint8_t b) {
  return spc_adc(a, (uint8_t)~b);
}
static inline void spc_cmp(uint8_t a, uint8_t b) {
  uint16_t d = (uint16_t)a - (uint16_t)b;
  SPC.psw = (uint8_t)((SPC.psw & ~(SP_C | SP_N | SP_Z)) | (a >= b ? SP_C : 0) | ((d & 0xFFu) == 0 ? SP_Z : 0) | (d & SP_N));
}
static inline void spc_br(int cond) { int8_t d = (int8_t)spc_f8(); if (cond) { SPC.pc = (uint16_t)(SPC.pc + d); SPC.cyc += 2; } }

__attribute__((noinline))
static void spc700_run(int32_t target_cyc) {
  while (SPC.cyc < target_cyc) {
    uint8_t op = spc_f8();
    uint16_t a, a2; uint8_t v, v2, d;
    switch (op) {
      case 0x00: SPC.cyc += 2; break; // NOP
      // TCALL 0..15
      case 0x01: case 0x11: case 0x21: case 0x31: case 0x41: case 0x51: case 0x61: case 0x71:
      case 0x81: case 0x91: case 0xA1: case 0xB1: case 0xC1: case 0xD1: case 0xE1: case 0xF1: {
        spc_push((uint8_t)(SPC.pc >> 8)); spc_push((uint8_t)SPC.pc);
        uint16_t vec = (uint16_t)(0xFFDEu - ((op >> 4) << 1));
        SPC.pc = (uint16_t)spc_rd(vec) | ((uint16_t)spc_rd((uint16_t)(vec + 1u)) << 8);
        SPC.cyc += 8; break;
      }
      // SET1 / CLR1 dp.bit
      case 0x02: case 0x22: case 0x42: case 0x62: case 0x82: case 0xA2: case 0xC2: case 0xE2:
        a = spc_dp(spc_f8()); spc_wr(a, (uint8_t)(spc_rd(a) | (1u << (op >> 5)))); SPC.cyc += 4; break;
      case 0x12: case 0x32: case 0x52: case 0x72: case 0x92: case 0xB2: case 0xD2: case 0xF2:
        a = spc_dp(spc_f8()); spc_wr(a, (uint8_t)(spc_rd(a) & ~(1u << (op >> 5)))); SPC.cyc += 4; break;
      // BBS / BBC dp.bit, rel
      case 0x03: case 0x23: case 0x43: case 0x63: case 0x83: case 0xA3: case 0xC3: case 0xE3:
        v = spc_rd(spc_dp(spc_f8())); spc_br((v & (1u << (op >> 5))) != 0); SPC.cyc += 5; break;
      case 0x13: case 0x33: case 0x53: case 0x73: case 0x93: case 0xB3: case 0xD3: case 0xF3:
        v = spc_rd(spc_dp(spc_f8())); spc_br((v & (1u << (op >> 5))) == 0); SPC.cyc += 5; break;

      // OR / AND / EOR / CMP / ADC / SBC (A, mem) & (dp, dp) & (dp, #imm)
      #define SPC_ALU_GRP(base, fn) \
        case (base)+4: fn(spc_rd(spc_dp(spc_f8()))); SPC.cyc += 3; break; \
        case (base)+5: fn(spc_rd(spc_f16())); SPC.cyc += 4; break; \
        case (base)+6: fn(spc_rd(spc_dp(SPC.x))); SPC.cyc += 3; break; \
        case (base)+7: fn(spc_rd(spc_rd16_dp((uint8_t)(spc_f8() + SPC.x)))); SPC.cyc += 6; break; \
        case (base)+8: fn(spc_f8()); SPC.cyc += 2; break; \
        case (base)+0x14: fn(spc_rd(spc_dp((uint8_t)(spc_f8() + SPC.x)))); SPC.cyc += 4; break; \
        case (base)+0x15: fn(spc_rd((uint16_t)(spc_f16() + SPC.x))); SPC.cyc += 5; break; \
        case (base)+0x16: fn(spc_rd((uint16_t)(spc_f16() + SPC.y))); SPC.cyc += 5; break; \
        case (base)+0x17: fn(spc_rd((uint16_t)(spc_rd16_dp(spc_f8()) + SPC.y))); SPC.cyc += 6; break;

      #define FN_OR(x)  do { SPC.a |= (x); spc_nz(SPC.a); } while (0)
      #define FN_AND(x) do { SPC.a &= (x); spc_nz(SPC.a); } while (0)
      #define FN_EOR(x) do { SPC.a ^= (x); spc_nz(SPC.a); } while (0)
      #define FN_CMP(x) spc_cmp(SPC.a, (x))
      #define FN_ADC(x) do { SPC.a = spc_adc(SPC.a, (x)); } while (0)
      #define FN_SBC(x) do { SPC.a = spc_sbc(SPC.a, (x)); } while (0)
      SPC_ALU_GRP(0x00, FN_OR)
      SPC_ALU_GRP(0x20, FN_AND)
      SPC_ALU_GRP(0x40, FN_EOR)
      SPC_ALU_GRP(0x60, FN_CMP)
      SPC_ALU_GRP(0x80, FN_ADC)
      SPC_ALU_GRP(0xA0, FN_SBC)
      #undef SPC_ALU_GRP
      #undef FN_OR
      #undef FN_AND
      #undef FN_EOR
      #undef FN_CMP
      #undef FN_ADC
      #undef FN_SBC

      // (dp, dp) & (dp, #imm) & ((X), (Y)) ALU
      case 0x09: v = spc_rd(spc_dp(spc_f8())); a = spc_dp(spc_f8()); v2 = (uint8_t)(spc_rd(a) | v); spc_wr(a, v2); spc_nz(v2); SPC.cyc += 6; break;
      case 0x18: v = spc_f8(); a = spc_dp(spc_f8()); v2 = (uint8_t)(spc_rd(a) | v); spc_wr(a, v2); spc_nz(v2); SPC.cyc += 5; break;
      case 0x19: a = spc_dp(SPC.x); v2 = (uint8_t)(spc_rd(a) | spc_rd(spc_dp(SPC.y))); spc_wr(a, v2); spc_nz(v2); SPC.cyc += 5; break;
      case 0x29: v = spc_rd(spc_dp(spc_f8())); a = spc_dp(spc_f8()); v2 = (uint8_t)(spc_rd(a) & v); spc_wr(a, v2); spc_nz(v2); SPC.cyc += 6; break;
      case 0x38: v = spc_f8(); a = spc_dp(spc_f8()); v2 = (uint8_t)(spc_rd(a) & v); spc_wr(a, v2); spc_nz(v2); SPC.cyc += 5; break;
      case 0x39: a = spc_dp(SPC.x); v2 = (uint8_t)(spc_rd(a) & spc_rd(spc_dp(SPC.y))); spc_wr(a, v2); spc_nz(v2); SPC.cyc += 5; break;
      case 0x49: v = spc_rd(spc_dp(spc_f8())); a = spc_dp(spc_f8()); v2 = (uint8_t)(spc_rd(a) ^ v); spc_wr(a, v2); spc_nz(v2); SPC.cyc += 6; break;
      case 0x58: v = spc_f8(); a = spc_dp(spc_f8()); v2 = (uint8_t)(spc_rd(a) ^ v); spc_wr(a, v2); spc_nz(v2); SPC.cyc += 5; break;
      case 0x59: a = spc_dp(SPC.x); v2 = (uint8_t)(spc_rd(a) ^ spc_rd(spc_dp(SPC.y))); spc_wr(a, v2); spc_nz(v2); SPC.cyc += 5; break;
      case 0x69: v = spc_rd(spc_dp(spc_f8())); v2 = spc_rd(spc_dp(spc_f8())); spc_cmp(v2, v); SPC.cyc += 6; break;
      case 0x78: v = spc_f8(); v2 = spc_rd(spc_dp(spc_f8())); spc_cmp(v2, v); SPC.cyc += 5; break;
      case 0x79: spc_cmp(spc_rd(spc_dp(SPC.x)), spc_rd(spc_dp(SPC.y))); SPC.cyc += 5; break;
      case 0x89: v = spc_rd(spc_dp(spc_f8())); a = spc_dp(spc_f8()); spc_wr(a, spc_adc(spc_rd(a), v)); SPC.cyc += 6; break;
      case 0x98: v = spc_f8(); a = spc_dp(spc_f8()); spc_wr(a, spc_adc(spc_rd(a), v)); SPC.cyc += 5; break;
      case 0x99: a = spc_dp(SPC.x); spc_wr(a, spc_adc(spc_rd(a), spc_rd(spc_dp(SPC.y)))); SPC.cyc += 5; break;
      case 0xA9: v = spc_rd(spc_dp(spc_f8())); a = spc_dp(spc_f8()); spc_wr(a, spc_sbc(spc_rd(a), v)); SPC.cyc += 6; break;
      case 0xB8: v = spc_f8(); a = spc_dp(spc_f8()); spc_wr(a, spc_sbc(spc_rd(a), v)); SPC.cyc += 5; break;
      case 0xB9: a = spc_dp(SPC.x); spc_wr(a, spc_sbc(spc_rd(a), spc_rd(spc_dp(SPC.y)))); SPC.cyc += 5; break;

      // MOV A, src (0xE4..0xF7)
      case 0xE8: SPC.a = spc_f8(); spc_nz(SPC.a); SPC.cyc += 2; break;
      case 0xE4: SPC.a = spc_rd(spc_dp(spc_f8())); spc_nz(SPC.a); SPC.cyc += 3; break;
      case 0xF4: SPC.a = spc_rd(spc_dp((uint8_t)(spc_f8() + SPC.x))); spc_nz(SPC.a); SPC.cyc += 4; break;
      case 0xE5: SPC.a = spc_rd(spc_f16()); spc_nz(SPC.a); SPC.cyc += 4; break;
      case 0xF5: SPC.a = spc_rd((uint16_t)(spc_f16() + SPC.x)); spc_nz(SPC.a); SPC.cyc += 5; break;
      case 0xF6: SPC.a = spc_rd((uint16_t)(spc_f16() + SPC.y)); spc_nz(SPC.a); SPC.cyc += 5; break;
      case 0xE6: SPC.a = spc_rd(spc_dp(SPC.x)); spc_nz(SPC.a); SPC.cyc += 3; break;
      case 0xBF: SPC.a = spc_rd(spc_dp(SPC.x++)); spc_nz(SPC.a); SPC.cyc += 4; break;
      case 0xE7: SPC.a = spc_rd(spc_rd16_dp((uint8_t)(spc_f8() + SPC.x))); spc_nz(SPC.a); SPC.cyc += 6; break;
      case 0xF7: SPC.a = spc_rd((uint16_t)(spc_rd16_dp(spc_f8()) + SPC.y)); spc_nz(SPC.a); SPC.cyc += 6; break;

      // MOV dst, A (0xC4..0xD7)
      case 0xC4: spc_wr(spc_dp(spc_f8()), SPC.a); SPC.cyc += 4; break;
      case 0xD4: spc_wr(spc_dp((uint8_t)(spc_f8() + SPC.x)), SPC.a); SPC.cyc += 5; break;
      case 0xC5: spc_wr(spc_f16(), SPC.a); SPC.cyc += 5; break;
      case 0xD5: spc_wr((uint16_t)(spc_f16() + SPC.x), SPC.a); SPC.cyc += 6; break;
      case 0xD6: spc_wr((uint16_t)(spc_f16() + SPC.y), SPC.a); SPC.cyc += 6; break;
      case 0xC6: spc_wr(spc_dp(SPC.x), SPC.a); SPC.cyc += 4; break;
      case 0xAF: spc_wr(spc_dp(SPC.x++), SPC.a); SPC.cyc += 4; break;
      case 0xC7: spc_wr(spc_rd16_dp((uint8_t)(spc_f8() + SPC.x)), SPC.a); SPC.cyc += 7; break;
      case 0xD7: spc_wr((uint16_t)(spc_rd16_dp(spc_f8()) + SPC.y), SPC.a); SPC.cyc += 7; break;

      // MOV X / Y / mem
      case 0xCD: SPC.x = spc_f8(); spc_nz(SPC.x); SPC.cyc += 2; break;
      case 0xF8: SPC.x = spc_rd(spc_dp(spc_f8())); spc_nz(SPC.x); SPC.cyc += 3; break;
      case 0xF9: SPC.x = spc_rd(spc_dp((uint8_t)(spc_f8() + SPC.y))); spc_nz(SPC.x); SPC.cyc += 4; break;
      case 0xE9: SPC.x = spc_rd(spc_f16()); spc_nz(SPC.x); SPC.cyc += 4; break;
      case 0x8D: SPC.y = spc_f8(); spc_nz(SPC.y); SPC.cyc += 2; break;
      case 0xEB: SPC.y = spc_rd(spc_dp(spc_f8())); spc_nz(SPC.y); SPC.cyc += 3; break;
      case 0xFB: SPC.y = spc_rd(spc_dp((uint8_t)(spc_f8() + SPC.x))); spc_nz(SPC.y); SPC.cyc += 4; break;
      case 0xEC: SPC.y = spc_rd(spc_f16()); spc_nz(SPC.y); SPC.cyc += 4; break;
      case 0xD8: spc_wr(spc_dp(spc_f8()), SPC.x); SPC.cyc += 4; break;
      case 0xD9: spc_wr(spc_dp((uint8_t)(spc_f8() + SPC.y)), SPC.x); SPC.cyc += 5; break;
      case 0xC9: spc_wr(spc_f16(), SPC.x); SPC.cyc += 5; break;
      case 0xCB: spc_wr(spc_dp(spc_f8()), SPC.y); SPC.cyc += 4; break;
      case 0xDB: spc_wr(spc_dp((uint8_t)(spc_f8() + SPC.x)), SPC.y); SPC.cyc += 5; break;
      case 0xCC: spc_wr(spc_f16(), SPC.y); SPC.cyc += 5; break;
      case 0x8F: v = spc_f8(); spc_wr(spc_dp(spc_f8()), v); SPC.cyc += 5; break;
      case 0xFA: v = spc_rd(spc_dp(spc_f8())); spc_wr(spc_dp(spc_f8()), v); SPC.cyc += 5; break;

      // Register transfers
      case 0x7D: SPC.a = SPC.x; spc_nz(SPC.a); SPC.cyc += 2; break;
      case 0xDD: SPC.a = SPC.y; spc_nz(SPC.a); SPC.cyc += 2; break;
      case 0x5D: SPC.x = SPC.a; spc_nz(SPC.x); SPC.cyc += 2; break;
      case 0xFD: SPC.y = SPC.a; spc_nz(SPC.y); SPC.cyc += 2; break;
      case 0x9D: SPC.x = SPC.sp; spc_nz(SPC.x); SPC.cyc += 2; break;
      case 0xBD: SPC.sp = SPC.x; SPC.cyc += 2; break;
      case 0x9F: SPC.a = (uint8_t)((SPC.a << 4) | (SPC.a >> 4)); spc_nz(SPC.a); SPC.cyc += 5; break; // XCN

      // CMP X / Y
      case 0xC8: spc_cmp(SPC.x, spc_f8()); SPC.cyc += 2; break;
      case 0x3E: spc_cmp(SPC.x, spc_rd(spc_dp(spc_f8()))); SPC.cyc += 3; break;
      case 0x1E: spc_cmp(SPC.x, spc_rd(spc_f16())); SPC.cyc += 4; break;
      case 0xAD: spc_cmp(SPC.y, spc_f8()); SPC.cyc += 2; break;
      case 0x7E: spc_cmp(SPC.y, spc_rd(spc_dp(spc_f8()))); SPC.cyc += 3; break;
      case 0x5E: spc_cmp(SPC.y, spc_rd(spc_f16())); SPC.cyc += 4; break;

      // INC / DEC
      case 0xBC: SPC.a++; spc_nz(SPC.a); SPC.cyc += 2; break;
      case 0x9C: SPC.a--; spc_nz(SPC.a); SPC.cyc += 2; break;
      case 0x3D: SPC.x++; spc_nz(SPC.x); SPC.cyc += 2; break;
      case 0x1D: SPC.x--; spc_nz(SPC.x); SPC.cyc += 2; break;
      case 0xFC: SPC.y++; spc_nz(SPC.y); SPC.cyc += 2; break;
      case 0xDC: SPC.y--; spc_nz(SPC.y); SPC.cyc += 2; break;
      case 0xAB: a = spc_dp(spc_f8()); v = (uint8_t)(spc_rd(a) + 1u); spc_wr(a, v); spc_nz(v); SPC.cyc += 4; break;
      case 0xBB: a = spc_dp((uint8_t)(spc_f8() + SPC.x)); v = (uint8_t)(spc_rd(a) + 1u); spc_wr(a, v); spc_nz(v); SPC.cyc += 5; break;
      case 0xAC: a = spc_f16(); v = (uint8_t)(spc_rd(a) + 1u); spc_wr(a, v); spc_nz(v); SPC.cyc += 5; break;
      case 0x8B: a = spc_dp(spc_f8()); v = (uint8_t)(spc_rd(a) - 1u); spc_wr(a, v); spc_nz(v); SPC.cyc += 4; break;
      case 0x9B: a = spc_dp((uint8_t)(spc_f8() + SPC.x)); v = (uint8_t)(spc_rd(a) - 1u); spc_wr(a, v); spc_nz(v); SPC.cyc += 5; break;
      case 0x8C: a = spc_f16(); v = (uint8_t)(spc_rd(a) - 1u); spc_wr(a, v); spc_nz(v); SPC.cyc += 5; break;

      // 16-bit YA ops (MOVW, INCW, DECW, ADDW, SUBW, CMPW, MUL, DIV)
      case 0xBA: d = spc_f8(); SPC.a = spc_rd(spc_dp(d)); SPC.y = spc_rd(spc_dp((uint8_t)(d + 1u)));
        SPC.psw = (uint8_t)((SPC.psw & ~(SP_N | SP_Z)) | (SPC.y & SP_N) | ((SPC.a | SPC.y) == 0 ? SP_Z : 0)); SPC.cyc += 5; break;
      case 0xDA: d = spc_f8(); spc_wr(spc_dp(d), SPC.a); spc_wr(spc_dp((uint8_t)(d + 1u)), SPC.y); SPC.cyc += 5; break;
      case 0x3A: { d = spc_f8(); uint16_t w = (uint16_t)(spc_rd16_dp(d) + 1u); spc_wr(spc_dp(d), (uint8_t)w); spc_wr(spc_dp((uint8_t)(d + 1u)), (uint8_t)(w >> 8));
        SPC.psw = (uint8_t)((SPC.psw & ~(SP_N | SP_Z)) | ((w >> 8) & SP_N) | (w == 0 ? SP_Z : 0)); SPC.cyc += 6; break; }
      case 0x1A: { d = spc_f8(); uint16_t w = (uint16_t)(spc_rd16_dp(d) - 1u); spc_wr(spc_dp(d), (uint8_t)w); spc_wr(spc_dp((uint8_t)(d + 1u)), (uint8_t)(w >> 8));
        SPC.psw = (uint8_t)((SPC.psw & ~(SP_N | SP_Z)) | ((w >> 8) & SP_N) | (w == 0 ? SP_Z : 0)); SPC.cyc += 6; break; }
      case 0x7A: { d = spc_f8(); uint16_t m = spc_rd16_dp(d), ya = (uint16_t)(((uint16_t)SPC.y << 8) | SPC.a);
        uint32_t r = (uint32_t)ya + m;
        SPC.psw &= (uint8_t)~(SP_C | SP_H | SP_V | SP_N | SP_Z);
        if (r > 0xFFFFu) SPC.psw |= SP_C;
        if (((ya ^ m ^ r) & 0x1000u)) SPC.psw |= SP_H;
        if (~(ya ^ m) & (ya ^ r) & 0x8000u) SPC.psw |= SP_V;
        SPC.a = (uint8_t)r; SPC.y = (uint8_t)(r >> 8);
        if ((r & 0xFFFFu) == 0) SPC.psw |= SP_Z;
        if (r & 0x8000u) SPC.psw |= SP_N;
        SPC.cyc += 5; break; }
      case 0x9A: { d = spc_f8(); uint16_t m = spc_rd16_dp(d), ya = (uint16_t)(((uint16_t)SPC.y << 8) | SPC.a);
        uint32_t r = (uint32_t)ya - m;
        SPC.psw &= (uint8_t)~(SP_C | SP_H | SP_V | SP_N | SP_Z);
        if (ya >= m) SPC.psw |= SP_C;
        if (!((ya ^ m ^ r) & 0x1000u)) SPC.psw |= SP_H;
        if ((ya ^ m) & (ya ^ r) & 0x8000u) SPC.psw |= SP_V;
        SPC.a = (uint8_t)r; SPC.y = (uint8_t)(r >> 8);
        if ((r & 0xFFFFu) == 0) SPC.psw |= SP_Z;
        if (r & 0x8000u) SPC.psw |= SP_N;
        SPC.cyc += 5; break; }
      case 0x5A: { d = spc_f8(); uint16_t m = spc_rd16_dp(d), ya = (uint16_t)(((uint16_t)SPC.y << 8) | SPC.a);
        uint32_t r = (uint32_t)ya - m;
        SPC.psw = (uint8_t)((SPC.psw & ~(SP_C | SP_N | SP_Z)) | (ya >= m ? SP_C : 0) | ((r & 0xFFFFu) == 0 ? SP_Z : 0) | ((r >> 8) & SP_N));
        SPC.cyc += 4; break; }
      case 0xCF: { uint16_t r = (uint16_t)SPC.y * (uint16_t)SPC.a; SPC.a = (uint8_t)r; SPC.y = (uint8_t)(r >> 8); spc_nz(SPC.y); SPC.cyc += 9; break; }
      case 0x9E: { // DIV YA, X
        uint32_t ya = ((uint32_t)SPC.y << 8) | SPC.a;
        SPC.psw &= (uint8_t)~(SP_H | SP_V);
        if ((SPC.y & 0x0Fu) >= (SPC.x & 0x0Fu)) SPC.psw |= SP_H;
        if (SPC.y >= SPC.x) SPC.psw |= SP_V;
        if (SPC.y < (uint32_t)SPC.x * 2u) {
          SPC.a = (uint8_t)(ya / SPC.x);
          SPC.y = (uint8_t)(ya % SPC.x);
        } else {
          uint32_t d0 = 256u - (uint32_t)SPC.x;
          uint32_t rem = ya - ((uint32_t)SPC.x << 9);
          SPC.a = (uint8_t)(255u - (rem / d0));
          SPC.y = (uint8_t)(SPC.x + (rem % d0));
        }
        spc_nz(SPC.a); SPC.cyc += 12; break;
      }

      // Shifts & Rotates
      case 0x1C: SPC.psw = (uint8_t)((SPC.psw & ~SP_C) | (SPC.a >> 7)); SPC.a <<= 1; spc_nz(SPC.a); SPC.cyc += 2; break;
      case 0x0B: a = spc_dp(spc_f8()); v = spc_rd(a); SPC.psw = (uint8_t)((SPC.psw & ~SP_C) | (v >> 7)); v <<= 1; spc_wr(a, v); spc_nz(v); SPC.cyc += 4; break;
      case 0x1B: a = spc_dp((uint8_t)(spc_f8() + SPC.x)); v = spc_rd(a); SPC.psw = (uint8_t)((SPC.psw & ~SP_C) | (v >> 7)); v <<= 1; spc_wr(a, v); spc_nz(v); SPC.cyc += 5; break;
      case 0x0C: a = spc_f16(); v = spc_rd(a); SPC.psw = (uint8_t)((SPC.psw & ~SP_C) | (v >> 7)); v <<= 1; spc_wr(a, v); spc_nz(v); SPC.cyc += 5; break;
      case 0x5C: SPC.psw = (uint8_t)((SPC.psw & ~SP_C) | (SPC.a & 1u)); SPC.a >>= 1; spc_nz(SPC.a); SPC.cyc += 2; break;
      case 0x4B: a = spc_dp(spc_f8()); v = spc_rd(a); SPC.psw = (uint8_t)((SPC.psw & ~SP_C) | (v & 1u)); v >>= 1; spc_wr(a, v); spc_nz(v); SPC.cyc += 4; break;
      case 0x5B: a = spc_dp((uint8_t)(spc_f8() + SPC.x)); v = spc_rd(a); SPC.psw = (uint8_t)((SPC.psw & ~SP_C) | (v & 1u)); v >>= 1; spc_wr(a, v); spc_nz(v); SPC.cyc += 5; break;
      case 0x4C: a = spc_f16(); v = spc_rd(a); SPC.psw = (uint8_t)((SPC.psw & ~SP_C) | (v & 1u)); v >>= 1; spc_wr(a, v); spc_nz(v); SPC.cyc += 5; break;
      case 0x3C: v2 = SPC.psw & SP_C; SPC.psw = (uint8_t)((SPC.psw & ~SP_C) | (SPC.a >> 7)); SPC.a = (uint8_t)((SPC.a << 1) | v2); spc_nz(SPC.a); SPC.cyc += 2; break;
      case 0x2B: a = spc_dp(spc_f8()); v = spc_rd(a); v2 = SPC.psw & SP_C; SPC.psw = (uint8_t)((SPC.psw & ~SP_C) | (v >> 7)); v = (uint8_t)((v << 1) | v2); spc_wr(a, v); spc_nz(v); SPC.cyc += 4; break;
      case 0x3B: a = spc_dp((uint8_t)(spc_f8() + SPC.x)); v = spc_rd(a); v2 = SPC.psw & SP_C; SPC.psw = (uint8_t)((SPC.psw & ~SP_C) | (v >> 7)); v = (uint8_t)((v << 1) | v2); spc_wr(a, v); spc_nz(v); SPC.cyc += 5; break;
      case 0x2C: a = spc_f16(); v = spc_rd(a); v2 = SPC.psw & SP_C; SPC.psw = (uint8_t)((SPC.psw & ~SP_C) | (v >> 7)); v = (uint8_t)((v << 1) | v2); spc_wr(a, v); spc_nz(v); SPC.cyc += 5; break;
      case 0x7C: v2 = (uint8_t)((SPC.psw & SP_C) << 7); SPC.psw = (uint8_t)((SPC.psw & ~SP_C) | (SPC.a & 1u)); SPC.a = (uint8_t)((SPC.a >> 1) | v2); spc_nz(SPC.a); SPC.cyc += 2; break;
      case 0x6B: a = spc_dp(spc_f8()); v = spc_rd(a); v2 = (uint8_t)((SPC.psw & SP_C) << 7); SPC.psw = (uint8_t)((SPC.psw & ~SP_C) | (v & 1u)); v = (uint8_t)((v >> 1) | v2); spc_wr(a, v); spc_nz(v); SPC.cyc += 4; break;
      case 0x7B: a = spc_dp((uint8_t)(spc_f8() + SPC.x)); v = spc_rd(a); v2 = (uint8_t)((SPC.psw & SP_C) << 7); SPC.psw = (uint8_t)((SPC.psw & ~SP_C) | (v & 1u)); v = (uint8_t)((v >> 1) | v2); spc_wr(a, v); spc_nz(v); SPC.cyc += 5; break;
      case 0x6C: a = spc_f16(); v = spc_rd(a); v2 = (uint8_t)((SPC.psw & SP_C) << 7); SPC.psw = (uint8_t)((SPC.psw & ~SP_C) | (v & 1u)); v = (uint8_t)((v >> 1) | v2); spc_wr(a, v); spc_nz(v); SPC.cyc += 5; break;

      // Branches / CBNE / DBNZ / Jumps / Calls / Stack
      case 0x2F: spc_br(1); SPC.cyc += 2; break;
      case 0x10: spc_br(!(SPC.psw & SP_N)); SPC.cyc += 2; break;
      case 0x30: spc_br(  SPC.psw & SP_N ); SPC.cyc += 2; break;
      case 0x50: spc_br(!(SPC.psw & SP_V)); SPC.cyc += 2; break;
      case 0x70: spc_br(  SPC.psw & SP_V ); SPC.cyc += 2; break;
      case 0x90: spc_br(!(SPC.psw & SP_C)); SPC.cyc += 2; break;
      case 0xB0: spc_br(  SPC.psw & SP_C ); SPC.cyc += 2; break;
      case 0xD0: spc_br(!(SPC.psw & SP_Z)); SPC.cyc += 2; break;
      case 0xF0: spc_br(  SPC.psw & SP_Z ); SPC.cyc += 2; break;
      case 0x2E: v = spc_rd(spc_dp(spc_f8())); spc_br(SPC.a != v); SPC.cyc += 5; break; // CBNE dp, rel
      case 0xDE: v = spc_rd(spc_dp((uint8_t)(spc_f8() + SPC.x))); spc_br(SPC.a != v); SPC.cyc += 6; break;
      case 0x6E: a = spc_dp(spc_f8()); v = (uint8_t)(spc_rd(a) - 1u); spc_wr(a, v); spc_br(v != 0); SPC.cyc += 5; break;
      case 0xFE: SPC.y--; spc_br(SPC.y != 0); SPC.cyc += 4; break;
      case 0x5F: SPC.pc = spc_f16(); SPC.cyc += 3; break;
      case 0x1F: a = (uint16_t)(spc_f16() + SPC.x); SPC.pc = (uint16_t)spc_rd(a) | ((uint16_t)spc_rd((uint16_t)(a + 1u)) << 8); SPC.cyc += 6; break;
      case 0x3F: a = spc_f16(); spc_push((uint8_t)(SPC.pc >> 8)); spc_push((uint8_t)SPC.pc); SPC.pc = a; SPC.cyc += 8; break;
      case 0x4F: d = spc_f8(); spc_push((uint8_t)(SPC.pc >> 8)); spc_push((uint8_t)SPC.pc); SPC.pc = (uint16_t)(0xFF00u | d); SPC.cyc += 6; break;
      case 0x6F: { uint8_t lo = spc_pop(), hi = spc_pop(); SPC.pc = (uint16_t)(((uint16_t)hi << 8) | lo); SPC.cyc += 5; break; }
      case 0x7F: { SPC.psw = spc_pop(); uint8_t lo = spc_pop(), hi = spc_pop(); SPC.pc = (uint16_t)(((uint16_t)hi << 8) | lo); SPC.cyc += 6; break; }
      case 0x0F: spc_push((uint8_t)(SPC.pc >> 8)); spc_push((uint8_t)SPC.pc); spc_push(SPC.psw); SPC.psw = (uint8_t)((SPC.psw & ~SP_I) | SP_B);
        SPC.pc = (uint16_t)spc_rd(0xFFDEu) | ((uint16_t)spc_rd(0xFFDFu) << 8); SPC.cyc += 8; break;
      case 0x2D: spc_push(SPC.a); SPC.cyc += 4; break;
      case 0x4D: spc_push(SPC.x); SPC.cyc += 4; break;
      case 0x6D: spc_push(SPC.y); SPC.cyc += 4; break;
      case 0x0D: spc_push(SPC.psw); SPC.cyc += 4; break;
      case 0xAE: SPC.a = spc_pop(); SPC.cyc += 4; break;
      case 0xCE: SPC.x = spc_pop(); SPC.cyc += 4; break;
      case 0xEE: SPC.y = spc_pop(); SPC.cyc += 4; break;
      case 0x8E: SPC.psw = spc_pop(); SPC.cyc += 4; break;

      // Flags & Bit-memory ops (OR1, AND1, EOR1, NOT1, MOV1, TSET1, TCLR1)
      case 0x60: SPC.psw &= (uint8_t)~SP_C; SPC.cyc += 2; break;
      case 0x80: SPC.psw |= SP_C; SPC.cyc += 2; break;
      case 0xED: SPC.psw ^= SP_C; SPC.cyc += 3; break;
      case 0x20: SPC.psw &= (uint8_t)~SP_P; SPC.cyc += 2; break;
      case 0x40: SPC.psw |= SP_P; SPC.cyc += 2; break;
      case 0xE0: SPC.psw &= (uint8_t)~(SP_V | SP_H); SPC.cyc += 2; break;
      case 0xA0: SPC.psw |= SP_I; SPC.cyc += 2; break;
      case 0xC0: SPC.psw &= (uint8_t)~SP_I; SPC.cyc += 3; break;
      case 0x0E: a = spc_f16(); v = spc_rd(a); spc_nz((uint8_t)(SPC.a - v)); spc_wr(a, (uint8_t)(v | SPC.a)); SPC.cyc += 6; break; // TSET1
      case 0x4E: a = spc_f16(); v = spc_rd(a); spc_nz((uint8_t)(SPC.a - v)); spc_wr(a, (uint8_t)(v & ~SPC.a)); SPC.cyc += 6; break; // TCLR1
      case 0x0A: a2 = spc_f16(); a = a2 & 0x1FFFu; v = (spc_rd(a) >> (a2 >> 13)) & 1u; SPC.psw |= v; SPC.cyc += 5; break; // OR1 C, m.b
      case 0x2A: a2 = spc_f16(); a = a2 & 0x1FFFu; v = ((spc_rd(a) >> (a2 >> 13)) & 1u) ^ 1u; SPC.psw |= v; SPC.cyc += 5; break; // OR1 C, /m.b
      case 0x4A: a2 = spc_f16(); a = a2 & 0x1FFFu; v = (spc_rd(a) >> (a2 >> 13)) & 1u; if (!v) SPC.psw &= (uint8_t)~SP_C; SPC.cyc += 4; break;
      case 0x6A: a2 = spc_f16(); a = a2 & 0x1FFFu; v = (spc_rd(a) >> (a2 >> 13)) & 1u; if (v) SPC.psw &= (uint8_t)~SP_C; SPC.cyc += 4; break;
      case 0x8A: a2 = spc_f16(); a = a2 & 0x1FFFu; v = (spc_rd(a) >> (a2 >> 13)) & 1u; SPC.psw ^= v; SPC.cyc += 5; break;
      case 0xAA: a2 = spc_f16(); a = a2 & 0x1FFFu; v = (spc_rd(a) >> (a2 >> 13)) & 1u; SPC.psw = (uint8_t)((SPC.psw & ~SP_C) | v); SPC.cyc += 4; break;
      case 0xCA: a2 = spc_f16(); a = a2 & 0x1FFFu; v = (uint8_t)(1u << (a2 >> 13)); spc_wr(a, (SPC.psw & SP_C) ? (uint8_t)(spc_rd(a) | v) : (uint8_t)(spc_rd(a) & ~v)); SPC.cyc += 6; break;
      case 0xEA: a2 = spc_f16(); a = a2 & 0x1FFFu; spc_wr(a, (uint8_t)(spc_rd(a) ^ (1u << (a2 >> 13)))); SPC.cyc += 5; break;
      case 0xDF: { // DAA
        if ((SPC.psw & SP_C) || SPC.a > 0x99u) { SPC.a = (uint8_t)(SPC.a + 0x60u); SPC.psw |= SP_C; }
        if ((SPC.psw & SP_H) || (SPC.a & 0x0Fu) > 9u) SPC.a = (uint8_t)(SPC.a + 0x06u);
        spc_nz(SPC.a); SPC.cyc += 3; break;
      }
      case 0xBE: { // DAS
        if (!(SPC.psw & SP_C) || SPC.a > 0x99u) { SPC.a = (uint8_t)(SPC.a - 0x60u); SPC.psw &= (uint8_t)~SP_C; }
        if (!(SPC.psw & SP_H) || (SPC.a & 0x0Fu) > 9u) SPC.a = (uint8_t)(SPC.a - 0x06u);
        spc_nz(SPC.a); SPC.cyc += 3; break;
      }
      case 0xEF: case 0xFF: SPC.cyc = target_cyc; break; // SLEEP / STOP
      default: SPC.cyc += 2; break;
    }
  }
  spc_sync_timers(SPC.cyc);
}

static void spc_cpy_str(char *dst, int cap, const uint8_t *src, int maxn) {
  int o = 0;
  for (int i = 0; i < maxn && src[i] && o < cap - 1; i++) {
    uint8_t c = src[i];
    if (c >= 0x20 && c < 0x7F) dst[o++] = (char)c;
  }
  while (o > 0 && dst[o - 1] == ' ') o--;
  dst[o] = 0;
}

static int spc_start(const uint8_t *raw, uint32_t size, char *title, int title_cap, char *err, int err_cap) {
  (void)err_cap;
  SPC_active = 0;
  title[0] = 0;
  if (!raw || size < 0x10180u || memcmp(raw, "SNES-SPC700 Sound File Data", 27) != 0) {
    strcpy(err, "SPC: bad header");
    return -1;
  }

  // Load 64 KB ARAM + 128-byte DSP registers
  memcpy(con_ram, raw + 0x100u, 65536u);
  memset(&SPC, 0, sizeof(SPC));
  memset(&SIO, 0, sizeof(SIO));
  memset(&DSP, 0, sizeof(DSP));

  SPC.pc  = (uint16_t)raw[0x25] | ((uint16_t)raw[0x26] << 8);
  SPC.a   = raw[0x27];
  SPC.x   = raw[0x28];
  SPC.y   = raw[0x29];
  SPC.psw = raw[0x2A];
  SPC.sp  = raw[0x2B];

  SIO.ctrl     = con_ram[0xF1];
  SIO.dsp_addr = con_ram[0xF2];
  for (int i = 0; i < 4; i++) SIO.port_in[i] = con_ram[0xF4 + i];
  for (int t = 0; t < 3; t++) {
    SIO.tmr_target[t] = con_ram[0xFA + t];
    SIO.tmr_out[t]    = con_ram[0xFD + t] & 0x0Fu;
    SIO.tmr_cyc[t]    = (t == 2) ? 16 : 128;
  }
  if (size >= 0x10200u) memcpy(SIO.extra_ram, raw + 0x101C0u, 64u);

  memcpy(DSP.reg, raw + 0x10100u, 128u);
  DSP.noise = 0x4000;
  DSP.echo_len = (uint32_t)(DSP.reg[0x7D] & 0x0Fu) * 1536u;
  if (DSP.echo_len == 0) DSP.echo_len = 4u;
  // Clear initial 32 kHz snapshot echo buffer so startup doesn't burst pitched-down stale reverb
  if (!(DSP.reg[0x6C] & 0x20u) && DSP.echo_len > 4u) {
    uint32_t eb = (uint32_t)DSP.reg[0x6D] << 8;
    for (uint32_t k = 0; k < DSP.echo_len; k++) con_ram[(eb + k) & 0xFFFFu] = 0;
  }

  // Trigger voices that were already active in the SPC snapshot (KON / ENVX)
  uint8_t kon = DSP.reg[0x4C];
  for (int c = 0; c < 8; c++) {
    if ((kon & (1u << c)) || DSP.reg[c * 16 + 8] > 0) {
      dsp_start_voice(c);
      if (DSP.reg[c * 16 + 8] > 0) DSP.v[c].env = (int32_t)DSP.reg[c * 16 + 8] << 4;
    }
  }

  // Parse ID666 metadata (song + game title + duration)
  uint32_t dur_s = 180u;
  if (raw[0x23] == 26u) {
    char song[36], game[36];
    spc_cpy_str(song, sizeof(song), raw + 0x2E, 32);
    spc_cpy_str(game, sizeof(game), raw + 0x4E, 32);
    int o = 0;
    if (game[0]) {
      for (int i = 0; game[i] && o < title_cap - 1; i++) title[o++] = game[i];
      if (song[0] && o + 3 < title_cap) { title[o++] = ' '; title[o++] = '-'; title[o++] = ' '; }
    }
    for (int i = 0; song[i] && o < title_cap - 1; i++) title[o++] = song[i];
    title[o] = 0;

    // Text-format duration at 0xA9..0xAB
    if (raw[0xA9] >= '0' && raw[0xA9] <= '9') {
      uint32_t d = 0;
      for (int i = 0; i < 3 && raw[0xA9 + i] >= '0' && raw[0xA9 + i] <= '9'; i++)
        d = d * 10u + (uint32_t)(raw[0xA9 + i] - '0');
      if (d >= 5u && d <= 999u) dur_s = d;
    }
  }

  SPC_samps_played = 0;
  SPC_total_samps  = dur_s * CON_SR;
  SPC_active = 1;
  return 0;
}

static int spc_render(int32_t *bl, int32_t *br, int n) {
  if (!SPC_active) return 1;
  // Run SPC700 + native 24 kHz S-DSP in 32-sample chunks (1.33 ms = 750 Hz DSP update rate)
  SIO.cyc_rem += n * 2;
  int32_t run_c = n * 42;
  while (SIO.cyc_rem >= 3) { SIO.cyc_rem -= 3; run_c++; }
  SPC.cyc -= run_c;
  SIO.tmr_last_cyc -= run_c;
  spc700_run(0);
  dsp_render_24k(bl, br, n);
  SPC_samps_played += (uint32_t)n;
  if (SPC_samps_played >= SPC_total_samps) { SPC_active = 0; return 1; }
  return 0;
}

static void spc_stop(void) { SPC_active = 0; }

static void spc_info(fmt_info_t *o) {
  o->channels = 8;
  o->samples = 1;
  o->order = 0;
  o->pattern = (int)(SPC_samps_played / (CON_SR * 2u));
  o->row = (int)((SPC_samps_played / 750u) & 63u);
  o->song_len = (int)(SPC_total_samps / (CON_SR * 2u));
  o->speed = 1;
  o->bpm = 60;
}

static void spc_vu(uint8_t *vu, int max_ch) {
  for (int i = 0; i < 8 && i < max_ch; i++) vu[i] = DSP.v[i].vu;
}

static int spc_pos(uint32_t *cur_s, uint32_t *tot_s) {
  if (cur_s) *cur_s = SPC_samps_played / CON_SR;
  if (tot_s) *tot_s = SPC_total_samps / CON_SR;
  return 2;
}

const con_backend_t con_be_spc = {
  spc_start, spc_render, spc_stop, spc_info, spc_vu, spc_pos
};
