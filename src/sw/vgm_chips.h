// Pure-integer (zero-float) sound chip synthesizers for VGM/VGZ playback at 44,100 Hz on RV32IM:
//   - SN76489 / Sega PSG (+ Game Gear stereo)
//   - AY-3-8910 / YM2149
//   - YM2612 / OPN2 (6-channel 4-op FM + stereo + 8-bit DAC)
//   - YM2413 / OPLL (mapped onto Nuked OPL3 with authentic 15 ROM patches + user patch)
//   - Game Boy DMG (4 channels + stereo NR51)
//   - NES APU RP2A03 (2 Pulse + Triangle + Noise + DMC)
#pragma once
#include <stdint.h>
#include "opl3/fast_opl.h"

#define VGM_SR 24000u

// ---- 1. SN76489 / Sega PSG ----
typedef struct {
  uint32_t clock;
  uint32_t step_q16;       // chip ticks per output sample in Q16 (clock / (16 * 44100))
  uint32_t acc;
  uint16_t tone_per[3];
  int32_t  tone_cnt[3];
  int8_t   tone_out[3];
  uint8_t  vol[4];         // 0=max .. 15=off
  uint8_t  noise_reg;
  int32_t  noise_cnt;
  int8_t   noise_out;
  uint16_t lfsr;
  uint16_t lfsr_tap;       // 0x0009 (Sega) or 0x0003
  uint8_t  lfsr_bits;      // 16 (Sega) or 15
  uint8_t  latch;
  uint8_t  gg_pan;         // 0xFF = all L+R
  uint8_t  vu[4];
} vgm_sn_t;

void vgm_sn_init(vgm_sn_t *s, uint32_t clock, uint16_t tap, uint8_t bits);
void vgm_sn_write(vgm_sn_t *s, uint8_t val);
void vgm_sn_stereo(vgm_sn_t *s, uint8_t val);
void vgm_sn_step(vgm_sn_t *s, int32_t *ol, int32_t *or_);
void vgm_sn_render(vgm_sn_t *s, int32_t *bl, int32_t *br, int n);

// ---- 2. AY-3-8910 / YM2149 ----
typedef struct {
  uint32_t clock;
  uint8_t  regs[16];
  uint32_t tph[3];
  uint32_t tinc[3];        // precomputed Q16 half-period step per VGM_SR sample
  uint32_t nph;
  uint32_t ninc;
  uint32_t lfsr;
  int8_t   nout;
  uint32_t eph;
  uint32_t einc_ph;
  int8_t   evol, einc, ehold, eshape;
  uint8_t  vu[3];
  uint8_t  ym2149_mono;    // 1 = Atari ST unipolar equal-weight mono YM2149F
} vgm_ay_t;

void vgm_ay_init(vgm_ay_t *a, uint32_t clock);
void vgm_ay_write(vgm_ay_t *a, uint8_t reg, uint8_t val);
void vgm_ay_step(vgm_ay_t *a, int32_t *ol, int32_t *or_);
void vgm_ay_render(vgm_ay_t *a, int32_t *bl, int32_t *br, int n);

// ---- 3. YM2612 / OPN2 (6-ch 4-op FM + 8-bit DAC) ----
typedef struct {
  uint8_t  dt, mul, tl, ks, ar, dr, sr, sl, rr, ssg;
  uint8_t  kc;             // 5-bit keycode (block<<2 | fnum>>9) for KSR & detune
  uint8_t  ssg_inv;        // SSG-EG phase inversion state
  uint32_t phase;          // Q20 phase (bits 19:10 = 10-bit table index)
  uint32_t inc;
  int32_t  eg_level;       // 0..1023 (0 = max volume, 1023 = silence)
  uint8_t  eg_state;       // 0=off, 1=attack, 2=decay, 3=sustain, 4=release
  uint8_t  key;
  int32_t  out, prev;
} ym2612_op_t;

typedef struct {
  ym2612_op_t op[4];       // logical order S1(0), S2(1), S3(2), S4(3)
  uint16_t fnum;
  uint8_t  block;
  uint8_t  alg, fb;
  uint8_t  pan;            // bit 7 = L, bit 6 = R
  uint8_t  latch_hi;
  int32_t  fb1, fb2;
  int16_t  last_out;
  uint8_t  vu;
} ym2612_ch_t;

typedef struct {
  uint32_t clock;
  uint32_t freq_scale;     // Q16 multiplier vs 7,670,454 Hz NTSC MD clock
  ym2612_ch_t ch[6];
  uint16_t ch3_fnum[3];
  uint8_t  ch3_block[3];
  uint8_t  ch3_latch[3];
  uint8_t  ch3_mode;
  uint8_t  dac_en;
  int16_t  dac_sample;
  uint32_t eg_cnt;
  uint32_t eg_acc;         // fractional Q16 EG tick accumulator
  uint32_t eg_step_q16;    // (clock / 432) / VGM_SR in Q16
  uint8_t  dac_vu;
} vgm_ym2612_t;

void vgm_ym2612_init(vgm_ym2612_t *y, uint32_t clock);
void vgm_ym2612_write(vgm_ym2612_t *y, int port, uint8_t reg, uint8_t val);
void vgm_ym2612_dac(vgm_ym2612_t *y, uint8_t val);
void vgm_ym2612_step(vgm_ym2612_t *y, int32_t *ol, int32_t *or_);
void vgm_ym2612_render(vgm_ym2612_t *y, int32_t *bl, int32_t *br, int n);

// ---- 4. YM2413 / OPLL -> Nuked OPL3 mapper ----
typedef struct {
  uint8_t  user_patch[8];
  uint8_t  inst_vol[9];
  uint8_t  fnum_lo[9];
  uint8_t  fnum_hi[9];
  uint8_t  rhythm;
  uint8_t  vu[9];
} vgm_opll_map_t;

void vgm_opll_init(vgm_opll_map_t *m, fast_opl_t *opl);
void vgm_opll_write(vgm_opll_map_t *m, fast_opl_t *opl, uint8_t reg, uint8_t val);

// ---- 5. Game Boy DMG (4 channels) ----
typedef struct {
  uint8_t  regs[64];       // NR10..NR52 + Wave RAM (0x30..0x3F -> idx 0x20..0x2F)
  uint32_t ph[4];
  uint32_t env_cnt[4];
  uint8_t  vol[4];
  uint8_t  on[4];
  uint16_t lfsr;
  uint32_t frame_acc;
  uint8_t  vu[4];
} vgm_gb_t;

void vgm_gb_init(vgm_gb_t *g);
void vgm_gb_write(vgm_gb_t *g, uint8_t reg, uint8_t val);
void vgm_gb_step(vgm_gb_t *g, int32_t *ol, int32_t *or_);
void vgm_gb_render(vgm_gb_t *g, int32_t *bl, int32_t *br, int n);

// ---- 6. NES APU RP2A03 (5 channels) ----
typedef struct {
  uint32_t clock;
  uint8_t  regs[32];
  uint32_t ph[4];
  uint8_t  tri_step;
  uint16_t lfsr;
  int16_t  dmc_out;
  uint8_t  vu[5];
} vgm_nes_t;

void vgm_nes_init(vgm_nes_t *n, uint32_t clock);
void vgm_nes_write(vgm_nes_t *n, uint8_t reg, uint8_t val);
void vgm_nes_step(vgm_nes_t *n, int32_t *ol, int32_t *or_);
void vgm_nes_render(vgm_nes_t *n, int32_t *bl, int32_t *br, int cnt);

// ---- 7. Konami K051649 / K052539 (SCC / SCC+, 5-ch 32-byte wavetable) ----
typedef struct {
  uint32_t clock;
  int8_t   wave[5][32];
  uint16_t freq[5];        // 12-bit divider
  uint32_t ph[5];          // Q16 wave index (bits 20:16 = 0..31)
  uint32_t inc[5];         // precomputed Q16 wave step per VGM_SR sample
  uint8_t  vol[5];         // 0..15
  uint8_t  keyon;          // 5-bit channel enable mask
  uint8_t  scc_plus;       // 1 once port 4 (SCC+ independent ch5 wave) is written
  uint8_t  vu[5];
} vgm_scc_t;

void vgm_scc_init(vgm_scc_t *s, uint32_t clock);
void vgm_scc_write(vgm_scc_t *s, uint8_t port, uint8_t reg, uint8_t val);
void vgm_scc_step(vgm_scc_t *s, int32_t *ol, int32_t *or_);
void vgm_scc_render(vgm_scc_t *s, int32_t *bl, int32_t *br, int n);

// ---- 8. Hudson HuC6280 (PC Engine / TurboGrafx-16, 6-ch stereo wavetable) ----
typedef struct {
  uint32_t clock;
  uint32_t step_q16;       // clock / 44100 in Q16
  uint32_t acc;
  uint8_t  sel;
  uint8_t  bal;            // global balance: hi=L, lo=R (0..15)
  uint8_t  wave[6][32];    // 5-bit unsigned (0..31)
  uint8_t  widx[6];
  uint8_t  wpos[6];
  uint16_t freq[6];
  int32_t  cnt[6];
  uint8_t  ctrl[6];        // bit7=on, bit6=DDA, bits4:0=vol
  uint8_t  pan[6];         // hi=L, lo=R (0..15)
  uint8_t  dda[6];
  uint8_t  noise_ctrl[2];  // ch 4 & 5
  int32_t  noise_cnt[2];
  uint32_t lfsr[2];
  uint8_t  vu[6];
} vgm_huc_t;

void vgm_huc_init(vgm_huc_t *h, uint32_t clock);
void vgm_huc_write(vgm_huc_t *h, uint8_t reg, uint8_t val);
void vgm_huc_step(vgm_huc_t *h, int32_t *ol, int32_t *or_);
void vgm_huc_render(vgm_huc_t *h, int32_t *bl, int32_t *br, int n);
