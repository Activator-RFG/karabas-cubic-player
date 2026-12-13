// Ultra-fast block-rendered pure-integer OPL / OPL2 / OPL3 synthesizer for 75 MHz RV32IM
// Native 24,000 Hz block renderer (channel-outer, sample-inner, register-resident):
//   - All 8 OPL3 waveforms in a 4 KB D-cache-resident table (derived from exact Yamaha logsin/exp)
//   - 9 channels (OPL2) or 18 channels (OPL3), 2-op & 4-op FM, stereo panning, rhythm mode
//   - < 8 MIPS even with all 18 OPL3 channels active simultaneously!
#pragma once
#include <stdint.h>

#define FAST_OPL_SR 24000u

typedef struct {
  uint32_t phase;      // Q20 phase (bits 19:12 = 8-bit waveform index 0..255)
  uint32_t inc;        // Q20 phase increment per 24 kHz sample
  int32_t  eg;         // Q16 attenuation: 0 (max) .. (511 << 16) (silence)
  int32_t  sl_eg;      // Q16 sustain level
  int32_t  atk_step;   // Q16 attack rate per 24 kHz sample
  int32_t  dec_step;   // Q16 decay step per 24 kHz sample
  int32_t  rel_step;   // Q16 release step per 24 kHz sample
  uint16_t tl_ksl;     // precomputed (tl << 3) + (ksl << 1) in 0..511 attenuation units
  int16_t  out;        // current linear output (-4095..+4095)
  int16_t  prev;       // previous output (for feedback)
  uint8_t  eg_state;   // 0=off, 1=attack, 2=decay, 3=sustain, 4=release
  uint8_t  key;        // bit 0 = melodic key, bit 1 = rhythm key
  uint8_t  reg20;      // AM(7), VIB(6), EGT(5), KSR(4), MULT(3:0)
  uint8_t  reg40;      // KSL(7:6), TL(5:0)
  uint8_t  reg60;      // AR(7:4), DR(3:0)
  uint8_t  reg80;      // SL(7:4), RR(3:0)
  uint8_t  wf;         // waveform 0..7
} fast_opl_op_t;

typedef struct {
  uint16_t fnum;       // 10-bit F-Number
  uint8_t  block;      // 3-bit octave
  uint8_t  fb;         // 3-bit feedback (0..7)
  uint8_t  con;        // 0=FM, 1=AM
  uint8_t  pan;        // bit 0 = L, bit 1 = R
  uint8_t  keyon;      // 0/1
  uint8_t  ksv;        // 4-bit key scale value
  uint8_t  vu;         // live channel activity 0..255 for OCP UI
} fast_opl_ch_t;

typedef struct {
  fast_opl_op_t op[36];
  fast_opl_ch_t ch[18];
  uint32_t lfsr;       // 23-bit rhythm noise LFSR
  uint32_t lfo_cnt;    // vibrato/tremolo sample counter
  uint8_t  newm;       // OPL3 mode (reg 0x105 bit 0)
  uint8_t  nts;        // note select (reg 0x08 bit 6)
  uint8_t  rhy;        // rhythm register (reg 0xBD)
  uint8_t  conn4;      // 4-op connection mask (reg 0x104 bits 5:0)
  uint8_t  trem_pos;   // tremolo phase 0..209
  uint8_t  trem_val;   // current tremolo attenuation (0..13)
  int8_t   vib_idx;    // current vibrato step (0..7)
} fast_opl_t;

void fast_opl_reset(fast_opl_t *c);
void fast_opl_write(fast_opl_t *c, uint16_t reg, uint8_t val);
// Render 'n' stereo samples (1..64) at 24,000 Hz, accumulating into bl[0..n-1], br[0..n-1]
void fast_opl_render(fast_opl_t *c, int32_t *bl, int32_t *br, int n);
