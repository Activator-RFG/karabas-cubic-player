// Philips SAA1099 sound chip emulator — pure-integer bare-metal C port of
// Dave Hooper's SAASound (BSD-3-Clause, the exact core used in ZXTune).
// Features:
//   - Exact Philips octave/offset double-buffering (m_bIgnoreOffsetData)
//   - Exact 18-bit Galois LFSR noise (x^18 + x^11 + 1, poly 0x20400)
//   - Exact hardware envelope generator (point (3)/(4) latching, 3/4-bit mid-wave switch, ext clock)
//   - Exact tone*(2-noise) mixing and PDM logical-AND amplitude*envelope table
//   - Power-of-two oversampling + integer DC-blocking high-pass filter
#pragma once
#include <stdint.h>

typedef struct {
  uint32_t cnt;
  uint32_t add;
  uint8_t  level;
  uint8_t  cur_off, cur_oct;
  uint8_t  nxt_off, nxt_oct;
  uint8_t  ignore_off;
  uint8_t  new_data;
  uint8_t  sync;
  uint8_t  conn_mode; // 0=none, 1=env, 2=noise
  uint8_t  conn_idx;  // 0 or 1
} saa_osc_t;

typedef struct {
  uint32_t cnt;
  uint32_t add_base;
  uint32_t add;
  uint32_t lfsr;
  uint8_t  source;    // 0..2=internal divider, 3=clocked by osc 0/3
  uint8_t  sync;
} saa_noise_t;

typedef struct {
  uint8_t  enabled;
  uint8_t  ended;
  uint8_t  looping;
  uint8_t  inv_right;
  uint8_t  ext_clk;
  uint8_t  nphases;
  uint8_t  shape;     // 0..7
  uint8_t  phase;
  uint8_t  pos;
  uint8_t  res;       // 1=4-bit, 2=3-bit
  uint8_t  new_data;
  uint8_t  next_data;
  uint8_t  left_lvl;
  uint8_t  right_lvl;
} saa_env_t;

typedef struct {
  uint8_t  left_lvl;
  uint8_t  right_lvl;
  uint8_t  last_byte;
  uint8_t  mix_mode;  // bit0=tone, bit1=noise
  uint8_t  mute;
  uint8_t  sync;
  uint8_t  use_env;
  uint8_t  env_idx;
  uint8_t  noise_idx;
  uint8_t  inter;     // 0, 1 or 2
} saa_amp_t;

typedef struct {
  uint32_t    clock;
  uint32_t    sample_rate;
  uint32_t    sr_limit;    // sample_rate << (12 + oversample)
  uint8_t     oversample;  // 0..3 -> 1x..8x
  uint8_t     cur_reg;
  uint8_t     out_enable;
  uint8_t     sync;
  uint8_t     regs[32];
  saa_osc_t   osc[6];
  saa_noise_t noise[2];
  saa_env_t   env[2];
  saa_amp_t   amp[6];
  // Per-chip DC-blocking high-pass filter state (Q12 fixed point)
  int32_t     hp_l, hp_r;
  // Telemetry for Cubic Player UI
  uint8_t     vu[6];
  uint8_t     pan[6];      // 0=L .. 128=C .. 255=R
} saa1099_t;

// Initialize SAA1099 chip (clock typically 8000000 Hz, sample_rate 48000 or 24000, oversample 0..2)
void saa1099_init(saa1099_t *s, uint32_t clock, uint32_t sample_rate, uint8_t oversample);
void saa1099_clear(saa1099_t *s);
void saa1099_write_addr(saa1099_t *s, uint8_t reg);
void saa1099_write_data(saa1099_t *s, uint8_t data);
void saa1099_write(saa1099_t *s, uint8_t reg, uint8_t data);

// Render `n` stereo samples, ADDING into bl[0..n-1] and br[0..n-1] (16-bit signed scale).
void saa1099_render(saa1099_t *s, int32_t *bl, int32_t *br, int n);
