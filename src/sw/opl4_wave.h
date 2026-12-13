// Pure-integer block-rendered Yamaha YMF278B (OPL4) 24-channel wavetable synthesizer
// for 75 MHz RV32IM + yrw801.rom (2 MB ROM + 2 MB Wave RAM in upper SDRAM).
#pragma once
#include <stdint.h>

#define OPL4_ROM_CACHE (0x10000000u + 0x01A00000u) // immutable 2 MB yrw801.rom cache in SDRAM
#define OPL4_MEM_BASE  (0x10000000u + 0x01C00000u) // active 4 MB OPL4 workspace (upper 4 MB of 32 MB SDRAM)
#define OPL4_ROM_BASE  (OPL4_MEM_BASE)             // 0x000000..0x1FFFFF: active ROM / 0x84 patch space (2 MB)
#define OPL4_RAM_BASE  (OPL4_MEM_BASE + 0x200000u) // 0x200000..0x3FFFFF: Wave RAM / 0x87 patch space (2 MB)
#define OPL4_ROM_SIZE  0x200000u
#define OPL4_RAM_SIZE  0x200000u

typedef struct {
  uint32_t base;      // 22-bit byte address in 4 MB OPL4 address space
  uint32_t pos;       // Q16.16 sample position
  uint32_t step;      // Q16.16 sample step per 24,000 Hz output sample
  uint32_t loop_q16;  // loop16 << 16
  uint32_t end_q16;   // end_n << 16 (clamped within 4 MB)
  uint32_t span_q16;  // end_q16 - loop_q16 (0 if non-looping / invalid)
  int32_t  eg;        // Q16 attenuation: 0 (max) .. (1023 << 16) (silent)
  int32_t  sl_eg;     // Q16 sustain attenuation
  int32_t  atk_step;  // Q16 attack rate per 24 kHz sample
  int32_t  d1_step;   // Q16 decay1 step per 24 kHz sample
  int32_t  d2_step;   // Q16 decay2/sustain step per 24 kHz sample
  int32_t  rel_step;  // Q16 release step per 24 kHz sample
  int32_t  tl_cur;    // Q10 current smoothed TL (0..127<<10)
  int32_t  tl_tgt;    // Q10 target TL
  uint16_t panl;      // 0..1023 attenuation
  uint16_t panr;      // 0..1023 attenuation
  uint8_t  fmt;       // 0=8-bit, 1/3=12-bit, 2=16-bit
  uint8_t  eg_state;  // 0=off, 1=attack, 2=decay, 3=sustain, 4=release, 5=reverb
  uint8_t  kon;       // 0/1
  uint8_t  damp;      // reg 0x68 bit 6
  uint8_t  reverb;    // reg 0x38 bit 3 (pseudo-reverb)
  uint8_t  vu;        // 0..255 for OCP UI
} opl4_ch_t;

typedef struct {
  uint8_t  *mem;      // pointer to 4 MB contiguous ROM (0..2MB-1) + RAM (2MB..4MB-1)
  uint8_t   regs[256];
  uint32_t  mem_addr; // 22-bit memory access pointer (regs 0x03..0x05)
  uint8_t   mix_fm_l, mix_fm_r;   // reg 0xF8 (0..7)
  uint8_t   mix_w_l,  mix_w_r;    // reg 0xF9 (0..7)
  uint8_t   rom_ok;   // 1 if yrw801.rom was loaded
  opl4_ch_t ch[24];
} opl4_wave_t;

void opl4_wave_init(opl4_wave_t *w, uint8_t *mem4mb, int rom_ok);
void opl4_wave_write(opl4_wave_t *w, uint8_t reg, uint8_t val);
void opl4_wave_fm_scale(const opl4_wave_t *w, int32_t *ml, int32_t *mr);
// Render 'n' stereo samples (1..32) at 24,000 Hz, accumulating into bl[0..n-1], br[0..n-1]
void opl4_wave_render(opl4_wave_t *w, int32_t *bl, int32_t *br, int n);
