// Project AY (.ay ZXAYEMUL) player for Cubic Player (Karabas Edition).
// Block-level register-cached Z80 execution with timestamped OUT event replay:
//   - ZX Spectrum 128K AY-3-8910 / YM2149 (ports 0xFFFD / 0xBFFD)
//   - Amstrad CPC PPI AY (ports 0xF4xx / 0xF6xx, auto-switches to 1.0 MHz clock)
//   - ZX Spectrum 48K 1-bit Beeper (port 0xFE bit 4, exact T-state box filter + speaker LPF)
//   - AY Digital Sample DAC (tone+noise disabled, exact T-state box filter + DC blocker)
#include <string.h>
#include <stdint.h>
#include "ay_emul_fpga.h"
#include "z80_mini.h"
#include "vgm_chips.h"
#include "audio.h"
#include "mixer.h"
#include "player_info.h"
#include "analysis.h"
#include "mmio.h"

#define AYE_SR              24000u
#define AYE_FRAME_SAMPLES   480u    // 50 Hz at 24 kHz
#define AYE_FRAME_TSTATES   70908   // ZX Spectrum 128K frame (3.5469 MHz / 50 Hz)
#define AYE_DT_BASE         147     // 70908 = 480 * 147 + 348
#define AYE_DT_REM          348
#define AYE_BLK             32
#define AYE_MAX_CALL_PAIRS  256     // 512 48 kHz samples (~10.6 ms/call)
#define AYE_FILE_MAX        131072u
#define AYE_EV_CAP          1024u   // max OUTs in 4727 T-states is <430, so never overflows

extern uint8_t con_ram[];
#define AE_ram con_ram
static z80_out_ev_t AE_ev[AYE_EV_CAP];
static z80_t        AE_cpu;
static vgm_ay_t     AE_ay;

static int      AE_active, AE_ended, AE_paused;
static int      AE_vol = 64;
static uint32_t AE_file_size;
static char     AE_title[64], AE_err[48];

// Ports / chip state
static uint8_t  AE_ay_sel;
static uint8_t  AE_cpc_mode;
static uint8_t  AE_cpc_data;
static uint8_t  AE_cpc_ctrl;
static uint8_t  AE_ay_used;
static uint8_t  AE_ay_dac_used;
static uint16_t AE_ay_vol_writes_frame;
static int32_t  AE_dac_cur_l, AE_dac_cur_r;
static int32_t  AE_ay_dc_prev_l, AE_ay_dc_prev_r, AE_ay_dc_hp_l, AE_ay_dc_hp_r;
static int32_t  AE_ay_lp_l, AE_ay_lp_r;

static const uint16_t ae_ay_dac16[16] = {
      0,   100,   148,   210,   295,   405,   550,   740,
    990,  1320,  1750,  2300,  3000,  3900,  5020,  6400
};

// Beeper state (exact T-state box filter + DC blocker + Spectrum speaker LPF)
static uint8_t  AE_beeper;
static int32_t  AE_beep_prev_x, AE_beep_hp, AE_beep_lp;
static uint8_t  AE_beep_used;
static uint8_t  AE_beep_vu;

// Frame timing & duration (exact Bresenham: zero divisions!)
static uint32_t AE_frame_idx;
static uint32_t AE_total_frames;
static uint32_t AE_fade_frames;
static uint32_t AE_samp_in_frame;
static int32_t  AE_t_cur;
static int32_t  AE_t_rem;
static uint8_t  AE_nsubsongs;
static uint8_t  AE_cur_subsong;
static const uint8_t *AE_raw;
static int      AE_req_subsong = -1;

// Audio output & telemetry
static int16_t  AE_prev_l, AE_prev_r;
static int32_t  AE_last_l, AE_last_r, AE_peak_l, AE_peak_r;
static uint8_t  AE_vu[FMT_CHANNELS];
static int16_t  AE_beep_ring[64];
static uint8_t  AE_beep_rpos;

static uint16_t rd_be16(const uint8_t *p) { return (uint16_t)(((uint16_t)p[0] << 8) | p[1]); }
static int16_t  rd_sbe16(const uint8_t *p) { return (int16_t)rd_be16(p); }

static void ae_set_err(const char *s) {
  int i = 0;
  for (; s && s[i] && i < (int)sizeof(AE_err) - 1; i++) AE_err[i] = s[i];
  AE_err[i] = 0;
}

static const uint8_t *ae_rel_ptr(const uint8_t *base, uint32_t len, uint32_t field_off) {
  if (field_off + 2u > len) return NULL;
  int32_t rel = (int32_t)rd_sbe16(base + field_off);
  int32_t target = (int32_t)field_off + rel;
  if (target < 0 || (uint32_t)target >= len) return NULL;
  return base + (uint32_t)target;
}

static void ae_read_cstr(const uint8_t *base, uint32_t len, uint32_t field_off, char *dst, int cap) {
  dst[0] = 0;
  const uint8_t *p = ae_rel_ptr(base, len, field_off);
  if (!p) return;
  uint32_t rem = len - (uint32_t)(p - base);
  int o = 0;
  for (uint32_t i = 0; i < rem && p[i] && o < cap - 1; i++) {
    uint8_t c = p[i];
    if (c >= 0x20 && c < 0x7F) dst[o++] = (char)c;
  }
  while (o > 0 && dst[o - 1] == ' ') o--;
  dst[o] = 0;
}

static inline void ae_update_dac_level(void) {
  uint8_t mix = AE_ay.regs[7];
  int32_t dl = 0, dr = 0;
  for (int c = 0; c < 3; c++) {
    uint8_t rv = AE_ay.regs[8 + c];
    if ((mix & (1u << c)) && (mix & (8u << c)) && !(rv & 0x10u)) {
      int32_t d = (int32_t)ae_ay_dac16[rv & 15u];
      AE_ay.vu[c] = (uint8_t)((rv & 15u) * 17u);
      if (c == 0)      { dl += d << 1; dr += d >> 1; }
      else if (c == 1) { dl += d;      dr += d;      }
      else             { dl += d >> 1; dr += d << 1; }
    }
  }
  AE_dac_cur_l = dl;
  AE_dac_cur_r = dr;
}

static inline void ae_write_ay_reg(uint8_t reg, uint8_t val) {
  if (reg < 16u) {
    if (reg >= 7u && reg <= 10u) {
      AE_ay.regs[reg] = val;
    } else {
      vgm_ay_write(&AE_ay, reg, val);
    }
    AE_ay_used = 1;
    if (reg >= 7u && reg <= 10u) {
      if (reg >= 8u && ++AE_ay_vol_writes_frame > 6u) AE_ay_dac_used = 1;
      if (AE_ay_dac_used) ae_update_dac_level();
    }
  }
}

static inline void ae_apply_port(uint16_t port, uint8_t val) {
  // Amstrad CPC PPI AY ports (0xF4xx data, 0xF6xx control) — must be checked before 0xC002!
  if (__builtin_expect((port & 0xFD00u) == 0xF400u, 0)) {
    if ((port & 0x0200u) == 0u) {
      AE_cpc_data = val;
    } else {
      uint8_t c = val & 0xC0u;
      if (!AE_cpc_ctrl) {
        AE_cpc_ctrl = c;
      } else if (!c) {
        if (AE_cpc_ctrl == 0xC0u) {
          AE_ay_sel = AE_cpc_data;
          if (!AE_cpc_mode) { AE_cpc_mode = 1; AE_ay.clock = 1000000u; }
        } else if (AE_cpc_ctrl == 0x80u) {
          if (!AE_cpc_mode) { AE_cpc_mode = 1; AE_ay.clock = 1000000u; }
          ae_write_ay_reg(AE_ay_sel, AE_cpc_data);
        }
        AE_cpc_ctrl = 0;
      }
    }
    return;
  }
  if (__builtin_expect(AE_cpc_mode, 0)) return;

  // Fast path: ZX Spectrum 128K AY (0xBFFD/0xFFFD) & 48K Beeper (0xFE)
  if ((port & 0xC002u) == 0x8000u) {
    ae_write_ay_reg(AE_ay_sel, val);
  } else if ((port & 0xC002u) == 0xC000u) {
    AE_ay_sel = val;
  } else if ((port & 0x0001u) == 0u) {
    uint8_t nb = (val & 0x10u) ? 1u : 0u;
    if (nb != AE_beeper) { AE_beeper = nb; AE_beep_used = 1; }
  }
}

static uint8_t ae_z80_in(z80_t *z, uint16_t port) {
  (void)z;
  if (!AE_cpc_mode && ((port & 0xC002u) == 0xC000u)) {
    return (AE_ay_sel < 16u) ? AE_ay.regs[AE_ay_sel] : 0xFFu;
  }
  return 0xFFu;
}

static void ae_z80_out_fallback(z80_t *z, uint16_t port, uint8_t val) {
  (void)z;
  ae_apply_port(port, val);
}

void ay_emul_stop(void) {
  AE_active = 0;
  AE_ended = 0;
  AE_paused = 0;
  AE_prev_l = AE_prev_r = 0;
  AE_last_l = AE_last_r = AE_peak_l = AE_peak_r = 0;
  memset(AE_vu, 0, sizeof(AE_vu));
}

int ay_emul_start(const play_src_t *src, uint32_t size, play_progress_t progress) {
  ay_emul_stop();
  AE_err[0] = 0;
  AE_title[0] = 0;
  AE_file_size = size;
  if (!src || size < 0x20u) { ae_set_err("AY: file too small"); return -1; }
  if (size > AYE_FILE_MAX) { ae_set_err("AY: file over 128 KB"); return -1; }

  const uint8_t *raw = NULL;
  if (src->f) {
    uint32_t t0 = R_US;
    while (!(R_SDRAM & 1)) {
      if ((uint32_t)(R_US - t0) > 200000u) { ae_set_err("AY: SDRAM not ready"); return -1; }
    }
    uint8_t *dst = (uint8_t *)(uintptr_t)SDRAM_BASE;
    uint32_t off = 0;
    while (off < size) {
      uint32_t n = size - off;
      if (n > 4096u) n = 4096u;
      UINT got = 0;
      if (src_read((play_src_t *)src, off, dst + off, n, &got) != 0 || got == 0) {
        ae_set_err("AY: read error");
        return -1;
      }
      off += got;
      if (progress) progress(off, size);
    }
    raw = dst;
  } else {
    raw = src->mem;
  }

  if (memcmp(raw, "ZXAYEMUL", 8) != 0) {
    ae_set_err("AY: not ZXAYEMUL");
    return -1;
  }

  uint8_t last_idx = raw[16];
  uint8_t first_idx = raw[17];
  if (first_idx > last_idx) first_idx = 0;
  AE_raw = raw;
  AE_nsubsongs = (uint8_t)(last_idx + 1u);
  if (AE_req_subsong >= 0 && AE_req_subsong < (int)AE_nsubsongs) first_idx = (uint8_t)AE_req_subsong;
  AE_cur_subsong = first_idx;

  const uint8_t *desc_base = ae_rel_ptr(raw, size, 18);
  if (!desc_base) { ae_set_err("AY: bad song table"); return -1; }
  uint32_t desc_off = (uint32_t)(desc_base - raw) + (uint32_t)first_idx * 4u;
  if (desc_off + 4u > size) { ae_set_err("AY: bad song index"); return -1; }

  char author[40], song_title[40];
  ae_read_cstr(raw, size, 12, author, (int)sizeof(author));
  ae_read_cstr(raw, size, desc_off, song_title, (int)sizeof(song_title));
  {
    int o = 0;
    for (int i = 0; author[i] && o < (int)sizeof(AE_title) - 1; i++) AE_title[o++] = author[i];
    if (song_title[0]) {
      if (o > 0 && o + 3 < (int)sizeof(AE_title)) { AE_title[o++] = ' '; AE_title[o++] = '-'; AE_title[o++] = ' '; }
      for (int i = 0; song_title[i] && o < (int)sizeof(AE_title) - 1; i++) AE_title[o++] = song_title[i];
    }
    AE_title[o] = 0;
  }

  const uint8_t *mdata = ae_rel_ptr(raw, size, desc_off + 2u);
  if (!mdata) { ae_set_err("AY: bad song data"); return -1; }
  uint32_t mdata_off = (uint32_t)(mdata - raw);
  if (mdata_off + 14u > size) { ae_set_err("AY: truncated song data"); return -1; }

  uint16_t total_len = rd_be16(mdata + 4);
  uint16_t fade_len  = rd_be16(mdata + 6);
  uint16_t reg_val   = rd_be16(mdata + 8);

  const uint8_t *ptrs = ae_rel_ptr(raw, size, mdata_off + 10u);
  const uint8_t *blks = ae_rel_ptr(raw, size, mdata_off + 12u);
  if (!ptrs || !blks) { ae_set_err("AY: bad pointers/blocks"); return -1; }
  uint32_t ptrs_off = (uint32_t)(ptrs - raw);
  uint32_t blks_off = (uint32_t)(blks - raw);
  if (ptrs_off + 6u > size || blks_off + 6u > size) { ae_set_err("AY: truncated blocks"); return -1; }

  uint16_t sp_val    = rd_be16(ptrs + 0);
  uint16_t init_addr = rd_be16(ptrs + 2);
  uint16_t play_addr = rd_be16(ptrs + 4);

  // Exact ZXTune MemoryDumpBuilder memory map (ay.cpp:343-348)
  memset(AE_ram, 0xC9, 0x0100);
  memset(AE_ram + 0x0100, 0xFF, 0x3F00);
  memset(AE_ram + 0x4000, 0x00, 0xC000);
  AE_ram[0x0038] = 0xFB; // EI; (0x0039 = 0xC9 RET)

  // Load memory blocks
  uint16_t first_blk_addr = 0;
  int loaded_blocks = 0;
  for (uint32_t bo = blks_off; bo + 2u <= size; bo += 6u) {
    uint16_t addr = rd_be16(raw + bo);
    if (addr == 0) break;
    if (bo + 6u > size) break;
    uint16_t bsz = rd_be16(raw + bo + 2u);
    const uint8_t *bsrc = ae_rel_ptr(raw, size, bo + 4u);
    if (!loaded_blocks) first_blk_addr = addr;
    if (bsrc) {
      uint32_t avail = size - (uint32_t)(bsrc - raw);
      uint32_t max_ram = 0x10000u - (uint32_t)addr;
      uint32_t n = bsz;
      if (n > avail) n = avail;
      if (n > max_ram) n = max_ram;
      memcpy(AE_ram + addr, bsrc, n);
    }
    loaded_blocks++;
    if (loaded_blocks > 256) break;
  }
  if (!loaded_blocks) { ae_set_err("AY: no memory blocks"); return -1; }

  if (init_addr == 0) init_addr = first_blk_addr;

  // Install ZXTune IM1 or IM2 player stub at 0x0000
  if (play_addr != 0) {
    static const uint8_t im1_stub[13] = {
      0xF3, 0xCD, 0, 0, 0xED, 0x56, 0xFB, 0x76, 0xCD, 0, 0, 0x18, 0xF7
    };
    memcpy(AE_ram, im1_stub, sizeof(im1_stub));
    AE_ram[2] = (uint8_t)(init_addr & 0xFF); AE_ram[3] = (uint8_t)(init_addr >> 8);
    AE_ram[9] = (uint8_t)(play_addr & 0xFF); AE_ram[10] = (uint8_t)(play_addr >> 8);
  } else {
    static const uint8_t im2_stub[10] = {
      0xF3, 0xCD, 0, 0, 0xED, 0x5E, 0xFB, 0x76, 0x18, 0xFA
    };
    memcpy(AE_ram, im2_stub, sizeof(im2_stub));
    AE_ram[2] = (uint8_t)(init_addr & 0xFF); AE_ram[3] = (uint8_t)(init_addr >> 8);
  }

  // Initialize Z80 registers + inline OUT event buffer
  z80_reset(&AE_cpu, AE_ram, ae_z80_in, ae_z80_out_fallback, NULL);
  AE_cpu.ev_buf = AE_ev;
  AE_cpu.ev_cnt = 0;
  AE_cpu.ev_cap = AYE_EV_CAP;

  uint8_t rh = (uint8_t)(reg_val >> 8), rl = (uint8_t)(reg_val & 0xFF);
  AE_cpu.a = AE_cpu.b = AE_cpu.d = AE_cpu.h = rh;
  AE_cpu.f = AE_cpu.c = AE_cpu.e = AE_cpu.l = rl;
  AE_cpu.a2 = AE_cpu.b2 = AE_cpu.d2 = AE_cpu.h2 = rh;
  AE_cpu.f2 = AE_cpu.c2 = AE_cpu.e2 = AE_cpu.l2 = rl;
  AE_cpu.ix = AE_cpu.iy = reg_val;
  AE_cpu.sp = sp_val;
  AE_cpu.i = 0;
  AE_cpu.r = rl;
  AE_cpu.pc = 0;

  // Initialize AY chip & playback state
  vgm_ay_init(&AE_ay, 1773400u);
  AE_ay_sel = 0;
  AE_cpc_mode = 0;
  AE_cpc_data = 0;
  AE_cpc_ctrl = 0;
  AE_ay_used = 0;
  AE_ay_dac_used = 0;
  AE_ay_vol_writes_frame = 0;
  AE_dac_cur_l = AE_dac_cur_r = 0;
  AE_ay_dc_prev_l = AE_ay_dc_prev_r = 0;
  AE_ay_dc_hp_l = AE_ay_dc_hp_r = 0;
  AE_ay_lp_l = AE_ay_lp_r = 0;

  AE_beeper = 0;
  AE_beep_prev_x = 0;
  AE_beep_hp = 0;
  AE_beep_lp = 0;
  AE_beep_used = 0;
  AE_beep_vu = 0;
  memset(AE_beep_ring, 0, sizeof(AE_beep_ring));
  AE_beep_rpos = 0;

  AE_frame_idx = 0;
  AE_total_frames = total_len ? (uint32_t)total_len : 9000u; // default 180s
  AE_fade_frames = fade_len;
  AE_samp_in_frame = 0;
  AE_t_cur = 0;
  AE_t_rem = 0;
  AE_active = 1;
  AE_ended = 0;
  AE_paused = 0;
  return 0;
}

void ay_emul_service(void) {
  if (!AE_active || AE_paused) return;
  int free_sp = audio_free();
  int pairs_left = free_sp >> 1;
  if (pairs_left <= 0) return;
  if (pairs_left > AYE_MAX_CALL_PAIRS) pairs_left = AYE_MAX_CALL_PAIRS;

  int32_t bl[AYE_BLK], br[AYE_BLK];
  int32_t al_tmp[AYE_BLK], ar_tmp[AYE_BLK];
  int32_t dt_arr[AYE_BLK];
  int32_t vol = AE_vol;
  int16_t pl = AE_prev_l, pr = AE_prev_r;
  int32_t pk_l = AE_peak_l, pk_r = AE_peak_r;
  int32_t last_l = AE_last_l, last_r = AE_last_r;
  int total_out = 0;

  while (pairs_left > 0 && AE_active) {
    int rem_in_frame = (int)(AYE_FRAME_SAMPLES - AE_samp_in_frame);
    int n = pairs_left < AYE_BLK ? pairs_left : AYE_BLK;
    if (n > rem_in_frame) n = rem_in_frame;

    if (AE_samp_in_frame == 0 && AE_frame_idx > 0) {
      z80_irq(&AE_cpu, 0xFFu);
    }

    // Compute exact T-state boundaries for this block via zero-division Bresenham
    int32_t blk_t0 = AE_t_cur;
    int32_t blk_t1 = blk_t0;
    int32_t tr = AE_t_rem;
    for (int i = 0; i < n; i++) {
      int32_t dt = AYE_DT_BASE;
      tr += AYE_DT_REM;
      if (tr >= (int32_t)AYE_FRAME_SAMPLES) { tr -= (int32_t)AYE_FRAME_SAMPLES; dt = AYE_DT_BASE + 1; }
      dt_arr[i] = dt;
      blk_t1 += dt;
    }
    AE_t_cur = blk_t1;
    AE_t_rem = tr;

    // Run Z80 ONCE for the entire block (leaf register-cached loop, zero per-sample overhead!)
    AE_cpu.ev_cnt = 0;
    if (!AE_cpu.halted) {
      z80_run_until(&AE_cpu, blk_t1);
    } else {
      AE_cpu.tstates = blk_t1;
    }

    memset(bl, 0, (size_t)n * sizeof(int32_t));
    memset(br, 0, (size_t)n * sizeof(int32_t));

    uint32_t ev_cnt = AE_cpu.ev_cnt;
    if (ev_cnt == 0 && !AE_beep_used && !AE_ay_dac_used) {
      // Ultra-fast block path for normal 50 Hz AY songs (no OUTs in this block)
      if (AE_ay_used) {
        vgm_ay_render(&AE_ay, bl, br, n);
        for (int i = 0; i < n; i++) { bl[i] <<= 1; br[i] <<= 1; }
      }
    } else {
      // Exact T-state event replay across the block (AY + AY Digital DAC + 48K Beeper)
      uint32_t ev_i = 0;
      int32_t t0 = blk_t0;
      int32_t bpeak = 0;
      int ay_seg_start = 0;

      for (int i = 0; i < n; i++) {
        int32_t dt = dt_arr[i];
        int32_t t1 = t0 + dt;
        int32_t cur_t = t0;
        int32_t hi_t = 0;
        int32_t dac_acc_l = 0, dac_acc_r = 0;
        int ay_changed_here = 0;

        while (ev_i < ev_cnt) {
          int32_t et = AE_ev[ev_i].t;
          if (et > t1 && i < n - 1) break;
          if (et < cur_t) et = cur_t;
          if (et > t1) et = t1;
          int32_t seg = et - cur_t;
          if (seg > 0) {
            if (AE_beeper) hi_t += seg;
            if (AE_ay_dac_used) {
              dac_acc_l += AE_dac_cur_l * seg;
              dac_acc_r += AE_dac_cur_r * seg;
            }
            cur_t = et;
          }
          uint32_t pv = AE_ev[ev_i].pv;
          uint16_t port = (uint16_t)(pv >> 8);
          // Flush accumulated AY tone/noise render before mutating AY regs
          if (AE_ay_used && i > ay_seg_start && ((port & 0xC002u) == 0x8000u || (port & 0xFF00u) == 0xF600u)) {
            uint8_t mix = AE_ay.regs[7];
            if ((mix & 0x3Fu) != 0x3Fu || ((AE_ay.regs[8] | AE_ay.regs[9] | AE_ay.regs[10]) & 0x10u)) {
              int seg_n = i - ay_seg_start;
              memset(al_tmp, 0, (size_t)seg_n * sizeof(int32_t));
              memset(ar_tmp, 0, (size_t)seg_n * sizeof(int32_t));
              vgm_ay_render(&AE_ay, al_tmp, ar_tmp, seg_n);
              for (int k = 0; k < seg_n; k++) { bl[ay_seg_start + k] += al_tmp[k] << 1; br[ay_seg_start + k] += ar_tmp[k] << 1; }
            }
            ay_seg_start = i;
            ay_changed_here = 1;
          }
          ae_apply_port(port, (uint8_t)pv);
          ev_i++;
        }
        (void)ay_changed_here;

        int32_t rem_t = t1 - cur_t;
        if (rem_t > 0) {
          if (AE_beeper) hi_t += rem_t;
          if (AE_ay_dac_used) {
            dac_acc_l += AE_dac_cur_l * rem_t;
            dac_acc_r += AE_dac_cur_r * rem_t;
          }
        }

        // AY Digital Sample DAC box-averaged sample (zero division: 443/65536 ~= 1/147.94)
        if (AE_ay_dac_used) {
          int32_t dl = (dac_acc_l * 443) >> 16;
          int32_t dr = (dac_acc_r * 443) >> 16;
          AE_ay_dc_hp_l = dl - AE_ay_dc_prev_l + ((AE_ay_dc_hp_l * 250) >> 8);
          AE_ay_dc_hp_r = dr - AE_ay_dc_prev_r + ((AE_ay_dc_hp_r * 250) >> 8);
          AE_ay_dc_prev_l = dl;
          AE_ay_dc_prev_r = dr;
          AE_ay_lp_l += (AE_ay_dc_hp_l - AE_ay_lp_l) >> 1;
          AE_ay_lp_r += (AE_ay_dc_hp_r - AE_ay_lp_r) >> 1;
          bl[i] += AE_ay_lp_l;
          br[i] += AE_ay_lp_r;
        }

        // 48K Beeper box-averaged sample + DC blocker + warm Spectrum speaker 1-pole LPF
        if (AE_beep_used) {
          int32_t bx = hi_t * 140; // 0..20720 (exact, zero division)
          AE_beep_hp = bx - AE_beep_prev_x + ((AE_beep_hp * 250) >> 8);
          AE_beep_prev_x = bx;
          AE_beep_lp += (AE_beep_hp - AE_beep_lp) >> 1;
          int32_t bs = AE_beep_lp;
          if (bs > 24000) bs = 24000; else if (bs < -24000) bs = -24000;
          bl[i] += bs;
          br[i] += bs;
          AE_beep_ring[AE_beep_rpos++ & 63u] = (int16_t)bs;
          int32_t ba = bs < 0 ? -bs : bs;
          if (ba > bpeak) bpeak = ba;
        }

        t0 = t1;
      }

      // Render remaining AY tone/noise tail of this block in one contiguous call
      if (AE_ay_used && ay_seg_start < n) {
        uint8_t mix = AE_ay.regs[7];
        if ((mix & 0x3Fu) != 0x3Fu || ((AE_ay.regs[8] | AE_ay.regs[9] | AE_ay.regs[10]) & 0x10u)) {
          int seg_n = n - ay_seg_start;
          memset(al_tmp, 0, (size_t)seg_n * sizeof(int32_t));
          memset(ar_tmp, 0, (size_t)seg_n * sizeof(int32_t));
          vgm_ay_render(&AE_ay, al_tmp, ar_tmp, seg_n);
          for (int k = 0; k < seg_n; k++) { bl[ay_seg_start + k] += al_tmp[k] << 1; br[ay_seg_start + k] += ar_tmp[k] << 1; }
        }
      }

      if (AE_beep_used) {
        uint8_t bv = (uint8_t)(bpeak > 16320 ? 255 : (bpeak >> 6));
        AE_beep_vu = (bv > AE_beep_vu) ? bv : (uint8_t)((AE_beep_vu * 7u) >> 3);
      }
    }

    // Apply optional end-of-song fadeout
    int32_t fvol = vol;
    if (AE_fade_frames > 0 && AE_frame_idx >= AE_total_frames) {
      uint32_t fpos = AE_frame_idx - AE_total_frames;
      if (fpos >= AE_fade_frames) fvol = 0;
      else fvol = (int32_t)((uint32_t)vol * (AE_fade_frames - fpos) / AE_fade_frames);
    }

    for (int i = 0; i < n; i++) {
      int32_t sl = (bl[i] * fvol) >> 6;
      int32_t sr = (br[i] * fvol) >> 6;
      if (sl > 32767) sl = 32767; else if (sl < -32768) sl = -32768;
      if (sr > 32767) sr = 32767; else if (sr < -32768) sr = -32768;

      int16_t cl = (int16_t)sl, cr = (int16_t)sr;
      int16_t ml = (int16_t)(((int32_t)pl + cl) >> 1);
      int16_t mr = (int16_t)(((int32_t)pr + cr) >> 1);
      pl = cl; pr = cr;

#ifndef HOST
      MMIO(0x70) = ((uint32_t)(uint16_t)ml << 16) | (uint32_t)(uint16_t)mr;
      MMIO(0x70) = ((uint32_t)(uint16_t)cl << 16) | (uint32_t)(uint16_t)cr;
#else
      mixer_write(ml, mr);
      mixer_write(cl, cr);
#endif

      int32_t al = cl < 0 ? -cl : cl;
      int32_t ar = cr < 0 ? -cr : cr;
      if (al > pk_l) pk_l = al;
      if (ar > pk_r) pk_r = ar;
      last_l = cl; last_r = cr;
    }

    total_out += n << 1;
    AE_samp_in_frame += (uint32_t)n;
    pairs_left -= n;

    if (AE_samp_in_frame >= AYE_FRAME_SAMPLES) {
      AE_samp_in_frame = 0;
      AE_frame_idx++;
      AE_ay_vol_writes_frame = 0;
      AE_t_cur = 0;
      AE_t_rem = 0;
      AE_cpu.tstates -= AYE_FRAME_TSTATES;
      if (AE_cpu.tstates < 0) AE_cpu.tstates = 0;
      for (int c = 0; c < 3; c++) AE_vu[c] = AE_ay.vu[c];
      AE_vu[3] = AE_beep_vu;
      if (AE_frame_idx >= AE_total_frames + AE_fade_frames) {
        AE_active = 0;
        AE_ended = 1;
      }
    }
  }

  AE_prev_l = pl; AE_prev_r = pr;
  AE_peak_l = pk_l; AE_peak_r = pk_r;
  AE_last_l = last_l; AE_last_r = last_r;
#ifndef HOST
  if (total_out > 0) {
    audio_note_written(total_out);
    info_audio((int16_t)(pk_l > 32767 ? 32767 : pk_l), (int16_t)(pk_r > 32767 ? 32767 : pk_r));
  }
#endif
}

int ay_emul_active(void) { return AE_active; }
int ay_emul_finished(void) { return AE_ended; }
int ay_emul_pause(int on) {
  if (on < 0) AE_paused = !AE_paused;
  else AE_paused = on ? 1 : 0;
  return AE_paused;
}
int ay_emul_volume(void) { return AE_vol; }
int ay_emul_set_volume(int v) { if (v < 0) v = 0; if (v > 64) v = 64; AE_vol = v; return AE_vol; }
const char *ay_emul_title(void) { return AE_title; }
const char *ay_emul_error(void) { return AE_err; }

int ay_emul_position(uint32_t *cur, uint32_t *total) {
  if (!AE_active) return 0;
  if (cur) *cur = AE_frame_idx / 50u;
  if (total) *total = (AE_total_frames + AE_fade_frames) / 50u;
  return 2;
}

void ay_emul_info(fmt_info_t *o) {
  memset(o, 0, sizeof(*o));
  o->channels = AE_beep_used ? 4 : 3;
  o->samples = AE_nsubsongs;
  o->order = AE_cur_subsong;
  o->pattern = (int)(AE_frame_idx / 64u);
  o->row = (int)(AE_frame_idx & 63u);
  o->song_len = (int)(AE_total_frames / 64u);
  o->speed = 1;
  o->bpm = 50;
  o->size = AE_file_size;
}

void ay_emul_audio(fmt_audio_t *o) {
  memset(o, 0, sizeof(*o));
  o->level_l = AE_last_l; o->level_r = AE_last_r;
  o->peak_l = AE_peak_l;  o->peak_r = AE_peak_r;
  AE_peak_l = 0; AE_peak_r = 0;
  o->volume = AE_vol;
  o->paused = AE_paused;
  for (int i = 0; i < 4; i++) o->vu[i] = AE_vu[i];
}

int ay_emul_chan_scope(int ch, int16_t *out, int n) {
  if (!AE_active || !out || n <= 0) return 0;
  if (ch == 3 && AE_beep_used) {
    for (int i = 0; i < n; i++) out[i] = AE_beep_ring[(AE_beep_rpos - (uint8_t)n + (uint8_t)i) & 63u];
    return 1;
  }
  if (ch < 0 || ch >= 3) return 0;
  uint8_t v = AE_ay.vu[ch];
  if (v == 0) { memset(out, 0, (size_t)n * sizeof(int16_t)); return 1; }
  uint16_t per = (uint16_t)(AE_ay.regs[ch * 2] | ((AE_ay.regs[ch * 2 + 1] & 0x0Fu) << 8));
  if (per < 1) per = 1;
  uint32_t step = (1773400u / (16u * (uint32_t)per)) * 12u;
  uint32_t ph = AE_ay.tph[ch];
  int16_t amp = (int16_t)((int32_t)v * 96);
  for (int i = 0; i < n; i++) {
    ph += step;
    out[i] = (ph & 0x8000u) ? amp : (int16_t)-amp;
  }
  return 1;
}

int ay_emul_subsong(int delta, int *cur1, int *total) {
  if (!AE_active || !AE_raw || AE_nsubsongs <= 1u) return 0;
  int tot = (int)AE_nsubsongs;
  int cur = (int)AE_cur_subsong;
  if (delta == 0) {
    if (cur1) *cur1 = cur + 1;
    if (total) *total = tot;
    return 1;
  }
  int nxt = (cur + delta) % tot;
  if (nxt < 0) nxt += tot;
  play_src_t ms;
  ms.f = NULL;
  ms.mem = AE_raw;
  AE_req_subsong = nxt;
  int rc = ay_emul_start(&ms, AE_file_size, NULL);
  AE_req_subsong = -1;
  if (rc != 0) return 0;
  if (cur1) *cur1 = (int)AE_cur_subsong + 1;
  if (total) *total = (int)AE_nsubsongs;
  return 1;
}
