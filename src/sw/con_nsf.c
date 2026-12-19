// Nintendo NES (.nsf / .nsfe) console backend:
// Fast paged 6502 + full RP2A03 APU (envelopes, sweeps, length, triangle linear, DPCM DMA)
// + expansion chips: VRC6, FDS wavetable, MMC5, Sunsoft 5B.
#include <string.h>
#include <stdint.h>
#include "con_fpga.h"
#include "cpu6502.h"
#include "vgm_chips.h"

#define NSF_CPU_NTSC   1789773u
#define NSF_CPU_PAL    1662607u
#define NSF_MAX_CYC    60000
#define NSF_RET_TRAP   0x3FFCu  // sentinel address: RTS from init/play lands at 0x3FFD

// 2 KB internal NES RAM (con_ram[0..0x7FF]) + 8 KB WRAM/FDS RAM (con_ram[0x6000..0xDFFF])
// + 1 KB MMC5 ExRAM (con_ram[0x5C00..0x5FFF]) + 4 KB zero page (con_ram[0x2000..0x2FFF])
static cpu6502_t N_cpu;
static const uint8_t *N_rom;
static uint32_t  N_rom_size;
static uint32_t  N_rom_pad;      // offset within first 4 KB bank (load_addr & 0x0FFF)
static uint8_t   N_banked;
static uint8_t   N_init_banks[8];
static uint8_t   N_cur_banks[8];
static uint8_t   N_extra;        // bit0=VRC6, bit2=FDS, bit3=MMC5, bit5=5B
static uint8_t   N_is_pal;
static uint8_t   N_total_songs, N_cur_song;
static uint16_t  N_load_addr, N_init_addr, N_play_addr;
static uint32_t  N_frame_samps;  // samples per play() tick at 24 kHz
static uint32_t  N_samp_left;
static uint32_t  N_frame_idx, N_total_frames;
static uint32_t  N_play_hz;
static uint8_t   N_active;

// Full RP2A03 APU state
static const uint8_t nsf_len_tab[32] = {
  10,254, 20,  2, 40,  4, 80,  6, 160,  8, 60, 10, 14, 12, 26, 14,
  12, 16, 24, 18, 48, 20, 96, 22, 192, 24, 72, 26, 16, 28, 32, 30
};
static const uint16_t nsf_noise_per[16] = {
  4, 8, 16, 32, 64, 96, 128, 160, 202, 254, 380, 508, 762, 1016, 2034, 4068
};
static const uint16_t nsf_dmc_rate[16] = {
  428, 380, 340, 320, 286, 254, 226, 214, 190, 160, 142, 128, 106, 84, 72, 54
};
static const uint8_t nsf_duty[4] = { 0x40, 0x60, 0x78, 0x9F };
static const int8_t nsf_tri32[32] = {
   15, 13, 11,  9,  7,  5,  3,  1, -1, -3, -5, -7, -9,-11,-13,-15,
  -15,-13,-11, -9, -7, -5, -3, -1,  1,  3,  5,  7,  9, 11, 13, 15
};

typedef struct {
  uint8_t  reg[4];
  uint16_t timer;
  uint32_t ph;
  uint8_t  len_cnt;
  uint8_t  env_start, env_div, env_vol;
  uint8_t  sw_reload, sw_div;
  uint8_t  vu;
} nsf_pulse_t;

typedef struct {
  uint8_t  reg[4];
  uint16_t timer;
  uint32_t ph;
  uint8_t  step;
  uint8_t  len_cnt, lin_cnt, lin_reload;
  uint8_t  vu;
} nsf_tri_t;

typedef struct {
  uint8_t  reg[4];
  uint32_t ph;
  uint16_t lfsr;
  uint8_t  len_cnt;
  uint8_t  env_start, env_div, env_vol;
  uint8_t  vu;
} nsf_noise_t;

typedef struct {
  uint8_t  reg[4];
  uint8_t  out;        // 0..127
  uint16_t cur_addr, bytes_rem;
  uint8_t  shift, bits_rem, enabled;
  uint32_t ph;
  uint8_t  vu;
} nsf_dmc_t;

// VRC6 (2 pulse + 1 sawtooth)
typedef struct {
  uint8_t  p_ctl[2], p_lo[2], p_hi[2];
  uint32_t p_ph[2];
  uint8_t  s_acc_rate, s_lo, s_hi;
  uint32_t s_ph;
  uint8_t  s_acc, s_step;
  uint8_t  vu[3];
} nsf_vrc6_t;

// FDS (64-byte wavetable + volume envelope)
typedef struct {
  uint8_t  wave[64];
  uint8_t  vol_env, freq_lo, freq_hi, master_vol, wave_en;
  uint8_t  cur_vol;
  uint32_t ph;
  uint8_t  vu;
} nsf_fds_t;

static struct {
  uint32_t    clock;
  uint8_t     status;
  uint32_t    fseq_acc;
  uint8_t     fseq_step;
  nsf_pulse_t p[2];
  nsf_tri_t   tri;
  nsf_noise_t noi;
  nsf_dmc_t   dmc;
  nsf_vrc6_t  vrc6;
  nsf_fds_t   fds;
  nsf_pulse_t mmc5_p[2];
  uint8_t     mmc5_en;
  int16_t     mmc5_pcm;
  vgm_ay_t    s5b;
  uint8_t     s5b_sel;
} A;

static uint16_t rd_le16(const uint8_t *p) { return (uint16_t)p[0] | ((uint16_t)p[1] << 8); }
static uint32_t rd_le32(const uint8_t *p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }

static uint8_t nsf_rom_byte(uint32_t rom_off) {
  if (rom_off < N_rom_pad) return 0;
  uint32_t idx = rom_off - N_rom_pad;
  return (idx < N_rom_size) ? N_rom[idx] : 0;
}

static void nsf_map_bank(int slot, uint8_t bank) {
  if (slot < 0 || slot >= 8) return;
  N_cur_banks[slot] = bank;
  if (N_extra & 0x04u) {
    // FDS mode: $6000..$DFFF is writable RAM in con_ram[0x6000..0xDFFF]; copy bank into RAM!
    uint32_t addr = 0x8000u + (uint32_t)slot * 0x1000u;
    if (addr < 0xE000u) {
      uint32_t roff = (uint32_t)bank * 0x1000u;
      for (uint32_t i = 0; i < 0x1000u; i++) con_ram[addr + i] = nsf_rom_byte(roff + i);
      N_cpu.rd_page[8 + slot] = con_ram + addr;
      N_cpu.wr_page[8 + slot] = con_ram + addr;
      return;
    }
  }
  uint32_t roff = (uint32_t)bank * 0x1000u;
  if (roff >= N_rom_pad && (roff - N_rom_pad) + 0x1000u <= N_rom_size) {
    N_cpu.rd_page[8 + slot] = N_rom + (roff - N_rom_pad);
  } else {
    // Partial / out-of-bounds bank -> fall back to io_rd
    N_cpu.rd_page[8 + slot] = NULL;
  }
}

static uint8_t nsf_io_rd(cpu6502_t *c, uint16_t addr) {
  (void)c;
  if (addr < 0x2000u) return con_ram[addr & 0x07FFu];
  if (addr == 0x4015u) {
    uint8_t s = 0;
    if (A.p[0].len_cnt) s |= 1u;
    if (A.p[1].len_cnt) s |= 2u;
    if (A.tri.len_cnt)  s |= 4u;
    if (A.noi.len_cnt)  s |= 8u;
    if (A.dmc.bytes_rem) s |= 16u;
    return s;
  }
  if ((N_extra & 0x04u) && addr >= 0x4040u && addr <= 0x407Fu) return A.fds.wave[addr - 0x4040u];
  if (addr >= 0x5C00u && addr <= 0x5FFFu) return con_ram[addr];
  if (addr >= 0x6000u && addr < 0x8000u)  return con_ram[addr];
  if (addr >= 0x8000u) {
    if (!N_banked) {
      if (addr >= N_load_addr) {
        uint32_t off = (uint32_t)(addr - N_load_addr);
        return (off < N_rom_size) ? N_rom[off] : 0;
      }
      return 0;
    }
    int slot = (addr - 0x8000u) >> 12;
    return nsf_rom_byte((uint32_t)N_cur_banks[slot] * 0x1000u + (addr & 0x0FFFu));
  }
  return 0;
}

static void nsf_pulse_wr(nsf_pulse_t *p, uint8_t r, uint8_t v, int enabled) {
  p->reg[r] = v;
  if (r == 1) { p->sw_reload = 1; }
  else if (r == 2) { p->timer = (uint16_t)((p->timer & 0x0700u) | v); }
  else if (r == 3) {
    p->timer = (uint16_t)((p->timer & 0x00FFu) | ((uint16_t)(v & 7u) << 8));
    if (enabled) p->len_cnt = nsf_len_tab[v >> 3];
    p->env_start = 1;
    p->ph = 0;
  }
}

static void nsf_io_wr(cpu6502_t *c, uint16_t addr, uint8_t v) {
  (void)c;
  if (addr < 0x2000u) { con_ram[addr & 0x07FFu] = v; return; }
  if (addr >= 0x4000u && addr <= 0x4017u) {
    uint8_t r = (uint8_t)(addr - 0x4000u);
    if (r < 4u)       nsf_pulse_wr(&A.p[0], r, v, A.status & 1u);
    else if (r < 8u)  nsf_pulse_wr(&A.p[1], (uint8_t)(r - 4u), v, A.status & 2u);
    else if (r < 12u) {
      A.tri.reg[r - 8u] = v;
      if (r == 10u) A.tri.timer = (uint16_t)((A.tri.timer & 0x0700u) | v);
      else if (r == 11u) {
        A.tri.timer = (uint16_t)((A.tri.timer & 0x00FFu) | ((uint16_t)(v & 7u) << 8));
        if (A.status & 4u) A.tri.len_cnt = nsf_len_tab[v >> 3];
        A.tri.lin_reload = 1;
      }
    } else if (r < 16u) {
      A.noi.reg[r - 12u] = v;
      if (r == 15u) {
        if (A.status & 8u) A.noi.len_cnt = nsf_len_tab[v >> 3];
        A.noi.env_start = 1;
      }
    } else if (r == 0x10u) { A.dmc.reg[0] = v; }
    else if (r == 0x11u)   { A.dmc.reg[1] = v; A.dmc.out = v & 0x7Fu; }
    else if (r == 0x12u)   { A.dmc.reg[2] = v; }
    else if (r == 0x13u)   { A.dmc.reg[3] = v; }
    else if (r == 0x15u) {
      A.status = v;
      if (!(v & 1u)) A.p[0].len_cnt = 0;
      if (!(v & 2u)) A.p[1].len_cnt = 0;
      if (!(v & 4u)) A.tri.len_cnt = 0;
      if (!(v & 8u)) A.noi.len_cnt = 0;
      if (!(v & 16u)) { A.dmc.bytes_rem = 0; A.dmc.enabled = 0; }
      else if (!A.dmc.bytes_rem) {
        A.dmc.cur_addr  = (uint16_t)(0xC000u + ((uint16_t)A.dmc.reg[2] << 6));
        A.dmc.bytes_rem = (uint16_t)(((uint16_t)A.dmc.reg[3] << 4) + 1u);
        A.dmc.bits_rem  = 0;
        A.dmc.enabled   = 1;
      }
    }
    return;
  }
  // FDS wavetable ($4040..$408A)
  if (N_extra & 0x04u) {
    if (addr >= 0x4040u && addr <= 0x407Fu) { A.fds.wave[addr - 0x4040u] = v & 0x3Fu; return; }
    if (addr == 0x4080u) { A.fds.vol_env = v; if (v & 0x80u) A.fds.cur_vol = v & 0x3Fu; return; }
    if (addr == 0x4082u) { A.fds.freq_lo = v; return; }
    if (addr == 0x4083u) { A.fds.freq_hi = v; return; }
    if (addr == 0x4089u) { A.fds.master_vol = v & 3u; A.fds.wave_en = (v & 0x80u) ? 1u : 0u; return; }
    if (addr == 0x5FF6u || addr == 0x5FF7u) {
      uint32_t dst = (addr == 0x5FF6u) ? 0x6000u : 0x7000u;
      uint32_t roff = (uint32_t)v * 0x1000u;
      for (uint32_t i = 0; i < 0x1000u; i++) con_ram[dst + i] = nsf_rom_byte(roff + i);
      return;
    }
  }
  // MMC5 ($5000..$5015, $5C00..$5FFF)
  if (N_extra & 0x08u) {
    if (addr >= 0x5000u && addr <= 0x5003u) { nsf_pulse_wr(&A.mmc5_p[0], (uint8_t)(addr - 0x5000u), v, A.mmc5_en & 1u); return; }
    if (addr >= 0x5004u && addr <= 0x5007u) { nsf_pulse_wr(&A.mmc5_p[1], (uint8_t)(addr - 0x5004u), v, A.mmc5_en & 2u); return; }
    if (addr == 0x5011u) { A.mmc5_pcm = (int16_t)(((int32_t)v - 128) * 32); return; }
    if (addr == 0x5015u) { A.mmc5_en = v; if (!(v & 1u)) A.mmc5_p[0].len_cnt = 0; if (!(v & 2u)) A.mmc5_p[1].len_cnt = 0; return; }
    if (addr >= 0x5C00u && addr <= 0x5FFFu) { con_ram[addr] = v; return; }
  }
  // Bankswitch registers ($5FF8..$5FFF)
  if (addr >= 0x5FF8u && addr <= 0x5FFFu) {
    if (N_banked) nsf_map_bank((int)(addr - 0x5FF8u), v);
    return;
  }
  if (addr >= 0x6000u && addr < 0x8000u) { con_ram[addr] = v; return; }
  // VRC6 ($9000..$B002)
  if (N_extra & 0x01u) {
    if (addr == 0x9000u) { A.vrc6.p_ctl[0] = v; return; }
    if (addr == 0x9001u) { A.vrc6.p_lo[0]  = v; return; }
    if (addr == 0x9002u) { A.vrc6.p_hi[0]  = v; return; }
    if (addr == 0xA000u) { A.vrc6.p_ctl[1] = v; return; }
    if (addr == 0xA001u) { A.vrc6.p_lo[1]  = v; return; }
    if (addr == 0xA002u) { A.vrc6.p_hi[1]  = v; return; }
    if (addr == 0xB000u) { A.vrc6.s_acc_rate = v & 0x3Fu; return; }
    if (addr == 0xB001u) { A.vrc6.s_lo = v; return; }
    if (addr == 0xB002u) { A.vrc6.s_hi = v; return; }
  }
  // Sunsoft 5B ($C000 / $E000)
  if (N_extra & 0x20u) {
    if (addr == 0xC000u) { A.s5b_sel = v & 0x0Fu; return; }
    if (addr == 0xE000u) { vgm_ay_write(&A.s5b, A.s5b_sel, v); return; }
  }
}

static void nsf_clock_env(uint8_t reg0, uint8_t *start, uint8_t *div, uint8_t *vol) {
  if (*start) { *start = 0; *vol = 15; *div = reg0 & 15u; }
  else if (*div == 0) {
    *div = reg0 & 15u;
    if (*vol > 0) (*vol)--;
    else if (reg0 & 0x20u) *vol = 15;
  } else (*div)--;
}

static void nsf_clock_frame_seq(void) {
  // 240 Hz quarter-frame (envelopes + triangle linear), 120 Hz half-frame (length + sweep)
  nsf_clock_env(A.p[0].reg[0], &A.p[0].env_start, &A.p[0].env_div, &A.p[0].env_vol);
  nsf_clock_env(A.p[1].reg[0], &A.p[1].env_start, &A.p[1].env_div, &A.p[1].env_vol);
  nsf_clock_env(A.noi.reg[0],  &A.noi.env_start,  &A.noi.env_div,  &A.noi.env_vol);
  if (N_extra & 0x08u) {
    nsf_clock_env(A.mmc5_p[0].reg[0], &A.mmc5_p[0].env_start, &A.mmc5_p[0].env_div, &A.mmc5_p[0].env_vol);
    nsf_clock_env(A.mmc5_p[1].reg[0], &A.mmc5_p[1].env_start, &A.mmc5_p[1].env_div, &A.mmc5_p[1].env_vol);
  }
  if (A.tri.lin_reload) A.tri.lin_cnt = A.tri.reg[0] & 0x7Fu;
  else if (A.tri.lin_cnt > 0) A.tri.lin_cnt--;
  if (!(A.tri.reg[0] & 0x80u)) A.tri.lin_reload = 0;

  if ((A.fseq_step & 1u) == 1u) {
    for (int c = 0; c < 2; c++) {
      nsf_pulse_t *p = &A.p[c];
      if (!(p->reg[0] & 0x20u) && p->len_cnt > 0) p->len_cnt--;
      // Sweep unit
      uint8_t sw = p->reg[1];
      uint8_t sh = sw & 7u;
      if (p->sw_div == 0 && (sw & 0x80u) && sh > 0 && p->timer >= 8u) {
        int32_t delta = (int32_t)(p->timer >> sh);
        int32_t nt = (sw & 0x08u) ? ((int32_t)p->timer - delta - (c == 0 ? 1 : 0)) : ((int32_t)p->timer + delta);
        if (nt >= 8 && nt < 0x800) p->timer = (uint16_t)nt;
      }
      if (p->sw_div == 0 || p->sw_reload) { p->sw_div = (sw >> 4) & 7u; p->sw_reload = 0; }
      else p->sw_div--;
    }
    if (!(A.tri.reg[0] & 0x80u) && A.tri.len_cnt > 0) A.tri.len_cnt--;
    if (!(A.noi.reg[0] & 0x20u) && A.noi.len_cnt > 0) A.noi.len_cnt--;
    if (N_extra & 0x08u) {
      for (int c = 0; c < 2; c++)
        if (!(A.mmc5_p[c].reg[0] & 0x20u) && A.mmc5_p[c].len_cnt > 0) A.mmc5_p[c].len_cnt--;
    }
  }
  A.fseq_step = (uint8_t)((A.fseq_step + 1u) & 3u);
}

static void nsf_call_sub(uint16_t addr, uint8_t a_val, uint8_t x_val, int32_t max_cyc) {
  // Push (NSF_RET_TRAP - 1) so RTS returns to NSF_RET_TRAP and halts
  uint16_t ret = (uint16_t)(NSF_RET_TRAP - 1u);
  con_ram[0x01FE] = (uint8_t)ret;
  con_ram[0x01FF] = (uint8_t)(ret >> 8);
  N_cpu.s = 0xFDu;
  N_cpu.a = a_val;
  N_cpu.x = x_val;
  N_cpu.y = 0;
  N_cpu.p = 0x24u;
  N_cpu.pc = addr;
  N_cpu.stop_pc = NSF_RET_TRAP;
  N_cpu.halted = 0;
  N_cpu.cycles = 0;
  cpu6502_run(&N_cpu, max_cyc);
}

static void nsf_cpy_str(char *dst, int cap, const uint8_t *src, int maxn) {
  int o = 0;
  for (int i = 0; i < maxn && src[i] && o < cap - 1; i++) {
    uint8_t c = src[i];
    if (c >= 0x20 && c < 0x7F) dst[o++] = (char)c;
  }
  while (o > 0 && dst[o - 1] == ' ') o--;
  dst[o] = 0;
}

static int nsf_start(const uint8_t *raw, uint32_t size, char *title, int title_cap, char *err, int err_cap) {
  (void)err_cap;
  N_active = 0;
  title[0] = 0;
  if (!raw || size < 128u) { strcpy(err, "NSF: file too small"); return -1; }

  memset(N_init_banks, 0, sizeof(N_init_banks));
  N_banked = 0;
  N_extra = 0;
  N_is_pal = 0;
  N_total_songs = 1;
  N_cur_song = 0;
  uint32_t speed_us = 16666u;
  uint32_t dur_ms = 180000u;

  if (memcmp(raw, "NESM\x1a", 5) == 0) {
    N_total_songs = raw[6] ? raw[6] : 1u;
    N_cur_song    = raw[7] > 0 ? (uint8_t)(raw[7] - 1u) : 0u;
    if (con_req_subsong >= 0 && con_req_subsong < (int)N_total_songs) N_cur_song = (uint8_t)con_req_subsong;
    if (N_cur_song >= N_total_songs) N_cur_song = 0;
    N_load_addr = rd_le16(raw + 8);
    N_init_addr = rd_le16(raw + 10);
    N_play_addr = rd_le16(raw + 12);
    uint16_t ntsc_us = rd_le16(raw + 0x6E);
    uint16_t pal_us  = rd_le16(raw + 0x78);
    N_is_pal = (raw[0x7A] & 1u) ? 1u : 0u;
    speed_us = N_is_pal ? (pal_us ? pal_us : 20000u) : (ntsc_us ? ntsc_us : 16666u);
    for (int i = 0; i < 8; i++) { N_init_banks[i] = raw[0x70 + i]; if (N_init_banks[i]) N_banked = 1; }
    N_extra = raw[0x7B];
    N_rom = raw + 128u;
    N_rom_size = size - 128u;

    char song[36], artist[36];
    nsf_cpy_str(song, sizeof(song), raw + 0x0E, 32);
    nsf_cpy_str(artist, sizeof(artist), raw + 0x2E, 32);
    int o = 0;
    if (artist[0] && artist[0] != '<') {
      for (int i = 0; artist[i] && o < title_cap - 1; i++) title[o++] = artist[i];
      if (song[0] && o + 3 < title_cap) { title[o++] = ' '; title[o++] = '-'; title[o++] = ' '; }
    }
    for (int i = 0; song[i] && o < title_cap - 1; i++) title[o++] = song[i];
    title[o] = 0;
  } else if (memcmp(raw, "NSFE", 4) == 0) {
    // Parse NSFE chunks
    N_rom = NULL; N_rom_size = 0;
    int got_info = 0;
    uint32_t pos = 4u;
    char auth_game[40] = {0}, auth_art[40] = {0}, track_lbl[40] = {0};
    while (pos + 8u <= size) {
      uint32_t clen = rd_le32(raw + pos);
      const uint8_t *tag = raw + pos + 4u;
      pos += 8u;
      if (memcmp(tag, "NEND", 4) == 0) break;
      if (pos + clen > size) break;
      const uint8_t *pay = raw + pos;
      if (memcmp(tag, "INFO", 4) == 0 && clen >= 8u) {
        N_load_addr = rd_le16(pay + 0);
        N_init_addr = rd_le16(pay + 2);
        N_play_addr = rd_le16(pay + 4);
        N_is_pal = (pay[6] & 1u) ? 1u : 0u;
        N_extra = pay[7];
        N_total_songs = (clen >= 9u && pay[8]) ? pay[8] : 1u;
        N_cur_song    = (clen >= 10u) ? pay[9] : 0u;
        if (con_req_subsong >= 0 && con_req_subsong < (int)N_total_songs) N_cur_song = (uint8_t)con_req_subsong;
        if (N_cur_song >= N_total_songs) N_cur_song = 0;
        got_info = 1;
      } else if (memcmp(tag, "DATA", 4) == 0) {
        N_rom = pay; N_rom_size = clen;
      } else if (memcmp(tag, "BANK", 4) == 0) {
        for (uint32_t i = 0; i < 8u && i < clen; i++) { N_init_banks[i] = pay[i]; if (pay[i]) N_banked = 1; }
      } else if (memcmp(tag, "RATE", 4) == 0 && clen >= 2u) {
        uint16_t r_ntsc = rd_le16(pay);
        uint16_t r_pal  = (clen >= 4u) ? rd_le16(pay + 2) : r_ntsc;
        speed_us = N_is_pal ? (r_pal ? r_pal : 20000u) : (r_ntsc ? r_ntsc : 16666u);
      } else if (memcmp(tag, "auth", 4) == 0) {
        uint32_t p2 = 0;
        nsf_cpy_str(auth_game, sizeof(auth_game), pay + p2, (int)(clen - p2));
        while (p2 < clen && pay[p2]) p2++;
        if (p2 < clen) p2++;
        if (p2 < clen) nsf_cpy_str(auth_art, sizeof(auth_art), pay + p2, (int)(clen - p2));
      } else if (memcmp(tag, "tlbl", 4) == 0) {
        uint32_t p2 = 0;
        for (uint8_t s = 0; s <= N_cur_song && p2 < clen; s++) {
          if (s == N_cur_song) nsf_cpy_str(track_lbl, sizeof(track_lbl), pay + p2, (int)(clen - p2));
          while (p2 < clen && pay[p2]) p2++;
          if (p2 < clen) p2++;
        }
      } else if (memcmp(tag, "time", 4) == 0) {
        uint32_t off = (uint32_t)N_cur_song * 4u;
        if (off + 4u <= clen) {
          int32_t t = (int32_t)rd_le32(pay + off);
          if (t > 1000) dur_ms = (uint32_t)t;
        }
      }
      pos += clen;
    }
    if (!got_info || !N_rom || !N_rom_size) { strcpy(err, "NSFE: missing INFO/DATA"); return -1; }
    int o = 0;
    const char *a1 = auth_game[0] ? auth_game : auth_art;
    const char *a2 = track_lbl[0] ? track_lbl : (auth_game[0] ? auth_art : "");
    for (int i = 0; a1[i] && o < title_cap - 1; i++) title[o++] = a1[i];
    if (a2[0]) {
      if (o > 0 && o + 3 < title_cap) { title[o++] = ' '; title[o++] = '-'; title[o++] = ' '; }
      for (int i = 0; a2[i] && o < title_cap - 1; i++) title[o++] = a2[i];
    }
    title[o] = 0;
  } else {
    strcpy(err, "NSF: bad header");
    return -1;
  }

  // Setup NES 6502 memory map
  memset(con_ram, 0, 65536u);
  cpu6502_init(&N_cpu, 0, nsf_io_rd, nsf_io_wr, NULL);
  N_cpu.rd_page[0] = con_ram;           // fast direct 0x0000..0x07FF (0x0800..0x0FFF mirrored via io if needed)
  N_cpu.wr_page[0] = con_ram;
  N_cpu.rd_page[6] = con_ram + 0x6000u; // 8 KB WRAM at $6000..$7FFF
  N_cpu.wr_page[6] = con_ram + 0x6000u;
  N_cpu.rd_page[7] = con_ram + 0x7000u;
  N_cpu.wr_page[7] = con_ram + 0x7000u;

  N_rom_pad = N_load_addr & 0x0FFFu;
  if (N_banked) {
    for (int i = 0; i < 8; i++) nsf_map_bank(i, N_init_banks[i]);
  } else if (N_load_addr >= 0x8000u) {
    // Non-banked: copy ROM straight into con_ram[load_addr..] for blazing-fast paged reads!
    uint32_t max_c = 0x10000u - (uint32_t)N_load_addr;
    uint32_t cn = N_rom_size < max_c ? N_rom_size : max_c;
    memcpy(con_ram + N_load_addr, N_rom, cn);
    for (int p = 8; p < 16; p++) {
      N_cpu.rd_page[p] = con_ram + (uint32_t)p * 0x1000u;
      if ((N_extra & 0x04u) && p < 14) N_cpu.wr_page[p] = con_ram + (uint32_t)p * 0x1000u;
    }
  } else if (N_load_addr >= 0x6000u) {
    uint32_t max_c = 0x10000u - (uint32_t)N_load_addr;
    uint32_t cn = N_rom_size < max_c ? N_rom_size : max_c;
    memcpy(con_ram + N_load_addr, N_rom, cn);
    for (int p = 8; p < 16; p++) N_cpu.rd_page[p] = con_ram + (uint32_t)p * 0x1000u;
  }

  // Init APU & expansions
  memset(&A, 0, sizeof(A));
  A.clock = N_is_pal ? NSF_CPU_PAL : NSF_CPU_NTSC;
  A.noi.lfsr = 1u;
  A.status = 0x0Fu;
  if (N_extra & 0x20u) vgm_ay_init(&A.s5b, A.clock);

  // NSF standard init: clear $4000..$4013, write $0F to $4015, call INIT(A=song, X=pal)
  nsf_io_wr(&N_cpu, 0x4015u, 0x0Fu);
  nsf_call_sub(N_init_addr, N_cur_song, N_is_pal, 500000);

  if (speed_us < 1000u) speed_us = 16666u;
  N_play_hz = (1000000u + speed_us / 2u) / speed_us;
  if (N_play_hz < 10u) N_play_hz = 60u;
  N_frame_samps = (uint32_t)(((uint64_t)CON_SR * speed_us + 500000ull) / 1000000ull);
  if (N_frame_samps < 32u) N_frame_samps = 400u;
  N_total_frames = (uint32_t)(((uint64_t)dur_ms * N_play_hz) / 1000ull);
  N_frame_idx = 0;
  N_samp_left = 0;
  N_active = 1;
  return 0;
}

static void nsf_render_pulse(nsf_pulse_t *p, int32_t *bl, int32_t *br, int cnt, int gain) {
  if (p->len_cnt == 0 || p->timer < 8u) { p->vu = 0; return; }
  uint8_t vol = (p->reg[0] & 0x10u) ? (p->reg[0] & 15u) : p->env_vol;
  if (vol == 0) { p->vu = 0; return; }
  uint32_t inc = (uint32_t)(((uint64_t)A.clock << 20) / ((uint64_t)(p->timer + 1u) * 2ull * CON_SR));
  uint8_t duty = nsf_duty[p->reg[0] >> 6];
  int32_t amp = (int32_t)vol * gain;
  uint32_t ph = p->ph;
  for (int i = 0; i < cnt; i++) {
    ph += inc;
    int32_t s = ((duty >> ((ph >> 21) & 7u)) & 1) ? amp : -amp;
    bl[i] += s; br[i] += s;
  }
  p->ph = ph;
  p->vu = (uint8_t)(vol * 17u);
}

static void nsf_render_apu(int32_t *bl, int32_t *br, int cnt) {
  // Clock 240 Hz frame sequencer every 100 samples at 24 kHz
  A.fseq_acc += (uint32_t)cnt;
  while (A.fseq_acc >= 100u) {
    A.fseq_acc -= 100u;
    nsf_clock_frame_seq();
  }

  // Pulse 1 & 2
  nsf_render_pulse(&A.p[0], bl, br, cnt, 280);
  nsf_render_pulse(&A.p[1], bl, br, cnt, 280);

  // Triangle
  if (A.tri.len_cnt > 0 && A.tri.lin_cnt > 0 && A.tri.timer >= 2u) {
    uint32_t inc = (uint32_t)(((uint64_t)A.clock << 16) / ((uint64_t)(A.tri.timer + 1u) * CON_SR));
    uint32_t ph = A.tri.ph;
    uint8_t st = A.tri.step;
    for (int i = 0; i < cnt; i++) {
      ph += inc;
      while (ph >= 0x10000u) { ph -= 0x10000u; st = (uint8_t)((st + 1u) & 31u); }
      int32_t s = (int32_t)nsf_tri32[st] * 260;
      bl[i] += s; br[i] += s;
    }
    A.tri.ph = ph; A.tri.step = st;
    A.tri.vu = 210;
  } else {
    A.tri.vu = 0;
  }

  // Noise
  if (A.noi.len_cnt > 0) {
    uint8_t vol = (A.noi.reg[0] & 0x10u) ? (A.noi.reg[0] & 15u) : A.noi.env_vol;
    if (vol > 0) {
      uint32_t per = nsf_noise_per[A.noi.reg[2] & 15u];
      uint32_t inc = (uint32_t)(((uint64_t)A.clock << 16) / ((uint64_t)per * CON_SR));
      int sh = (A.noi.reg[2] & 0x80u) ? 6 : 1;
      int32_t amp = (int32_t)vol * 210;
      uint32_t ph = A.noi.ph;
      uint16_t lfsr = A.noi.lfsr;
      for (int i = 0; i < cnt; i++) {
        ph += inc;
        while (ph >= 0x10000u) {
          ph -= 0x10000u;
          uint16_t fb = (uint16_t)((lfsr ^ (lfsr >> sh)) & 1u);
          lfsr = (uint16_t)((lfsr >> 1) | (fb << 14));
        }
        int32_t s = (lfsr & 1u) ? -amp : amp;
        bl[i] += s; br[i] += s;
      }
      A.noi.ph = ph; A.noi.lfsr = lfsr;
      A.noi.vu = (uint8_t)(vol * 17u);
    } else A.noi.vu = 0;
  } else A.noi.vu = 0;

  // DPCM DMA
  if (A.dmc.enabled && A.dmc.bytes_rem > 0) {
    uint32_t rate = nsf_dmc_rate[A.dmc.reg[0] & 15u];
    uint32_t inc = (uint32_t)(((uint64_t)A.clock << 16) / ((uint64_t)rate * CON_SR));
    for (int i = 0; i < cnt; i++) {
      A.dmc.ph += inc;
      while (A.dmc.ph >= 0x10000u) {
        A.dmc.ph -= 0x10000u;
        if (A.dmc.bits_rem == 0) {
          if (A.dmc.bytes_rem > 0) {
            A.dmc.shift = nsf_io_rd(&N_cpu, A.dmc.cur_addr);
            A.dmc.cur_addr = (A.dmc.cur_addr == 0xFFFFu) ? 0x8000u : (uint16_t)(A.dmc.cur_addr + 1u);
            A.dmc.bytes_rem--;
            A.dmc.bits_rem = 8;
            if (A.dmc.bytes_rem == 0 && (A.dmc.reg[0] & 0x40u)) {
              A.dmc.cur_addr  = (uint16_t)(0xC000u + ((uint16_t)A.dmc.reg[2] << 6));
              A.dmc.bytes_rem = (uint16_t)(((uint16_t)A.dmc.reg[3] << 4) + 1u);
            }
          }
        }
        if (A.dmc.bits_rem > 0) {
          if (A.dmc.shift & 1u) { if (A.dmc.out <= 125u) A.dmc.out += 2u; }
          else                  { if (A.dmc.out >= 2u)   A.dmc.out -= 2u; }
          A.dmc.shift >>= 1;
          A.dmc.bits_rem--;
        }
      }
      int32_t ds = ((int32_t)A.dmc.out - 64) * 72;
      bl[i] += ds; br[i] += ds;
    }
    int32_t da = (int32_t)A.dmc.out - 64; if (da < 0) da = -da;
    A.dmc.vu = (uint8_t)(da * 4 > 255 ? 255 : da * 4);
  } else if (A.dmc.out != 0) {
    int32_t ds = ((int32_t)A.dmc.out - 64) * 56;
    for (int i = 0; i < cnt; i++) { bl[i] += ds; br[i] += ds; }
    A.dmc.vu = 0;
  } else A.dmc.vu = 0;

  // VRC6 expansion
  if (N_extra & 0x01u) {
    for (int c = 0; c < 2; c++) {
      uint8_t hi = A.vrc6.p_hi[c];
      uint32_t per = (uint32_t)A.vrc6.p_lo[c] | (((uint32_t)hi & 15u) << 8);
      uint8_t vol = A.vrc6.p_ctl[c] & 15u;
      if (!(hi & 0x80u) || vol == 0 || per < 4u) { A.vrc6.vu[c] = 0; continue; }
      int32_t amp = (int32_t)vol * 240;
      if (A.vrc6.p_ctl[c] & 0x80u) {
        for (int i = 0; i < cnt; i++) { bl[i] += amp; br[i] += amp; }
      } else {
        uint8_t duty = (A.vrc6.p_ctl[c] >> 4) & 7u;
        uint32_t inc = (uint32_t)(((uint64_t)A.clock << 16) / ((uint64_t)(per + 1u) * CON_SR));
        uint32_t ph = A.vrc6.p_ph[c];
        for (int i = 0; i < cnt; i++) {
          ph += inc;
          int32_t s = (((ph >> 16) & 15u) <= duty) ? amp : -amp;
          bl[i] += s; br[i] += s;
        }
        A.vrc6.p_ph[c] = ph;
      }
      A.vrc6.vu[c] = (uint8_t)(vol * 17u);
    }
    // VRC6 Sawtooth
    if ((A.vrc6.s_hi & 0x80u) && A.vrc6.s_acc_rate > 0) {
      uint32_t per = (uint32_t)A.vrc6.s_lo | (((uint32_t)A.vrc6.s_hi & 15u) << 8);
      if (per >= 4u) {
        uint32_t inc = (uint32_t)(((uint64_t)A.clock << 16) / ((uint64_t)(per + 1u) * 2ull * CON_SR));
        for (int i = 0; i < cnt; i++) {
          A.vrc6.s_ph += inc;
          while (A.vrc6.s_ph >= 0x10000u) {
            A.vrc6.s_ph -= 0x10000u;
            if (++A.vrc6.s_step >= 7u) { A.vrc6.s_step = 0; A.vrc6.s_acc = 0; }
            else A.vrc6.s_acc = (uint8_t)(A.vrc6.s_acc + A.vrc6.s_acc_rate);
          }
          int32_t s = ((int32_t)(A.vrc6.s_acc >> 3) - 16) * 220;
          bl[i] += s; br[i] += s;
        }
        A.vrc6.vu[2] = (uint8_t)(A.vrc6.s_acc_rate * 4u);
      }
    } else A.vrc6.vu[2] = 0;
  }

  // FDS wavetable expansion
  if ((N_extra & 0x04u) && !(A.fds.freq_hi & 0x80u) && A.fds.cur_vol > 0) {
    uint32_t freq = (uint32_t)A.fds.freq_lo | (((uint32_t)A.fds.freq_hi & 15u) << 8);
    if (freq > 0) {
      // FDS phase rate: freq * clock / 65536 steps per sec across 64-entry wave
      uint32_t inc = (uint32_t)(((uint64_t)freq * A.clock) / CON_SR); // Q16
      static const uint8_t mscale[4] = { 36, 24, 18, 14 };
      int32_t gain = (int32_t)(A.fds.cur_vol > 32 ? 32 : A.fds.cur_vol) * mscale[A.fds.master_vol & 3u] / 8;
      uint32_t ph = A.fds.ph;
      for (int i = 0; i < cnt; i++) {
        ph += inc;
        int32_t w = (int32_t)A.fds.wave[(ph >> 16) & 63u] - 32;
        int32_t s = w * gain;
        bl[i] += s; br[i] += s;
      }
      A.fds.ph = ph;
      A.fds.vu = (uint8_t)(A.fds.cur_vol > 31 ? 255 : A.fds.cur_vol * 8);
    } else A.fds.vu = 0;
  } else A.fds.vu = 0;

  // MMC5 expansion
  if (N_extra & 0x08u) {
    nsf_render_pulse(&A.mmc5_p[0], bl, br, cnt, 220);
    nsf_render_pulse(&A.mmc5_p[1], bl, br, cnt, 220);
    if (A.mmc5_pcm) {
      for (int i = 0; i < cnt; i++) { bl[i] += A.mmc5_pcm; br[i] += A.mmc5_pcm; }
    }
  }

  // Sunsoft 5B expansion
  if (N_extra & 0x20u) {
    vgm_ay_render(&A.s5b, bl, br, cnt);
  }
}

static int nsf_render(int32_t *bl, int32_t *br, int n) {
  int done = 0;
  while (done < n && N_active) {
    if (N_samp_left == 0u) {
      if (N_frame_idx >= N_total_frames) { N_active = 0; break; }
      nsf_call_sub(N_play_addr, 0, 0, NSF_MAX_CYC);
      N_frame_idx++;
      N_samp_left = N_frame_samps;
    }
    int k = n - done;
    if (k > (int)N_samp_left) k = (int)N_samp_left;
    nsf_render_apu(bl + done, br + done, k);
    N_samp_left -= (uint32_t)k;
    done += k;
  }
  return !N_active;
}

static void nsf_stop(void) { N_active = 0; }

static void nsf_info(fmt_info_t *o) {
  int ch = 5;
  if (N_extra & 0x01u) ch += 3;
  if (N_extra & 0x04u) ch += 1;
  if (N_extra & 0x08u) ch += 2;
  if (N_extra & 0x20u) ch += 3;
  o->channels = ch;
  o->samples = N_total_songs;
  o->order = N_cur_song;
  o->pattern = (int)(N_frame_idx / 64u);
  o->row = (int)(N_frame_idx & 63u);
  o->song_len = (int)(N_total_frames / 64u);
  o->speed = 1;
  o->bpm = (int)N_play_hz;
}

static void nsf_vu(uint8_t *vu, int max_ch) {
  int idx = 0;
  if (idx < max_ch) vu[idx++] = A.p[0].vu;
  if (idx < max_ch) vu[idx++] = A.p[1].vu;
  if (idx < max_ch) vu[idx++] = A.tri.vu;
  if (idx < max_ch) vu[idx++] = A.noi.vu;
  if (idx < max_ch) vu[idx++] = A.dmc.vu;
  if (N_extra & 0x01u) { for (int i = 0; i < 3 && idx < max_ch; i++) vu[idx++] = A.vrc6.vu[i]; }
  if (N_extra & 0x04u) { if (idx < max_ch) vu[idx++] = A.fds.vu; }
  if (N_extra & 0x08u) { if (idx < max_ch) vu[idx++] = A.mmc5_p[0].vu; if (idx < max_ch) vu[idx++] = A.mmc5_p[1].vu; }
  if (N_extra & 0x20u) { for (int i = 0; i < 3 && idx < max_ch; i++) vu[idx++] = A.s5b.vu[i]; }
}

static int nsf_pos(uint32_t *cur_s, uint32_t *tot_s) {
  uint32_t hz = N_play_hz ? N_play_hz : 60u;
  if (cur_s) *cur_s = N_frame_idx / hz;
  if (tot_s) *tot_s = N_total_frames / hz;
  return 2;
}

static int nsf_subsong(int *cur0, int *tot) {
  *cur0 = (int)N_cur_song;
  *tot  = (int)(N_total_songs ? N_total_songs : 1u);
  return (*tot > 1);
}

const con_backend_t con_be_nsf = {
  nsf_start, nsf_render, nsf_stop, nsf_info, nsf_vu, nsf_pos, nsf_subsong
};
