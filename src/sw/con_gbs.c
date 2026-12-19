// Nintendo Game Boy / GBC (.gbs) console backend:
// Sharp SM83 (LR35902) CPU + ROM bankswitching + full DMG APU (vgm_gb_t + length/sweep).
#include <string.h>
#include <stdint.h>
#include "con_fpga.h"
#include "vgm_chips.h"

#define GBS_RET_TRAP    0xFEFEu
#define GBS_MAX_CYC     150000

#define GB_FZ 0x80u
#define GB_FN 0x40u
#define GB_FH 0x20u
#define GB_FC 0x10u

static struct {
  uint8_t  a, f, b, c, d, e, h, l;
  uint16_t sp, pc;
  uint8_t  halted;
  int32_t  cycles;
} SM;

static vgm_gb_t G_apu;
static uint8_t  G_len_cnt[4];
static uint8_t  G_sw_div, G_sw_en;
static uint16_t G_sw_freq;
static uint32_t G_fseq_acc;
static uint8_t  G_fseq_step;

static const uint8_t *G_rom;
static uint32_t G_rom_size;
static uint16_t G_load_addr, G_init_addr, G_play_addr, G_sp_init;
static uint8_t  G_songs, G_cur_song, G_cur_bank;
static uint8_t  G_tma, G_tac;
static uint32_t G_play_hz, G_frame_samps, G_samp_left;
static uint32_t G_frame_idx, G_total_frames;
static uint8_t  G_active;

static uint16_t rd_le16(const uint8_t *p) { return (uint16_t)p[0] | ((uint16_t)p[1] << 8); }

static void gbs_update_rate(void) {
  if (!(G_tac & 0x04u)) {
    G_play_hz = 60u;
    G_frame_samps = 402u; // 59.727 Hz VBlank at 24 kHz
  } else {
    static const uint32_t tclk[4] = { 4096u, 262144u, 65536u, 16384u };
    uint32_t clk = tclk[G_tac & 3u];
    if (G_tac & 0x80u) clk <<= 1; // GBC double speed
    uint32_t div = 256u - (uint32_t)G_tma;
    if (div < 1u) div = 1u;
    G_play_hz = (clk + div / 2u) / div;
    if (G_play_hz < 10u) G_play_hz = 60u;
    if (G_play_hz > 1000u) G_play_hz = 1000u;
    G_frame_samps = (uint32_t)(((uint64_t)CON_SR * div + clk / 2u) / clk);
    if (G_frame_samps < 24u) G_frame_samps = 24u;
  }
}

static uint8_t gb_rd(uint16_t addr) {
  if (addr < 0x4000u) {
    if (addr < G_load_addr) {
      // Redirect RST/INT vectors 0x0000..0x0060 to load_addr + addr
      if (addr < 0x0060u && (addr & 7u) == 0u) return 0xC3u; // JP nn (handled below via con_ram stub)
      return con_ram[addr];
    }
    uint32_t off = (uint32_t)(addr - G_load_addr);
    return (off < G_rom_size) ? G_rom[off] : 0xFFu;
  }
  if (addr < 0x8000u) {
    uint32_t bank = G_cur_bank ? (uint32_t)G_cur_bank : 1u;
    uint32_t phys = bank * 0x4000u + (addr & 0x3FFFu);
    if (phys < G_load_addr) return 0xFFu;
    uint32_t off = phys - G_load_addr;
    return (off < G_rom_size) ? G_rom[off] : 0xFFu;
  }
  if (addr >= 0xE000u && addr < 0xFE00u) return con_ram[addr - 0x2000u];
  if (addr >= 0xFF10u && addr <= 0xFF3Fu) return G_apu.regs[addr - 0xFF10u];
  if (addr == 0xFF06u) return G_tma;
  if (addr == 0xFF07u) return G_tac;
  return con_ram[addr];
}

static void gb_wr(uint16_t addr, uint8_t v) {
  if (addr >= 0x2000u && addr < 0x4000u) {
    G_cur_bank = (v == 0) ? 1u : v;
    return;
  }
  if (addr < 0x8000u) return;
  if (addr >= 0xE000u && addr < 0xFE00u) { con_ram[addr - 0x2000u] = v; return; }
  if (addr == 0xFF06u) { G_tma = v; gbs_update_rate(); return; }
  if (addr == 0xFF07u) { G_tac = v; gbs_update_rate(); return; }
  if (addr >= 0xFF10u && addr <= 0xFF3Fu) {
    uint8_t r = (uint8_t)(addr - 0xFF10u);
    vgm_gb_write(&G_apu, r, v);
    // Track hardware length counters & Ch1 frequency sweep
    if (r == 0x01u) G_len_cnt[0] = (uint8_t)(64u - (v & 63u));
    else if (r == 0x06u) G_len_cnt[1] = (uint8_t)(64u - (v & 63u));
    else if (r == 0x0Bu) G_len_cnt[2] = (uint8_t)(256u - v);
    else if (r == 0x10u) G_len_cnt[3] = (uint8_t)(64u - (v & 63u));
    else if (r == 0x04u && (v & 0x80u)) {
      if (G_len_cnt[0] == 0) G_len_cnt[0] = 64u;
      G_sw_freq = (uint16_t)(G_apu.regs[0x03] | ((G_apu.regs[0x04] & 7u) << 8));
      uint8_t nr10 = G_apu.regs[0x00];
      G_sw_div = (nr10 >> 4) & 7u; if (!G_sw_div) G_sw_div = 8u;
      G_sw_en = ((nr10 & 0x77u) != 0) ? 1u : 0u;
    } else if (r == 0x09u && (v & 0x80u)) { if (G_len_cnt[1] == 0) G_len_cnt[1] = 64u; }
    else if (r == 0x0Eu && (v & 0x80u))   { if (G_len_cnt[2] == 0) G_len_cnt[2] = 255u; }
    else if (r == 0x13u && (v & 0x80u))   { if (G_len_cnt[3] == 0) G_len_cnt[3] = 64u; }
    return;
  }
  con_ram[addr] = v;
}

static inline uint8_t  sm_f8(void) { return gb_rd(SM.pc++); }
static inline uint16_t sm_f16(void) { uint8_t lo = sm_f8(), hi = sm_f8(); return (uint16_t)(lo | (hi << 8)); }
static inline void sm_push(uint16_t v) { SM.sp -= 2; gb_wr(SM.sp, (uint8_t)v); gb_wr((uint16_t)(SM.sp + 1u), (uint8_t)(v >> 8)); }
static inline uint16_t sm_pop(void) { uint16_t v = (uint16_t)gb_rd(SM.sp) | ((uint16_t)gb_rd((uint16_t)(SM.sp + 1u)) << 8); SM.sp += 2; return v; }

static inline uint8_t sm_get8(int r) {
  switch (r) {
    case 0: return SM.b; case 1: return SM.c; case 2: return SM.d; case 3: return SM.e;
    case 4: return SM.h; case 5: return SM.l; case 6: return gb_rd((uint16_t)((SM.h << 8) | SM.l));
    default: return SM.a;
  }
}
static inline void sm_set8(int r, uint8_t v) {
  switch (r) {
    case 0: SM.b = v; break; case 1: SM.c = v; break; case 2: SM.d = v; break; case 3: SM.e = v; break;
    case 4: SM.h = v; break; case 5: SM.l = v; break; case 6: gb_wr((uint16_t)((SM.h << 8) | SM.l), v); break;
    default: SM.a = v; break;
  }
}
static inline uint8_t sm_inc8(uint8_t v) {
  uint8_t r = (uint8_t)(v + 1u);
  SM.f = (uint8_t)((SM.f & GB_FC) | (r == 0 ? GB_FZ : 0) | ((r & 0x0Fu) == 0 ? GB_FH : 0));
  return r;
}
static inline uint8_t sm_dec8(uint8_t v) {
  uint8_t r = (uint8_t)(v - 1u);
  SM.f = (uint8_t)((SM.f & GB_FC) | GB_FN | (r == 0 ? GB_FZ : 0) | ((v & 0x0Fu) == 0 ? GB_FH : 0));
  return r;
}
static inline void sm_alu(int op, uint8_t v) {
  uint32_t res, cy = (SM.f & GB_FC) ? 1u : 0u;
  switch (op) {
    case 0: // ADD
      res = (uint32_t)SM.a + v;
      SM.f = (uint8_t)(((res & 0xFFu) == 0 ? GB_FZ : 0) | (((SM.a & 15u) + (v & 15u) > 15u) ? GB_FH : 0) | (res > 0xFFu ? GB_FC : 0));
      SM.a = (uint8_t)res; break;
    case 1: // ADC
      res = (uint32_t)SM.a + v + cy;
      SM.f = (uint8_t)(((res & 0xFFu) == 0 ? GB_FZ : 0) | (((SM.a & 15u) + (v & 15u) + cy > 15u) ? GB_FH : 0) | (res > 0xFFu ? GB_FC : 0));
      SM.a = (uint8_t)res; break;
    case 2: // SUB
      res = (uint32_t)SM.a - v;
      SM.f = (uint8_t)(GB_FN | ((res & 0xFFu) == 0 ? GB_FZ : 0) | (((SM.a & 15u) < (v & 15u)) ? GB_FH : 0) | (SM.a < v ? GB_FC : 0));
      SM.a = (uint8_t)res; break;
    case 3: // SBC
      res = (uint32_t)SM.a - v - cy;
      SM.f = (uint8_t)(GB_FN | ((res & 0xFFu) == 0 ? GB_FZ : 0) | (((int)(SM.a & 15u) - (int)(v & 15u) - (int)cy < 0) ? GB_FH : 0) | (res > 0xFFu ? GB_FC : 0));
      SM.a = (uint8_t)res; break;
    case 4: SM.a &= v; SM.f = (uint8_t)(GB_FH | (SM.a == 0 ? GB_FZ : 0)); break;
    case 5: SM.a ^= v; SM.f = (uint8_t)(SM.a == 0 ? GB_FZ : 0); break;
    case 6: SM.a |= v; SM.f = (uint8_t)(SM.a == 0 ? GB_FZ : 0); break;
    case 7: // CP
      res = (uint32_t)SM.a - v;
      SM.f = (uint8_t)(GB_FN | ((res & 0xFFu) == 0 ? GB_FZ : 0) | (((SM.a & 15u) < (v & 15u)) ? GB_FH : 0) | (SM.a < v ? GB_FC : 0));
      break;
  }
}

__attribute__((noinline))
static void sm83_run(int32_t max_cyc) {
  while (!SM.halted && SM.cycles < max_cyc) {
    if (SM.pc == GBS_RET_TRAP) { SM.halted = 1; break; }
    uint8_t op = sm_f8();
    if ((op & 0xC0u) == 0x40u) {
      if (op == 0x76u) { SM.halted = 1; break; }
      int d = (op >> 3) & 7, s = op & 7;
      sm_set8(d, sm_get8(s));
      SM.cycles += (d == 6 || s == 6) ? 8 : 4;
      continue;
    }
    if ((op & 0xC0u) == 0x80u) {
      int s = op & 7;
      sm_alu((op >> 3) & 7, sm_get8(s));
      SM.cycles += (s == 6) ? 8 : 4;
      continue;
    }
    switch (op) {
      case 0x00: SM.cycles += 4; break;
      case 0x01: { uint16_t v = sm_f16(); SM.b = (uint8_t)(v >> 8); SM.c = (uint8_t)v; SM.cycles += 12; break; }
      case 0x11: { uint16_t v = sm_f16(); SM.d = (uint8_t)(v >> 8); SM.e = (uint8_t)v; SM.cycles += 12; break; }
      case 0x21: { uint16_t v = sm_f16(); SM.h = (uint8_t)(v >> 8); SM.l = (uint8_t)v; SM.cycles += 12; break; }
      case 0x31: SM.sp = sm_f16(); SM.cycles += 12; break;
      case 0x02: gb_wr((uint16_t)((SM.b << 8) | SM.c), SM.a); SM.cycles += 8; break;
      case 0x12: gb_wr((uint16_t)((SM.d << 8) | SM.e), SM.a); SM.cycles += 8; break;
      case 0x22: { uint16_t hl = (uint16_t)((SM.h << 8) | SM.l); gb_wr(hl++, SM.a); SM.h = (uint8_t)(hl >> 8); SM.l = (uint8_t)hl; SM.cycles += 8; break; }
      case 0x32: { uint16_t hl = (uint16_t)((SM.h << 8) | SM.l); gb_wr(hl--, SM.a); SM.h = (uint8_t)(hl >> 8); SM.l = (uint8_t)hl; SM.cycles += 8; break; }
      case 0x0A: SM.a = gb_rd((uint16_t)((SM.b << 8) | SM.c)); SM.cycles += 8; break;
      case 0x1A: SM.a = gb_rd((uint16_t)((SM.d << 8) | SM.e)); SM.cycles += 8; break;
      case 0x2A: { uint16_t hl = (uint16_t)((SM.h << 8) | SM.l); SM.a = gb_rd(hl++); SM.h = (uint8_t)(hl >> 8); SM.l = (uint8_t)hl; SM.cycles += 8; break; }
      case 0x3A: { uint16_t hl = (uint16_t)((SM.h << 8) | SM.l); SM.a = gb_rd(hl--); SM.h = (uint8_t)(hl >> 8); SM.l = (uint8_t)hl; SM.cycles += 8; break; }
      case 0x08: { uint16_t a = sm_f16(); gb_wr(a, (uint8_t)SM.sp); gb_wr((uint16_t)(a + 1u), (uint8_t)(SM.sp >> 8)); SM.cycles += 20; break; }
      case 0x03: { uint16_t v = (uint16_t)(((SM.b << 8) | SM.c) + 1u); SM.b = (uint8_t)(v >> 8); SM.c = (uint8_t)v; SM.cycles += 8; break; }
      case 0x13: { uint16_t v = (uint16_t)(((SM.d << 8) | SM.e) + 1u); SM.d = (uint8_t)(v >> 8); SM.e = (uint8_t)v; SM.cycles += 8; break; }
      case 0x23: { uint16_t v = (uint16_t)(((SM.h << 8) | SM.l) + 1u); SM.h = (uint8_t)(v >> 8); SM.l = (uint8_t)v; SM.cycles += 8; break; }
      case 0x33: SM.sp++; SM.cycles += 8; break;
      case 0x0B: { uint16_t v = (uint16_t)(((SM.b << 8) | SM.c) - 1u); SM.b = (uint8_t)(v >> 8); SM.c = (uint8_t)v; SM.cycles += 8; break; }
      case 0x1B: { uint16_t v = (uint16_t)(((SM.d << 8) | SM.e) - 1u); SM.d = (uint8_t)(v >> 8); SM.e = (uint8_t)v; SM.cycles += 8; break; }
      case 0x2B: { uint16_t v = (uint16_t)(((SM.h << 8) | SM.l) - 1u); SM.h = (uint8_t)(v >> 8); SM.l = (uint8_t)v; SM.cycles += 8; break; }
      case 0x3B: SM.sp--; SM.cycles += 8; break;
      case 0x04: case 0x0C: case 0x14: case 0x1C: case 0x24: case 0x2C: case 0x34: case 0x3C: {
        int r = (op >> 3) & 7; sm_set8(r, sm_inc8(sm_get8(r))); SM.cycles += (r == 6) ? 12 : 4; break;
      }
      case 0x05: case 0x0D: case 0x15: case 0x1D: case 0x25: case 0x2D: case 0x35: case 0x3D: {
        int r = (op >> 3) & 7; sm_set8(r, sm_dec8(sm_get8(r))); SM.cycles += (r == 6) ? 12 : 4; break;
      }
      case 0x06: case 0x0E: case 0x16: case 0x1E: case 0x26: case 0x2E: case 0x36: case 0x3E: {
        int r = (op >> 3) & 7; sm_set8(r, sm_f8()); SM.cycles += (r == 6) ? 12 : 8; break;
      }
      case 0x09: case 0x19: case 0x29: case 0x39: {
        uint32_t hl = ((uint32_t)SM.h << 8) | SM.l;
        uint32_t rp = (op == 0x09) ? (((uint32_t)SM.b << 8) | SM.c) : (op == 0x19) ? (((uint32_t)SM.d << 8) | SM.e) : (op == 0x29) ? hl : SM.sp;
        uint32_t res = hl + rp;
        SM.f = (uint8_t)((SM.f & GB_FZ) | (((hl & 0x0FFFu) + (rp & 0x0FFFu) > 0x0FFFu) ? GB_FH : 0) | (res > 0xFFFFu ? GB_FC : 0));
        SM.h = (uint8_t)(res >> 8); SM.l = (uint8_t)res; SM.cycles += 8; break;
      }
      case 0x07: { uint8_t c = SM.a >> 7; SM.a = (uint8_t)((SM.a << 1) | c); SM.f = c ? GB_FC : 0; SM.cycles += 4; break; }
      case 0x0F: { uint8_t c = SM.a & 1u; SM.a = (uint8_t)((SM.a >> 1) | (c << 7)); SM.f = c ? GB_FC : 0; SM.cycles += 4; break; }
      case 0x17: { uint8_t c = SM.a >> 7; SM.a = (uint8_t)((SM.a << 1) | ((SM.f & GB_FC) ? 1u : 0u)); SM.f = c ? GB_FC : 0; SM.cycles += 4; break; }
      case 0x1F: { uint8_t c = SM.a & 1u; SM.a = (uint8_t)((SM.a >> 1) | ((SM.f & GB_FC) ? 0x80u : 0u)); SM.f = c ? GB_FC : 0; SM.cycles += 4; break; }
      case 0x10: sm_f8(); SM.cycles += 4; break; // STOP
      case 0x18: { int8_t d = (int8_t)sm_f8(); SM.pc = (uint16_t)(SM.pc + d); SM.cycles += 12; break; }
      case 0x20: { int8_t d = (int8_t)sm_f8(); if (!(SM.f & GB_FZ)) { SM.pc = (uint16_t)(SM.pc + d); SM.cycles += 12; } else SM.cycles += 8; break; }
      case 0x28: { int8_t d = (int8_t)sm_f8(); if (  SM.f & GB_FZ ) { SM.pc = (uint16_t)(SM.pc + d); SM.cycles += 12; } else SM.cycles += 8; break; }
      case 0x30: { int8_t d = (int8_t)sm_f8(); if (!(SM.f & GB_FC)) { SM.pc = (uint16_t)(SM.pc + d); SM.cycles += 12; } else SM.cycles += 8; break; }
      case 0x38: { int8_t d = (int8_t)sm_f8(); if (  SM.f & GB_FC ) { SM.pc = (uint16_t)(SM.pc + d); SM.cycles += 12; } else SM.cycles += 8; break; }
      case 0x27: { // DAA
        uint8_t corr = 0, fc = SM.f & GB_FC;
        if (!(SM.f & GB_FN)) {
          if ((SM.f & GB_FH) || (SM.a & 0x0Fu) > 9u) corr |= 0x06u;
          if (fc || SM.a > 0x99u) { corr |= 0x60u; fc = GB_FC; }
          SM.a = (uint8_t)(SM.a + corr);
        } else {
          if (SM.f & GB_FH) corr |= 0x06u;
          if (fc) corr |= 0x60u;
          SM.a = (uint8_t)(SM.a - corr);
        }
        SM.f = (uint8_t)((SM.f & GB_FN) | fc | (SM.a == 0 ? GB_FZ : 0)); SM.cycles += 4; break;
      }
      case 0x2F: SM.a = (uint8_t)~SM.a; SM.f |= (GB_FN | GB_FH); SM.cycles += 4; break;
      case 0x37: SM.f = (uint8_t)((SM.f & GB_FZ) | GB_FC); SM.cycles += 4; break;
      case 0x3F: SM.f = (uint8_t)((SM.f & GB_FZ) | ((SM.f & GB_FC) ? 0u : GB_FC)); SM.cycles += 4; break;

      case 0xC0: if (!(SM.f & GB_FZ)) { SM.pc = sm_pop(); SM.cycles += 20; } else SM.cycles += 8; break;
      case 0xC8: if (  SM.f & GB_FZ ) { SM.pc = sm_pop(); SM.cycles += 20; } else SM.cycles += 8; break;
      case 0xD0: if (!(SM.f & GB_FC)) { SM.pc = sm_pop(); SM.cycles += 20; } else SM.cycles += 8; break;
      case 0xD8: if (  SM.f & GB_FC ) { SM.pc = sm_pop(); SM.cycles += 20; } else SM.cycles += 8; break;
      case 0xC9: case 0xD9: SM.pc = sm_pop(); SM.cycles += 16; break;
      case 0xC1: { uint16_t v = sm_pop(); SM.b = (uint8_t)(v >> 8); SM.c = (uint8_t)v; SM.cycles += 12; break; }
      case 0xD1: { uint16_t v = sm_pop(); SM.d = (uint8_t)(v >> 8); SM.e = (uint8_t)v; SM.cycles += 12; break; }
      case 0xE1: { uint16_t v = sm_pop(); SM.h = (uint8_t)(v >> 8); SM.l = (uint8_t)v; SM.cycles += 12; break; }
      case 0xF1: { uint16_t v = sm_pop(); SM.a = (uint8_t)(v >> 8); SM.f = (uint8_t)(v & 0xF0u); SM.cycles += 12; break; }
      case 0xC5: sm_push((uint16_t)((SM.b << 8) | SM.c)); SM.cycles += 16; break;
      case 0xD5: sm_push((uint16_t)((SM.d << 8) | SM.e)); SM.cycles += 16; break;
      case 0xE5: sm_push((uint16_t)((SM.h << 8) | SM.l)); SM.cycles += 16; break;
      case 0xF5: sm_push((uint16_t)((SM.a << 8) | (SM.f & 0xF0u))); SM.cycles += 16; break;
      case 0xC2: { uint16_t a = sm_f16(); if (!(SM.f & GB_FZ)) { SM.pc = a; SM.cycles += 16; } else SM.cycles += 12; break; }
      case 0xCA: { uint16_t a = sm_f16(); if (  SM.f & GB_FZ ) { SM.pc = a; SM.cycles += 16; } else SM.cycles += 12; break; }
      case 0xD2: { uint16_t a = sm_f16(); if (!(SM.f & GB_FC)) { SM.pc = a; SM.cycles += 16; } else SM.cycles += 12; break; }
      case 0xDA: { uint16_t a = sm_f16(); if (  SM.f & GB_FC ) { SM.pc = a; SM.cycles += 16; } else SM.cycles += 12; break; }
      case 0xC3: SM.pc = sm_f16(); SM.cycles += 16; break;
      case 0xC4: { uint16_t a = sm_f16(); if (!(SM.f & GB_FZ)) { sm_push(SM.pc); SM.pc = a; SM.cycles += 24; } else SM.cycles += 12; break; }
      case 0xCC: { uint16_t a = sm_f16(); if (  SM.f & GB_FZ ) { sm_push(SM.pc); SM.pc = a; SM.cycles += 24; } else SM.cycles += 12; break; }
      case 0xD4: { uint16_t a = sm_f16(); if (!(SM.f & GB_FC)) { sm_push(SM.pc); SM.pc = a; SM.cycles += 24; } else SM.cycles += 12; break; }
      case 0xDC: { uint16_t a = sm_f16(); if (  SM.f & GB_FC ) { sm_push(SM.pc); SM.pc = a; SM.cycles += 24; } else SM.cycles += 12; break; }
      case 0xCD: { uint16_t a = sm_f16(); sm_push(SM.pc); SM.pc = a; SM.cycles += 24; break; }
      case 0xC6: case 0xCE: case 0xD6: case 0xDE: case 0xE6: case 0xEE: case 0xF6: case 0xFE:
        sm_alu((op >> 3) & 7, sm_f8()); SM.cycles += 8; break;
      case 0xC7: case 0xCF: case 0xD7: case 0xDF: case 0xE7: case 0xEF: case 0xF7: case 0xFF:
        sm_push(SM.pc); SM.pc = (uint16_t)(G_load_addr + (op & 0x38u)); SM.cycles += 16; break;
      case 0xE0: gb_wr((uint16_t)(0xFF00u | sm_f8()), SM.a); SM.cycles += 12; break;
      case 0xF0: SM.a = gb_rd((uint16_t)(0xFF00u | sm_f8())); SM.cycles += 12; break;
      case 0xE2: gb_wr((uint16_t)(0xFF00u | SM.c), SM.a); SM.cycles += 8; break;
      case 0xF2: SM.a = gb_rd((uint16_t)(0xFF00u | SM.c)); SM.cycles += 8; break;
      case 0xEA: gb_wr(sm_f16(), SM.a); SM.cycles += 16; break;
      case 0xFA: SM.a = gb_rd(sm_f16()); SM.cycles += 16; break;
      case 0xE8: {
        int8_t d = (int8_t)sm_f8(); uint16_t r = (uint16_t)(SM.sp + d);
        SM.f = (uint8_t)((((SM.sp ^ d ^ r) & 0x10u) ? GB_FH : 0) | (((SM.sp ^ d ^ r) & 0x100u) ? GB_FC : 0));
        SM.sp = r; SM.cycles += 16; break;
      }
      case 0xF8: {
        int8_t d = (int8_t)sm_f8(); uint16_t r = (uint16_t)(SM.sp + d);
        SM.f = (uint8_t)((((SM.sp ^ d ^ r) & 0x10u) ? GB_FH : 0) | (((SM.sp ^ d ^ r) & 0x100u) ? GB_FC : 0));
        SM.h = (uint8_t)(r >> 8); SM.l = (uint8_t)r; SM.cycles += 12; break;
      }
      case 0xE9: SM.pc = (uint16_t)((SM.h << 8) | SM.l); SM.cycles += 4; break;
      case 0xF9: SM.sp = (uint16_t)((SM.h << 8) | SM.l); SM.cycles += 8; break;
      case 0xF3: case 0xFB: SM.cycles += 4; break; // DI / EI
      case 0xCB: {
        uint8_t cb = sm_f8();
        int reg = cb & 7;
        uint8_t v = sm_get8(reg), r = v, cy = (SM.f & GB_FC) ? 1u : 0u, nc = 0;
        switch (cb >> 3) {
          case 0: nc = v >> 7; r = (uint8_t)((v << 1) | nc); SM.f = (uint8_t)((r == 0 ? GB_FZ : 0) | (nc ? GB_FC : 0)); break;
          case 1: nc = v & 1u; r = (uint8_t)((v >> 1) | (nc << 7)); SM.f = (uint8_t)((r == 0 ? GB_FZ : 0) | (nc ? GB_FC : 0)); break;
          case 2: nc = v >> 7; r = (uint8_t)((v << 1) | cy); SM.f = (uint8_t)((r == 0 ? GB_FZ : 0) | (nc ? GB_FC : 0)); break;
          case 3: nc = v & 1u; r = (uint8_t)((v >> 1) | (cy << 7)); SM.f = (uint8_t)((r == 0 ? GB_FZ : 0) | (nc ? GB_FC : 0)); break;
          case 4: nc = v >> 7; r = (uint8_t)(v << 1); SM.f = (uint8_t)((r == 0 ? GB_FZ : 0) | (nc ? GB_FC : 0)); break;
          case 5: nc = v & 1u; r = (uint8_t)((v >> 1) | (v & 0x80u)); SM.f = (uint8_t)((r == 0 ? GB_FZ : 0) | (nc ? GB_FC : 0)); break;
          case 6: r = (uint8_t)((v << 4) | (v >> 4)); SM.f = (uint8_t)(r == 0 ? GB_FZ : 0); break; // SWAP
          case 7: nc = v & 1u; r = (uint8_t)(v >> 1); SM.f = (uint8_t)((r == 0 ? GB_FZ : 0) | (nc ? GB_FC : 0)); break;
          default: {
            uint8_t bit = (cb >> 3) & 7u;
            if ((cb & 0xC0u) == 0x40u) {
              SM.f = (uint8_t)((SM.f & GB_FC) | GB_FH | ((v & (1u << bit)) ? 0u : GB_FZ));
              SM.cycles += (reg == 6) ? 12 : 8;
              goto cb_done;
            } else if ((cb & 0xC0u) == 0x80u) r = (uint8_t)(v & ~(1u << bit));
            else r = (uint8_t)(v | (1u << bit));
            break;
          }
        }
        sm_set8(reg, r);
        SM.cycles += (reg == 6) ? 16 : 8;
        cb_done: break;
      }
      default: SM.cycles += 4; break;
    }
  }
}

static void gbs_call(uint16_t addr, uint8_t a_val, int32_t max_cyc) {
  SM.sp = G_sp_init;
  sm_push(GBS_RET_TRAP);
  SM.a = a_val;
  SM.pc = addr;
  SM.halted = 0;
  SM.cycles = 0;
  sm83_run(max_cyc);
}

static void gbs_cpy_str(char *dst, int cap, const uint8_t *src, int maxn) {
  int o = 0;
  for (int i = 0; i < maxn && src[i] && o < cap - 1; i++) {
    uint8_t c = src[i];
    if (c >= 0x20 && c < 0x7F) dst[o++] = (char)c;
  }
  while (o > 0 && dst[o - 1] == ' ') o--;
  dst[o] = 0;
}

static int gbs_start(const uint8_t *raw, uint32_t size, char *title, int title_cap, char *err, int err_cap) {
  (void)err_cap;
  G_active = 0;
  title[0] = 0;
  if (!raw || size < 0x70u || memcmp(raw, "GBS", 3) != 0) { strcpy(err, "GBS: bad header"); return -1; }

  G_songs     = raw[4] ? raw[4] : 1u;
  G_cur_song  = raw[5] > 0 ? (uint8_t)(raw[5] - 1u) : 0u;
  if (con_req_subsong >= 0 && con_req_subsong < (int)G_songs) G_cur_song = (uint8_t)con_req_subsong;
  if (G_cur_song >= G_songs) G_cur_song = 0;
  G_load_addr = rd_le16(raw + 6);
  G_init_addr = rd_le16(raw + 8);
  G_play_addr = rd_le16(raw + 10);
  G_sp_init   = rd_le16(raw + 12);
  if (G_sp_init == 0) G_sp_init = 0xFFFEu;
  G_tma = raw[14];
  G_tac = raw[15];
  G_rom = raw + 0x70u;
  G_rom_size = size - 0x70u;
  G_cur_bank = 1u;

  char song[36], author[36];
  gbs_cpy_str(song, sizeof(song), raw + 16, 32);
  gbs_cpy_str(author, sizeof(author), raw + 48, 32);
  int o = 0;
  if (author[0] && author[0] != '<') {
    for (int i = 0; author[i] && o < title_cap - 1; i++) title[o++] = author[i];
    if (song[0] && o + 3 < title_cap) { title[o++] = ' '; title[o++] = '-'; title[o++] = ' '; }
  }
  for (int i = 0; song[i] && o < title_cap - 1; i++) title[o++] = song[i];
  title[o] = 0;

  memset(con_ram, 0, 65536u);
  memset(&SM, 0, sizeof(SM));
  vgm_gb_init(&G_apu);
  memset(G_len_cnt, 0, sizeof(G_len_cnt));
  G_sw_div = G_sw_en = 0; G_sw_freq = 0;
  G_fseq_acc = 0; G_fseq_step = 0;

  // GBS spec: power on APU registers before INIT
  gb_wr(0xFF26u, 0x80u);
  gb_wr(0xFF25u, 0xFFu);
  gb_wr(0xFF24u, 0x77u);
  gbs_update_rate();
  gbs_call(G_init_addr, G_cur_song, 500000);

  G_frame_idx = 0;
  G_total_frames = 180u * G_play_hz;
  G_samp_left = 0;
  G_active = 1;
  return 0;
}

static void gbs_clock_len_sweep(int n) {
  // Clock 256 Hz length counters & 128 Hz Ch1 sweep (~94 samples at 24 kHz)
  G_fseq_acc += (uint32_t)n;
  while (G_fseq_acc >= 94u) {
    G_fseq_acc -= 94u;
    static const uint8_t ctl_reg[4] = { 0x04, 0x09, 0x0E, 0x13 };
    for (int c = 0; c < 4; c++) {
      if ((G_apu.regs[ctl_reg[c]] & 0x40u) && G_len_cnt[c] > 0) {
        if (--G_len_cnt[c] == 0) G_apu.on[c] = 0;
      }
    }
    if ((G_fseq_step & 1u) == 1u && G_sw_en && G_apu.on[0]) {
      uint8_t nr10 = G_apu.regs[0x00];
      uint8_t per = (nr10 >> 4) & 7u, sh = nr10 & 7u;
      if (G_sw_div > 0) G_sw_div--;
      if (G_sw_div == 0) {
        G_sw_div = per ? per : 8u;
        if (per && sh) {
          int32_t d = (int32_t)(G_sw_freq >> sh);
          int32_t nf = (nr10 & 8u) ? ((int32_t)G_sw_freq - d) : ((int32_t)G_sw_freq + d);
          if (nf > 2047) { G_apu.on[0] = 0; G_sw_en = 0; }
          else if (nf >= 0) {
            G_sw_freq = (uint16_t)nf;
            G_apu.regs[0x03] = (uint8_t)nf;
            G_apu.regs[0x04] = (uint8_t)((G_apu.regs[0x04] & 0xF8u) | ((nf >> 8) & 7u));
          }
        }
      }
    }
    G_fseq_step++;
  }
}

static int gbs_render(int32_t *bl, int32_t *br, int n) {
  int done = 0;
  while (done < n && G_active) {
    if (G_samp_left == 0u) {
      if (G_frame_idx >= G_total_frames) { G_active = 0; break; }
      gbs_call(G_play_addr, 0, GBS_MAX_CYC);
      G_frame_idx++;
      G_samp_left = G_frame_samps;
    }
    int k = n - done;
    if (k > (int)G_samp_left) k = (int)G_samp_left;
    gbs_clock_len_sweep(k);
    vgm_gb_render(&G_apu, bl + done, br + done, k);
    G_samp_left -= (uint32_t)k;
    done += k;
  }
  return !G_active;
}

static void gbs_stop(void) { G_active = 0; }

static void gbs_info(fmt_info_t *o) {
  o->channels = 4;
  o->samples = G_songs;
  o->order = G_cur_song;
  o->pattern = (int)(G_frame_idx / 64u);
  o->row = (int)(G_frame_idx & 63u);
  o->song_len = (int)(G_total_frames / 64u);
  o->speed = 1;
  o->bpm = (int)G_play_hz;
}

static void gbs_vu(uint8_t *vu, int max_ch) {
  for (int i = 0; i < 4 && i < max_ch; i++) vu[i] = G_apu.vu[i];
}

static int gbs_pos(uint32_t *cur_s, uint32_t *tot_s) {
  uint32_t hz = G_play_hz ? G_play_hz : 60u;
  if (cur_s) *cur_s = G_frame_idx / hz;
  if (tot_s) *tot_s = G_total_frames / hz;
  return 2;
}

static int gbs_subsong(int *cur0, int *tot) {
  *cur0 = (int)G_cur_song;
  *tot  = (int)(G_songs ? G_songs : 1u);
  return (*tot > 1);
}

const con_backend_t con_be_gbs = {
  gbs_start, gbs_render, gbs_stop, gbs_info, gbs_vu, gbs_pos, gbs_subsong
};
