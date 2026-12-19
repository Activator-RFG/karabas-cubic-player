// Fast, paged NMOS 6502 CPU emulator for NES (.nsf/.nsfe) and Atari (.sap).
#include <string.h>
#include "cpu6502.h"

#define P_C 0x01u
#define P_Z 0x02u
#define P_I 0x04u
#define P_D 0x08u
#define P_B 0x10u
#define P_U 0x20u
#define P_V 0x40u
#define P_N 0x80u

static inline uint8_t rd8(cpu6502_t *c, uint16_t a) {
  const uint8_t *pg = c->rd_page[a >> 12];
  return pg ? pg[a & 0x0FFFu] : (c->io_rd ? c->io_rd(c, a) : 0xFFu);
}
static inline void wr8(cpu6502_t *c, uint16_t a, uint8_t v) {
  uint8_t *pg = c->wr_page[a >> 12];
  if (pg) pg[a & 0x0FFFu] = v;
  else if (c->io_wr) c->io_wr(c, a, v);
}
static inline uint16_t rd16(cpu6502_t *c, uint16_t a) {
  return (uint16_t)rd8(c, a) | ((uint16_t)rd8(c, (uint16_t)(a + 1u)) << 8);
}
static inline uint8_t fetch8(cpu6502_t *c) { return rd8(c, c->pc++); }
static inline uint16_t fetch16(cpu6502_t *c) { uint8_t lo = fetch8(c), hi = fetch8(c); return (uint16_t)(lo | (hi << 8)); }
static inline void push8(cpu6502_t *c, uint8_t v) { wr8(c, (uint16_t)(0x0100u | c->s--), v); }
static inline uint8_t pop8(cpu6502_t *c) { return rd8(c, (uint16_t)(0x0100u | ++c->s)); }
static inline void set_nz(cpu6502_t *c, uint8_t v) {
  c->p = (uint8_t)((c->p & ~(P_N | P_Z)) | (v & P_N) | (v == 0 ? P_Z : 0));
}

static inline uint16_t am_zpg(cpu6502_t *c)  { return fetch8(c); }
static inline uint16_t am_zpx(cpu6502_t *c)  { return (uint8_t)(fetch8(c) + c->x); }
static inline uint16_t am_zpy(cpu6502_t *c)  { return (uint8_t)(fetch8(c) + c->y); }
static inline uint16_t am_abs(cpu6502_t *c)  { return fetch16(c); }
static inline uint16_t am_abx(cpu6502_t *c)  { return (uint16_t)(fetch16(c) + c->x); }
static inline uint16_t am_aby(cpu6502_t *c)  { return (uint16_t)(fetch16(c) + c->y); }
static inline uint16_t am_izx(cpu6502_t *c)  {
  uint8_t zp = (uint8_t)(fetch8(c) + c->x);
  return (uint16_t)rd8(c, zp) | ((uint16_t)rd8(c, (uint8_t)(zp + 1u)) << 8);
}
static inline uint16_t am_izy(cpu6502_t *c)  {
  uint8_t zp = fetch8(c);
  uint16_t base = (uint16_t)rd8(c, zp) | ((uint16_t)rd8(c, (uint8_t)(zp + 1u)) << 8);
  return (uint16_t)(base + c->y);
}

static inline void op_adc(cpu6502_t *c, uint8_t v) {
  uint32_t cy = c->p & P_C;
  if (c->bcd_enable && (c->p & P_D)) {
    uint32_t lo = (c->a & 0x0Fu) + (v & 0x0Fu) + cy;
    uint32_t hi = (c->a & 0xF0u) + (v & 0xF0u);
    if (lo > 9u) { lo += 6u; hi += 0x10u; }
    uint32_t bin = (uint32_t)c->a + v + cy;
    c->p &= (uint8_t)~(P_C | P_Z | P_N | P_V);
    if ((bin & 0xFFu) == 0) c->p |= P_Z;
    if (hi & 0x80u) c->p |= P_N;
    if (~(c->a ^ v) & (c->a ^ hi) & 0x80u) c->p |= P_V;
    if (hi > 0x90u) hi += 0x60u;
    if (hi & 0x100u) c->p |= P_C;
    c->a = (uint8_t)((hi & 0xF0u) | (lo & 0x0Fu));
  } else {
    uint32_t res = (uint32_t)c->a + v + cy;
    c->p &= (uint8_t)~(P_C | P_Z | P_N | P_V);
    if (res > 0xFFu) c->p |= P_C;
    if (~(c->a ^ v) & (c->a ^ res) & 0x80u) c->p |= P_V;
    c->a = (uint8_t)res;
    set_nz(c, c->a);
  }
}

static inline void op_sbc(cpu6502_t *c, uint8_t v) {
  uint32_t brw = (c->p & P_C) ? 0u : 1u;
  uint32_t bin = (uint32_t)c->a - v - brw;
  if (c->bcd_enable && (c->p & P_D)) {
    int32_t lo = (int32_t)(c->a & 0x0Fu) - (int32_t)(v & 0x0Fu) - (int32_t)brw;
    int32_t hi = (int32_t)(c->a & 0xF0u) - (int32_t)(v & 0xF0u);
    if (lo < 0) { lo -= 6; hi -= 0x10; }
    if (hi < 0) hi -= 0x60;
    c->p &= (uint8_t)~(P_C | P_Z | P_N | P_V);
    if (bin < 0x100u) c->p |= P_C;
    if ((c->a ^ v) & (c->a ^ bin) & 0x80u) c->p |= P_V;
    if ((bin & 0xFFu) == 0) c->p |= P_Z;
    if (bin & 0x80u) c->p |= P_N;
    c->a = (uint8_t)((hi & 0xF0) | (lo & 0x0F));
  } else {
    c->p &= (uint8_t)~(P_C | P_Z | P_N | P_V);
    if (bin < 0x100u) c->p |= P_C;
    if ((c->a ^ v) & (c->a ^ bin) & 0x80u) c->p |= P_V;
    c->a = (uint8_t)bin;
    set_nz(c, c->a);
  }
}

static inline void op_cmp(cpu6502_t *c, uint8_t reg, uint8_t v) {
  uint16_t d = (uint16_t)reg - (uint16_t)v;
  c->p = (uint8_t)((c->p & ~(P_C | P_Z | P_N)) | (reg >= v ? P_C : 0) | ((d & 0xFFu) == 0 ? P_Z : 0) | (d & P_N));
}

static inline void op_branch(cpu6502_t *c, int cond) {
  int8_t d = (int8_t)fetch8(c);
  if (cond) {
    uint16_t old = c->pc;
    c->pc = (uint16_t)(c->pc + d);
    c->cycles += ((old ^ c->pc) & 0xFF00u) ? 2 : 1;
  }
}

void cpu6502_init(cpu6502_t *c, uint8_t bcd_enable, c65_rd_fn io_rd, c65_wr_fn io_wr, void *user) {
  memset(c, 0, sizeof(*c));
  c->s = 0xFDu;
  c->p = P_U | P_I;
  c->bcd_enable = bcd_enable;
  c->io_rd = io_rd;
  c->io_wr = io_wr;
  c->user = user;
}

void cpu6502_irq(cpu6502_t *c, uint16_t vector) {
  if (c->p & P_I) return;
  push8(c, (uint8_t)(c->pc >> 8));
  push8(c, (uint8_t)c->pc);
  push8(c, (uint8_t)((c->p & ~P_B) | P_U));
  c->p |= P_I;
  c->pc = vector;
  c->cycles += 7;
}

__attribute__((noinline))
void cpu6502_run(cpu6502_t *c, int32_t max_cycles) {
  while (!c->halted && c->cycles < max_cycles) {
    if (c->stop_pc && c->pc == c->stop_pc) { c->halted = 1; break; }
    uint8_t op = fetch8(c);
    uint16_t a;
    uint8_t v, t;
    switch (op) {
      // Load / Store
      case 0xA9: c->a = fetch8(c); set_nz(c, c->a); c->cycles += 2; break;
      case 0xA5: c->a = rd8(c, am_zpg(c)); set_nz(c, c->a); c->cycles += 3; break;
      case 0xB5: c->a = rd8(c, am_zpx(c)); set_nz(c, c->a); c->cycles += 4; break;
      case 0xAD: c->a = rd8(c, am_abs(c)); set_nz(c, c->a); c->cycles += 4; break;
      case 0xBD: c->a = rd8(c, am_abx(c)); set_nz(c, c->a); c->cycles += 4; break;
      case 0xB9: c->a = rd8(c, am_aby(c)); set_nz(c, c->a); c->cycles += 4; break;
      case 0xA1: c->a = rd8(c, am_izx(c)); set_nz(c, c->a); c->cycles += 6; break;
      case 0xB1: c->a = rd8(c, am_izy(c)); set_nz(c, c->a); c->cycles += 5; break;

      case 0xA2: c->x = fetch8(c); set_nz(c, c->x); c->cycles += 2; break;
      case 0xA6: c->x = rd8(c, am_zpg(c)); set_nz(c, c->x); c->cycles += 3; break;
      case 0xB6: c->x = rd8(c, am_zpy(c)); set_nz(c, c->x); c->cycles += 4; break;
      case 0xAE: c->x = rd8(c, am_abs(c)); set_nz(c, c->x); c->cycles += 4; break;
      case 0xBE: c->x = rd8(c, am_aby(c)); set_nz(c, c->x); c->cycles += 4; break;

      case 0xA0: c->y = fetch8(c); set_nz(c, c->y); c->cycles += 2; break;
      case 0xA4: c->y = rd8(c, am_zpg(c)); set_nz(c, c->y); c->cycles += 3; break;
      case 0xB4: c->y = rd8(c, am_zpx(c)); set_nz(c, c->y); c->cycles += 4; break;
      case 0xAC: c->y = rd8(c, am_abs(c)); set_nz(c, c->y); c->cycles += 4; break;
      case 0xBC: c->y = rd8(c, am_abx(c)); set_nz(c, c->y); c->cycles += 4; break;

      case 0x85: wr8(c, am_zpg(c), c->a); c->cycles += 3; break;
      case 0x95: wr8(c, am_zpx(c), c->a); c->cycles += 4; break;
      case 0x8D: wr8(c, am_abs(c), c->a); c->cycles += 4; break;
      case 0x9D: wr8(c, am_abx(c), c->a); c->cycles += 5; break;
      case 0x99: wr8(c, am_aby(c), c->a); c->cycles += 5; break;
      case 0x81: wr8(c, am_izx(c), c->a); c->cycles += 6; break;
      case 0x91: wr8(c, am_izy(c), c->a); c->cycles += 6; break;

      case 0x86: wr8(c, am_zpg(c), c->x); c->cycles += 3; break;
      case 0x96: wr8(c, am_zpy(c), c->x); c->cycles += 4; break;
      case 0x8E: wr8(c, am_abs(c), c->x); c->cycles += 4; break;

      case 0x84: wr8(c, am_zpg(c), c->y); c->cycles += 3; break;
      case 0x94: wr8(c, am_zpx(c), c->y); c->cycles += 4; break;
      case 0x8C: wr8(c, am_abs(c), c->y); c->cycles += 4; break;

      // Transfers
      case 0xAA: c->x = c->a; set_nz(c, c->x); c->cycles += 2; break;
      case 0xA8: c->y = c->a; set_nz(c, c->y); c->cycles += 2; break;
      case 0xBA: c->x = c->s; set_nz(c, c->x); c->cycles += 2; break;
      case 0x8A: c->a = c->x; set_nz(c, c->a); c->cycles += 2; break;
      case 0x9A: c->s = c->x; c->cycles += 2; break;
      case 0x98: c->a = c->y; set_nz(c, c->a); c->cycles += 2; break;

      // Stack
      case 0x48: push8(c, c->a); c->cycles += 3; break;
      case 0x08: push8(c, (uint8_t)(c->p | P_B | P_U)); c->cycles += 3; break;
      case 0x68: c->a = pop8(c); set_nz(c, c->a); c->cycles += 4; break;
      case 0x28: c->p = (uint8_t)((pop8(c) & ~P_B) | P_U); c->cycles += 4; break;

      // Logic: AND, ORA, EOR, BIT
      case 0x29: c->a &= fetch8(c); set_nz(c, c->a); c->cycles += 2; break;
      case 0x25: c->a &= rd8(c, am_zpg(c)); set_nz(c, c->a); c->cycles += 3; break;
      case 0x35: c->a &= rd8(c, am_zpx(c)); set_nz(c, c->a); c->cycles += 4; break;
      case 0x2D: c->a &= rd8(c, am_abs(c)); set_nz(c, c->a); c->cycles += 4; break;
      case 0x3D: c->a &= rd8(c, am_abx(c)); set_nz(c, c->a); c->cycles += 4; break;
      case 0x39: c->a &= rd8(c, am_aby(c)); set_nz(c, c->a); c->cycles += 4; break;
      case 0x21: c->a &= rd8(c, am_izx(c)); set_nz(c, c->a); c->cycles += 6; break;
      case 0x31: c->a &= rd8(c, am_izy(c)); set_nz(c, c->a); c->cycles += 5; break;

      case 0x09: c->a |= fetch8(c); set_nz(c, c->a); c->cycles += 2; break;
      case 0x05: c->a |= rd8(c, am_zpg(c)); set_nz(c, c->a); c->cycles += 3; break;
      case 0x15: c->a |= rd8(c, am_zpx(c)); set_nz(c, c->a); c->cycles += 4; break;
      case 0x0D: c->a |= rd8(c, am_abs(c)); set_nz(c, c->a); c->cycles += 4; break;
      case 0x1D: c->a |= rd8(c, am_abx(c)); set_nz(c, c->a); c->cycles += 4; break;
      case 0x19: c->a |= rd8(c, am_aby(c)); set_nz(c, c->a); c->cycles += 4; break;
      case 0x01: c->a |= rd8(c, am_izx(c)); set_nz(c, c->a); c->cycles += 6; break;
      case 0x11: c->a |= rd8(c, am_izy(c)); set_nz(c, c->a); c->cycles += 5; break;

      case 0x49: c->a ^= fetch8(c); set_nz(c, c->a); c->cycles += 2; break;
      case 0x45: c->a ^= rd8(c, am_zpg(c)); set_nz(c, c->a); c->cycles += 3; break;
      case 0x55: c->a ^= rd8(c, am_zpx(c)); set_nz(c, c->a); c->cycles += 4; break;
      case 0x4D: c->a ^= rd8(c, am_abs(c)); set_nz(c, c->a); c->cycles += 4; break;
      case 0x5D: c->a ^= rd8(c, am_abx(c)); set_nz(c, c->a); c->cycles += 4; break;
      case 0x59: c->a ^= rd8(c, am_aby(c)); set_nz(c, c->a); c->cycles += 4; break;
      case 0x41: c->a ^= rd8(c, am_izx(c)); set_nz(c, c->a); c->cycles += 6; break;
      case 0x51: c->a ^= rd8(c, am_izy(c)); set_nz(c, c->a); c->cycles += 5; break;

      case 0x24: v = rd8(c, am_zpg(c)); c->p = (uint8_t)((c->p & ~(P_N|P_V|P_Z)) | (v & (P_N|P_V)) | ((c->a & v) == 0 ? P_Z : 0)); c->cycles += 3; break;
      case 0x2C: v = rd8(c, am_abs(c)); c->p = (uint8_t)((c->p & ~(P_N|P_V|P_Z)) | (v & (P_N|P_V)) | ((c->a & v) == 0 ? P_Z : 0)); c->cycles += 4; break;

      // Arithmetic: ADC, SBC, CMP, CPX, CPY
      case 0x69: op_adc(c, fetch8(c)); c->cycles += 2; break;
      case 0x65: op_adc(c, rd8(c, am_zpg(c))); c->cycles += 3; break;
      case 0x75: op_adc(c, rd8(c, am_zpx(c))); c->cycles += 4; break;
      case 0x6D: op_adc(c, rd8(c, am_abs(c))); c->cycles += 4; break;
      case 0x7D: op_adc(c, rd8(c, am_abx(c))); c->cycles += 4; break;
      case 0x79: op_adc(c, rd8(c, am_aby(c))); c->cycles += 4; break;
      case 0x61: op_adc(c, rd8(c, am_izx(c))); c->cycles += 6; break;
      case 0x71: op_adc(c, rd8(c, am_izy(c))); c->cycles += 5; break;

      case 0xE9: case 0xEB: op_sbc(c, fetch8(c)); c->cycles += 2; break;
      case 0xE5: op_sbc(c, rd8(c, am_zpg(c))); c->cycles += 3; break;
      case 0xF5: op_sbc(c, rd8(c, am_zpx(c))); c->cycles += 4; break;
      case 0xED: op_sbc(c, rd8(c, am_abs(c))); c->cycles += 4; break;
      case 0xFD: op_sbc(c, rd8(c, am_abx(c))); c->cycles += 4; break;
      case 0xF9: op_sbc(c, rd8(c, am_aby(c))); c->cycles += 4; break;
      case 0xE1: op_sbc(c, rd8(c, am_izx(c))); c->cycles += 6; break;
      case 0xF1: op_sbc(c, rd8(c, am_izy(c))); c->cycles += 5; break;

      case 0xC9: op_cmp(c, c->a, fetch8(c)); c->cycles += 2; break;
      case 0xC5: op_cmp(c, c->a, rd8(c, am_zpg(c))); c->cycles += 3; break;
      case 0xD5: op_cmp(c, c->a, rd8(c, am_zpx(c))); c->cycles += 4; break;
      case 0xCD: op_cmp(c, c->a, rd8(c, am_abs(c))); c->cycles += 4; break;
      case 0xDD: op_cmp(c, c->a, rd8(c, am_abx(c))); c->cycles += 4; break;
      case 0xD9: op_cmp(c, c->a, rd8(c, am_aby(c))); c->cycles += 4; break;
      case 0xC1: op_cmp(c, c->a, rd8(c, am_izx(c))); c->cycles += 6; break;
      case 0xD1: op_cmp(c, c->a, rd8(c, am_izy(c))); c->cycles += 5; break;

      case 0xE0: op_cmp(c, c->x, fetch8(c)); c->cycles += 2; break;
      case 0xE4: op_cmp(c, c->x, rd8(c, am_zpg(c))); c->cycles += 3; break;
      case 0xEC: op_cmp(c, c->x, rd8(c, am_abs(c))); c->cycles += 4; break;

      case 0xC0: op_cmp(c, c->y, fetch8(c)); c->cycles += 2; break;
      case 0xC4: op_cmp(c, c->y, rd8(c, am_zpg(c))); c->cycles += 3; break;
      case 0xCC: op_cmp(c, c->y, rd8(c, am_abs(c))); c->cycles += 4; break;

      // Inc / Dec
      case 0xE6: a = am_zpg(c); v = (uint8_t)(rd8(c, a) + 1u); wr8(c, a, v); set_nz(c, v); c->cycles += 5; break;
      case 0xF6: a = am_zpx(c); v = (uint8_t)(rd8(c, a) + 1u); wr8(c, a, v); set_nz(c, v); c->cycles += 6; break;
      case 0xEE: a = am_abs(c); v = (uint8_t)(rd8(c, a) + 1u); wr8(c, a, v); set_nz(c, v); c->cycles += 6; break;
      case 0xFE: a = am_abx(c); v = (uint8_t)(rd8(c, a) + 1u); wr8(c, a, v); set_nz(c, v); c->cycles += 7; break;
      case 0xC6: a = am_zpg(c); v = (uint8_t)(rd8(c, a) - 1u); wr8(c, a, v); set_nz(c, v); c->cycles += 5; break;
      case 0xD6: a = am_zpx(c); v = (uint8_t)(rd8(c, a) - 1u); wr8(c, a, v); set_nz(c, v); c->cycles += 6; break;
      case 0xCE: a = am_abs(c); v = (uint8_t)(rd8(c, a) - 1u); wr8(c, a, v); set_nz(c, v); c->cycles += 6; break;
      case 0xDE: a = am_abx(c); v = (uint8_t)(rd8(c, a) - 1u); wr8(c, a, v); set_nz(c, v); c->cycles += 7; break;

      case 0xE8: c->x++; set_nz(c, c->x); c->cycles += 2; break;
      case 0xC8: c->y++; set_nz(c, c->y); c->cycles += 2; break;
      case 0xCA: c->x--; set_nz(c, c->x); c->cycles += 2; break;
      case 0x88: c->y--; set_nz(c, c->y); c->cycles += 2; break;

      // Shifts / Rotates
      case 0x0A: c->p = (uint8_t)((c->p & ~P_C) | (c->a >> 7)); c->a <<= 1; set_nz(c, c->a); c->cycles += 2; break;
      case 0x06: a = am_zpg(c); v = rd8(c, a); c->p = (uint8_t)((c->p & ~P_C) | (v >> 7)); v <<= 1; wr8(c, a, v); set_nz(c, v); c->cycles += 5; break;
      case 0x16: a = am_zpx(c); v = rd8(c, a); c->p = (uint8_t)((c->p & ~P_C) | (v >> 7)); v <<= 1; wr8(c, a, v); set_nz(c, v); c->cycles += 6; break;
      case 0x0E: a = am_abs(c); v = rd8(c, a); c->p = (uint8_t)((c->p & ~P_C) | (v >> 7)); v <<= 1; wr8(c, a, v); set_nz(c, v); c->cycles += 6; break;
      case 0x1E: a = am_abx(c); v = rd8(c, a); c->p = (uint8_t)((c->p & ~P_C) | (v >> 7)); v <<= 1; wr8(c, a, v); set_nz(c, v); c->cycles += 7; break;

      case 0x4A: c->p = (uint8_t)((c->p & ~P_C) | (c->a & 1u)); c->a >>= 1; set_nz(c, c->a); c->cycles += 2; break;
      case 0x46: a = am_zpg(c); v = rd8(c, a); c->p = (uint8_t)((c->p & ~P_C) | (v & 1u)); v >>= 1; wr8(c, a, v); set_nz(c, v); c->cycles += 5; break;
      case 0x56: a = am_zpx(c); v = rd8(c, a); c->p = (uint8_t)((c->p & ~P_C) | (v & 1u)); v >>= 1; wr8(c, a, v); set_nz(c, v); c->cycles += 6; break;
      case 0x4E: a = am_abs(c); v = rd8(c, a); c->p = (uint8_t)((c->p & ~P_C) | (v & 1u)); v >>= 1; wr8(c, a, v); set_nz(c, v); c->cycles += 6; break;
      case 0x5E: a = am_abx(c); v = rd8(c, a); c->p = (uint8_t)((c->p & ~P_C) | (v & 1u)); v >>= 1; wr8(c, a, v); set_nz(c, v); c->cycles += 7; break;

      case 0x2A: t = c->p & P_C; c->p = (uint8_t)((c->p & ~P_C) | (c->a >> 7)); c->a = (uint8_t)((c->a << 1) | t); set_nz(c, c->a); c->cycles += 2; break;
      case 0x26: a = am_zpg(c); v = rd8(c, a); t = c->p & P_C; c->p = (uint8_t)((c->p & ~P_C) | (v >> 7)); v = (uint8_t)((v << 1) | t); wr8(c, a, v); set_nz(c, v); c->cycles += 5; break;
      case 0x36: a = am_zpx(c); v = rd8(c, a); t = c->p & P_C; c->p = (uint8_t)((c->p & ~P_C) | (v >> 7)); v = (uint8_t)((v << 1) | t); wr8(c, a, v); set_nz(c, v); c->cycles += 6; break;
      case 0x2E: a = am_abs(c); v = rd8(c, a); t = c->p & P_C; c->p = (uint8_t)((c->p & ~P_C) | (v >> 7)); v = (uint8_t)((v << 1) | t); wr8(c, a, v); set_nz(c, v); c->cycles += 6; break;
      case 0x3E: a = am_abx(c); v = rd8(c, a); t = c->p & P_C; c->p = (uint8_t)((c->p & ~P_C) | (v >> 7)); v = (uint8_t)((v << 1) | t); wr8(c, a, v); set_nz(c, v); c->cycles += 7; break;

      case 0x6A: t = (uint8_t)((c->p & P_C) << 7); c->p = (uint8_t)((c->p & ~P_C) | (c->a & 1u)); c->a = (uint8_t)((c->a >> 1) | t); set_nz(c, c->a); c->cycles += 2; break;
      case 0x66: a = am_zpg(c); v = rd8(c, a); t = (uint8_t)((c->p & P_C) << 7); c->p = (uint8_t)((c->p & ~P_C) | (v & 1u)); v = (uint8_t)((v >> 1) | t); wr8(c, a, v); set_nz(c, v); c->cycles += 5; break;
      case 0x76: a = am_zpx(c); v = rd8(c, a); t = (uint8_t)((c->p & P_C) << 7); c->p = (uint8_t)((c->p & ~P_C) | (v & 1u)); v = (uint8_t)((v >> 1) | t); wr8(c, a, v); set_nz(c, v); c->cycles += 6; break;
      case 0x6E: a = am_abs(c); v = rd8(c, a); t = (uint8_t)((c->p & P_C) << 7); c->p = (uint8_t)((c->p & ~P_C) | (v & 1u)); v = (uint8_t)((v >> 1) | t); wr8(c, a, v); set_nz(c, v); c->cycles += 6; break;
      case 0x7E: a = am_abx(c); v = rd8(c, a); t = (uint8_t)((c->p & P_C) << 7); c->p = (uint8_t)((c->p & ~P_C) | (v & 1u)); v = (uint8_t)((v >> 1) | t); wr8(c, a, v); set_nz(c, v); c->cycles += 7; break;

      // Branches
      case 0x10: op_branch(c, !(c->p & P_N)); c->cycles += 2; break;
      case 0x30: op_branch(c,  (c->p & P_N)); c->cycles += 2; break;
      case 0x50: op_branch(c, !(c->p & P_V)); c->cycles += 2; break;
      case 0x70: op_branch(c,  (c->p & P_V)); c->cycles += 2; break;
      case 0x90: op_branch(c, !(c->p & P_C)); c->cycles += 2; break;
      case 0xB0: op_branch(c,  (c->p & P_C)); c->cycles += 2; break;
      case 0xD0: op_branch(c, !(c->p & P_Z)); c->cycles += 2; break;
      case 0xF0: op_branch(c,  (c->p & P_Z)); c->cycles += 2; break;

      // Jumps / Calls / Returns
      case 0x4C: c->pc = fetch16(c); c->cycles += 3; break;
      case 0x6C: { // JMP (ind) with NMOS page-wrap bug
        uint16_t ptr = fetch16(c);
        uint16_t ptr_hi = (uint16_t)((ptr & 0xFF00u) | ((ptr + 1u) & 0x00FFu));
        c->pc = (uint16_t)rd8(c, ptr) | ((uint16_t)rd8(c, ptr_hi) << 8);
        c->cycles += 5; break;
      }
      case 0x20: { uint16_t dst = fetch16(c); uint16_t ret = (uint16_t)(c->pc - 1u); push8(c, (uint8_t)(ret >> 8)); push8(c, (uint8_t)ret); c->pc = dst; c->cycles += 6; break; }
      case 0x60: { uint8_t lo = pop8(c), hi = pop8(c); c->pc = (uint16_t)((((uint16_t)hi << 8) | lo) + 1u); c->cycles += 6; break; }
      case 0x40: { c->p = (uint8_t)((pop8(c) & ~P_B) | P_U); uint8_t lo = pop8(c), hi = pop8(c); c->pc = (uint16_t)(((uint16_t)hi << 8) | lo); c->cycles += 6; break; }
      case 0x00: { // BRK -> halt when stop_pc==0 or vector into 0xFFFE
        c->pc++;
        if (c->stop_pc) { c->halted = 1; break; }
        push8(c, (uint8_t)(c->pc >> 8)); push8(c, (uint8_t)c->pc);
        push8(c, (uint8_t)(c->p | P_B | P_U)); c->p |= P_I;
        c->pc = rd16(c, 0xFFFEu); c->cycles += 7; break;
      }

      // Flags
      case 0x18: c->p &= (uint8_t)~P_C; c->cycles += 2; break;
      case 0x38: c->p |= P_C; c->cycles += 2; break;
      case 0x58: c->p &= (uint8_t)~P_I; c->cycles += 2; break;
      case 0x78: c->p |= P_I; c->cycles += 2; break;
      case 0xB8: c->p &= (uint8_t)~P_V; c->cycles += 2; break;
      case 0xD8: c->p &= (uint8_t)~P_D; c->cycles += 2; break;
      case 0xF8: c->p |= P_D; c->cycles += 2; break;

      // Common undocumented opcodes (LAX, SAX, DCP, ISB, SLO, RLA, SRE, RRA, multi-byte NOPs)
      case 0xA7: c->a = c->x = rd8(c, am_zpg(c)); set_nz(c, c->a); c->cycles += 3; break;
      case 0xB7: c->a = c->x = rd8(c, am_zpy(c)); set_nz(c, c->a); c->cycles += 4; break;
      case 0xAF: c->a = c->x = rd8(c, am_abs(c)); set_nz(c, c->a); c->cycles += 4; break;
      case 0xBF: c->a = c->x = rd8(c, am_aby(c)); set_nz(c, c->a); c->cycles += 4; break;
      case 0xA3: c->a = c->x = rd8(c, am_izx(c)); set_nz(c, c->a); c->cycles += 6; break;
      case 0xB3: c->a = c->x = rd8(c, am_izy(c)); set_nz(c, c->a); c->cycles += 5; break;
      case 0x87: wr8(c, am_zpg(c), (uint8_t)(c->a & c->x)); c->cycles += 3; break;
      case 0x97: wr8(c, am_zpy(c), (uint8_t)(c->a & c->x)); c->cycles += 4; break;
      case 0x8F: wr8(c, am_abs(c), (uint8_t)(c->a & c->x)); c->cycles += 4; break;
      case 0x83: wr8(c, am_izx(c), (uint8_t)(c->a & c->x)); c->cycles += 6; break;

      case 0xEA: case 0x1A: case 0x3A: case 0x5A: case 0x7A: case 0xDA: case 0xFA:
        c->cycles += 2; break;
      case 0x80: case 0x82: case 0x89: case 0xC2: case 0xE2:
      case 0x04: case 0x44: case 0x64: case 0x14: case 0x34: case 0x54: case 0x74: case 0xD4: case 0xF4:
        fetch8(c); c->cycles += 3; break;
      case 0x0C: case 0x1C: case 0x3C: case 0x5C: case 0x7C: case 0xDC: case 0xFC:
        fetch16(c); c->cycles += 4; break;

      default: // JAM / unknown -> halt cleanly
        c->halted = 1;
        break;
    }
  }
}
