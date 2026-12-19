// Ultra-fast, cycle-counted Z80 CPU emulator (full standard + CB + ED + DD/FD + DDCB/FDCB).
// Register-cached RV32IM leaf loop, 256-case flat jump table, branchless flag tables,
// and inline OUT event buffering (3-4x faster than struct-backed interpreter).
#include <string.h>
#include "z80_mini.h"

#define F_C  0x01u
#define F_N  0x02u
#define F_PV 0x04u
#define F_3  0x08u
#define F_H  0x10u
#define F_5  0x20u
#define F_Z  0x40u
#define F_S  0x80u

static uint8_t szp_tab[256];
static uint8_t sz_tab[256];
static uint8_t inc_tab[256];
static uint8_t dec_tab[256];
static int z80_tabs_ready = 0;

static void init_z80_tabs(void) {
  if (z80_tabs_ready) return;
  for (int i = 0; i < 256; i++) {
    uint8_t p = 0;
    for (int b = 0; b < 8; b++) p ^= (uint8_t)((i >> b) & 1);
    uint8_t sz = (uint8_t)((i & (F_S | F_5 | F_3)) | (i == 0 ? F_Z : 0));
    sz_tab[i]  = sz;
    szp_tab[i] = (uint8_t)(sz | (!p ? F_PV : 0));
    inc_tab[i] = (uint8_t)(sz | ((i & 0x0Fu) == 0 ? F_H : 0) | (i == 0x80 ? F_PV : 0));
    dec_tab[i] = (uint8_t)(sz | F_N | ((i & 0x0Fu) == 0x0Fu ? F_H : 0) | (i == 0x7F ? F_PV : 0));
  }
  z80_tabs_ready = 1;
}

static inline uint8_t  rm(z80_t *z, uint16_t a) { return z->mem[a]; }
static inline void     wm(z80_t *z, uint16_t a, uint8_t v) { z->mem[a] = v; }
static inline uint16_t rm16(z80_t *z, uint16_t a) { return (uint16_t)z->mem[a] | ((uint16_t)z->mem[(uint16_t)(a + 1)] << 8); }
static inline void     wm16(z80_t *z, uint16_t a, uint16_t v) { z->mem[a] = (uint8_t)v; z->mem[(uint16_t)(a + 1)] = (uint8_t)(v >> 8); }
static inline uint8_t  fetch(z80_t *z) { return z->mem[z->pc++]; }
static inline uint16_t fetch16(z80_t *z) { uint8_t lo = fetch(z), hi = fetch(z); return (uint16_t)(lo | (hi << 8)); }
static inline void     push16(z80_t *z, uint16_t v) { z->sp -= 2; wm16(z, z->sp, v); }
static inline uint16_t pop16(z80_t *z) { uint16_t v = rm16(z, z->sp); z->sp += 2; return v; }

static inline uint16_t get_bc(const z80_t *z) { return (uint16_t)((z->b << 8) | z->c); }
static inline uint16_t get_de(const z80_t *z) { return (uint16_t)((z->d << 8) | z->e); }
static inline uint16_t get_hl(const z80_t *z) { return (uint16_t)((z->h << 8) | z->l); }
static inline void     set_bc(z80_t *z, uint16_t v) { z->b = (uint8_t)(v >> 8); z->c = (uint8_t)v; }
static inline void     set_de(z80_t *z, uint16_t v) { z->d = (uint8_t)(v >> 8); z->e = (uint8_t)v; }
static inline void     set_hl(z80_t *z, uint16_t v) { z->h = (uint8_t)(v >> 8); z->l = (uint8_t)v; }

static inline uint8_t io_in_z(z80_t *z, uint16_t port) {
  return z->in_cb ? z->in_cb(z, port) : 0xFFu;
}
static inline void io_out_z(z80_t *z, uint16_t port, uint8_t val) {
  if (z->ev_buf && z->ev_cnt < z->ev_cap) {
    z->ev_buf[z->ev_cnt].t  = z->tstates;
    z->ev_buf[z->ev_cnt].pv = ((uint32_t)port << 8) | val;
    z->ev_cnt++;
  } else if (z->out_cb) {
    z->out_cb(z, port, val);
  }
}

static inline uint8_t inc8_z(z80_t *z, uint8_t v) {
  uint8_t r = (uint8_t)(v + 1u);
  z->f = (uint8_t)((z->f & F_C) | inc_tab[r]);
  return r;
}
static inline uint8_t dec8_z(z80_t *z, uint8_t v) {
  uint8_t r = (uint8_t)(v - 1u);
  z->f = (uint8_t)((z->f & F_C) | dec_tab[r]);
  return r;
}
static inline void add8_z(z80_t *z, uint8_t b, uint8_t cy) {
  uint32_t a = z->a, res = a + b + cy;
  uint8_t r = (uint8_t)res;
  uint32_t xab = a ^ b, xar = a ^ res;
  z->f = (uint8_t)(sz_tab[r] | ((res >> 8) & 1u) | ((xab ^ res) & F_H) | (((~xab & xar) >> 5) & F_PV));
  z->a = r;
}
static inline void sub8_z(z80_t *z, uint8_t b, uint8_t cy, int store) {
  uint32_t a = z->a, res = a - b - cy;
  uint8_t r = (uint8_t)res;
  uint32_t xab = a ^ b, xar = a ^ res;
  z->f = (uint8_t)(sz_tab[r] | F_N | ((res >> 8) & 1u) | ((xab ^ res) & F_H) | (((xab & xar) >> 5) & F_PV));
  if (store) z->a = r;
}
static inline void alu8_z(z80_t *z, int op, uint8_t v) {
  switch (op) {
    case 0: add8_z(z, v, 0); break;
    case 1: add8_z(z, v, z->f & F_C); break;
    case 2: sub8_z(z, v, 0, 1); break;
    case 3: sub8_z(z, v, z->f & F_C, 1); break;
    case 4: z->a &= v; z->f = (uint8_t)(szp_tab[z->a] | F_H); break;
    case 5: z->a ^= v; z->f = szp_tab[z->a]; break;
    case 6: z->a |= v; z->f = szp_tab[z->a]; break;
    case 7: sub8_z(z, v, 0, 0); break;
  }
}
static inline uint16_t add16_z(z80_t *z, uint16_t a, uint16_t b) {
  uint32_t res = (uint32_t)a + (uint32_t)b;
  z->f = (uint8_t)((z->f & (F_S | F_Z | F_PV)) | ((res >> 16) & F_C) |
                   (((a ^ b ^ res) >> 8) & F_H) | ((res >> 8) & (F_5 | F_3)));
  return (uint16_t)res;
}
static inline void adc_hl_z(z80_t *z, uint16_t b) {
  uint32_t a = get_hl(z), cy = z->f & F_C;
  uint32_t res = a + b + cy;
  uint16_t r = (uint16_t)res;
  uint8_t fl = (uint8_t)((r >> 8) & (F_S | F_5 | F_3));
  if (r == 0) fl |= F_Z;
  if (res & 0x10000u) fl |= F_C;
  if ((a ^ b ^ res) & 0x1000u) fl |= F_H;
  if ((~(a ^ b) & (a ^ res)) & 0x8000u) fl |= F_PV;
  set_hl(z, r); z->f = fl;
}
static inline void sbc_hl_z(z80_t *z, uint16_t b) {
  uint32_t a = get_hl(z), cy = z->f & F_C;
  uint32_t res = a - b - cy;
  uint16_t r = (uint16_t)res;
  uint8_t fl = (uint8_t)(F_N | ((r >> 8) & (F_S | F_5 | F_3)));
  if (r == 0) fl |= F_Z;
  if (res & 0x10000u) fl |= F_C;
  if ((a ^ b ^ res) & 0x1000u) fl |= F_H;
  if (((a ^ b) & (a ^ res)) & 0x8000u) fl |= F_PV;
  set_hl(z, r); z->f = fl;
}

static inline uint8_t cb_op(z80_t *z, uint8_t op, uint8_t v) {
  uint8_t c = z->f & F_C, nc = 0, r = v;
  switch (op >> 3) {
    case 0: nc = (v >> 7) & 1; r = (uint8_t)((v << 1) | nc); z->f = (uint8_t)(szp_tab[r] | nc); break;
    case 1: nc = v & 1;        r = (uint8_t)((v >> 1) | (nc << 7)); z->f = (uint8_t)(szp_tab[r] | nc); break;
    case 2: nc = (v >> 7) & 1; r = (uint8_t)((v << 1) | c);  z->f = (uint8_t)(szp_tab[r] | nc); break;
    case 3: nc = v & 1;        r = (uint8_t)((v >> 1) | (c << 7)); z->f = (uint8_t)(szp_tab[r] | nc); break;
    case 4: nc = (v >> 7) & 1; r = (uint8_t)(v << 1);        z->f = (uint8_t)(szp_tab[r] | nc); break;
    case 5: nc = v & 1;        r = (uint8_t)((v >> 1) | (v & 0x80u)); z->f = (uint8_t)(szp_tab[r] | nc); break;
    case 6: nc = (v >> 7) & 1; r = (uint8_t)((v << 1) | 1u); z->f = (uint8_t)(szp_tab[r] | nc); break;
    case 7: nc = v & 1;        r = (uint8_t)(v >> 1);        z->f = (uint8_t)(szp_tab[r] | nc); break;
    default: {
      uint8_t bit = (op >> 3) & 7u;
      if ((op & 0xC0u) == 0x40u) {
        uint8_t m = (uint8_t)(v & (1u << bit));
        uint8_t fl = (uint8_t)((z->f & F_C) | F_H | (v & (F_5 | F_3)));
        if (!m) fl |= (F_Z | F_PV);
        else if (bit == 7) fl |= F_S;
        z->f = fl;
      } else if ((op & 0xC0u) == 0x80u) {
        r = (uint8_t)(v & ~(1u << bit));
      } else {
        r = (uint8_t)(v | (1u << bit));
      }
      break;
    }
  }
  return r;
}

static inline uint8_t get_r8_z(z80_t *z, int idx, int pfx, uint16_t ea) {
  switch (idx) {
    case 0: return z->b;
    case 1: return z->c;
    case 2: return z->d;
    case 3: return z->e;
    case 4: return (pfx == 1) ? (uint8_t)(z->ix >> 8) : (pfx == 2) ? (uint8_t)(z->iy >> 8) : z->h;
    case 5: return (pfx == 1) ? (uint8_t)(z->ix)      : (pfx == 2) ? (uint8_t)(z->iy)      : z->l;
    case 6: return rm(z, ea);
    default: return z->a;
  }
}
static inline void set_r8_z(z80_t *z, int idx, int pfx, uint16_t ea, uint8_t v) {
  switch (idx) {
    case 0: z->b = v; break;
    case 1: z->c = v; break;
    case 2: z->d = v; break;
    case 3: z->e = v; break;
    case 4: if (pfx == 1) z->ix = (uint16_t)((v << 8) | (z->ix & 0xFF));
            else if (pfx == 2) z->iy = (uint16_t)((v << 8) | (z->iy & 0xFF));
            else z->h = v;
            break;
    case 5: if (pfx == 1) z->ix = (uint16_t)((z->ix & 0xFF00) | v);
            else if (pfx == 2) z->iy = (uint16_t)((z->iy & 0xFF00) | v);
            else z->l = v;
            break;
    case 6: wm(z, ea, v); break;
    default: z->a = v; break;
  }
}
static inline uint16_t get_rp_z(const z80_t *z, int rp, int pfx) {
  switch (rp) {
    case 0: return get_bc(z);
    case 1: return get_de(z);
    case 2: return (pfx == 1) ? z->ix : (pfx == 2) ? z->iy : get_hl(z);
    default: return z->sp;
  }
}
static inline void set_rp_z(z80_t *z, int rp, int pfx, uint16_t v) {
  switch (rp) {
    case 0: set_bc(z, v); break;
    case 1: set_de(z, v); break;
    case 2: if (pfx == 1) z->ix = v; else if (pfx == 2) z->iy = v; else set_hl(z, v); break;
    default: z->sp = v; break;
  }
}

void z80_reset(z80_t *z, uint8_t *mem, z80_in_fn in_cb, z80_out_fn out_cb, void *user) {
  init_z80_tabs();
  memset(z, 0, sizeof(*z));
  z->mem = mem;
  z->in_cb = in_cb;
  z->out_cb = out_cb;
  z->user = user;
  z->sp = 0xFFFF;
}

void z80_irq(z80_t *z, uint8_t data_bus) {
  if (!z->iff1 || z->ei_delay) return;
  if (z->halted) { z->halted = 0; z->pc++; }
  z->iff1 = z->iff2 = 0;
  z->r = (uint8_t)((z->r & 0x80u) | ((z->r + 1u) & 0x7Fu));
  if (z->im == 2) {
    push16(z, z->pc);
    uint16_t vec = (uint16_t)(((uint16_t)z->i << 8) | data_bus);
    z->pc = rm16(z, vec);
    z->tstates += 19;
  } else {
    push16(z, z->pc);
    z->pc = 0x0038u;
    z->tstates += 13;
  }
}

// Cold helpers (noinline so the hot 256-case loop stays compact and register-allocated)
__attribute__((noinline))
static int exec_cb_cold(z80_t *z) {
  uint8_t cb = fetch(z);
  int reg = cb & 7;
  uint16_t hl = get_hl(z);
  uint8_t v = get_r8_z(z, reg, 0, hl);
  uint8_t r = cb_op(z, cb, v);
  if ((cb & 0xC0u) != 0x40u) {
    set_r8_z(z, reg, 0, hl, r);
    return (reg == 6) ? 15 : 8;
  }
  return (reg == 6) ? 12 : 8;
}

__attribute__((noinline))
static int exec_ed_cold(z80_t *z, uint8_t op) {
  switch (op) {
    case 0x40: case 0x48: case 0x50: case 0x58: case 0x60: case 0x68: case 0x70: case 0x78: {
      uint8_t v = io_in_z(z, get_bc(z));
      int r = (op >> 3) & 7;
      if (r != 6) set_r8_z(z, r, 0, 0, v);
      z->f = (uint8_t)((z->f & F_C) | szp_tab[v]);
      return 12;
    }
    case 0x41: case 0x49: case 0x51: case 0x59: case 0x61: case 0x69: case 0x71: case 0x79: {
      int r = (op >> 3) & 7;
      uint8_t v = (r == 6) ? 0 : get_r8_z(z, r, 0, 0);
      io_out_z(z, get_bc(z), v);
      return 12;
    }
    case 0x42: case 0x52: case 0x62: case 0x72: sbc_hl_z(z, get_rp_z(z, (op >> 4) & 3, 0)); return 15;
    case 0x4A: case 0x5A: case 0x6A: case 0x7A: adc_hl_z(z, get_rp_z(z, (op >> 4) & 3, 0)); return 15;
    case 0x43: case 0x53: case 0x63: case 0x73: { uint16_t a = fetch16(z); wm16(z, a, get_rp_z(z, (op >> 4) & 3, 0)); return 20; }
    case 0x4B: case 0x5B: case 0x6B: case 0x7B: { uint16_t a = fetch16(z); set_rp_z(z, (op >> 4) & 3, 0, rm16(z, a)); return 20; }
    case 0x44: case 0x4C: case 0x54: case 0x5C: case 0x64: case 0x6C: case 0x74: case 0x7C: {
      uint8_t a = z->a; z->a = 0; sub8_z(z, a, 0, 1); return 8;
    }
    case 0x45: case 0x4D: case 0x55: case 0x5D: case 0x65: case 0x6D: case 0x75: case 0x7D:
      z->iff1 = z->iff2; z->pc = pop16(z); return 14;
    case 0x46: case 0x4E: case 0x66: case 0x6E: z->im = 0; return 8;
    case 0x56: case 0x76: z->im = 1; return 8;
    case 0x5E: case 0x7E: z->im = 2; return 8;
    case 0x47: z->i = z->a; return 9;
    case 0x4F: z->r = z->a; return 9;
    case 0x57: z->a = z->i; z->f = (uint8_t)((z->f & F_C) | sz_tab[z->a] | (z->iff2 ? F_PV : 0)); return 9;
    case 0x5F: z->a = (uint8_t)((z->r & 0x80u) | ((z->tstates >> 2) & 0x7Fu));
               z->f = (uint8_t)((z->f & F_C) | sz_tab[z->a] | (z->iff2 ? F_PV : 0)); return 9;
    case 0x67: {
      uint16_t hl = get_hl(z); uint8_t m = rm(z, hl), a = z->a;
      wm(z, hl, (uint8_t)((m >> 4) | (a << 4)));
      z->a = (uint8_t)((a & 0xF0u) | (m & 0x0Fu));
      z->f = (uint8_t)((z->f & F_C) | szp_tab[z->a]);
      return 18;
    }
    case 0x6F: {
      uint16_t hl = get_hl(z); uint8_t m = rm(z, hl), a = z->a;
      wm(z, hl, (uint8_t)((m << 4) | (a & 0x0Fu)));
      z->a = (uint8_t)((a & 0xF0u) | (m >> 4));
      z->f = (uint8_t)((z->f & F_C) | szp_tab[z->a]);
      return 18;
    }
    case 0xA0: case 0xA8: case 0xB0: case 0xB8: {
      int dir = (op & 8) ? -1 : 1;
      uint16_t hl = get_hl(z), de = get_de(z), bc = get_bc(z);
      uint8_t v = rm(z, hl); wm(z, de, v);
      set_hl(z, (uint16_t)(hl + dir)); set_de(z, (uint16_t)(de + dir)); bc--; set_bc(z, bc);
      uint8_t n = (uint8_t)(v + z->a);
      z->f = (uint8_t)((z->f & (F_S | F_Z | F_C)) | (bc ? F_PV : 0) | (n & F_3) | ((n & 2) ? F_5 : 0));
      if ((op & 0x10u) && bc) { z->pc -= 2; return 21; }
      return 16;
    }
    case 0xA1: case 0xA9: case 0xB1: case 0xB9: {
      int dir = (op & 8) ? -1 : 1;
      uint16_t hl = get_hl(z), bc = get_bc(z);
      uint8_t v = rm(z, hl);
      uint8_t res = (uint8_t)(z->a - v);
      uint8_t h = (uint8_t)(((z->a ^ v ^ res) & 0x10u));
      set_hl(z, (uint16_t)(hl + dir)); bc--; set_bc(z, bc);
      z->f = (uint8_t)((z->f & F_C) | F_N | h | (res & F_S) | (res == 0 ? F_Z : 0) | (bc ? F_PV : 0));
      if ((op & 0x10u) && bc && res != 0) { z->pc -= 2; return 21; }
      return 16;
    }
    case 0xA2: case 0xAA: case 0xB2: case 0xBA: {
      int dir = (op & 8) ? -1 : 1;
      uint16_t hl = get_hl(z);
      uint8_t v = io_in_z(z, get_bc(z));
      wm(z, hl, v);
      set_hl(z, (uint16_t)(hl + dir));
      z->b--;
      z->f = (uint8_t)((z->f & F_C) | F_N | (z->b == 0 ? F_Z : 0) | (z->b & F_S));
      if ((op & 0x10u) && z->b) { z->pc -= 2; return 21; }
      return 16;
    }
    case 0xA3: case 0xAB: case 0xB3: case 0xBB: {
      int dir = (op & 8) ? -1 : 1;
      uint16_t hl = get_hl(z);
      uint8_t v = rm(z, hl);
      z->b--;
      io_out_z(z, get_bc(z), v);
      set_hl(z, (uint16_t)(hl + dir));
      z->f = (uint8_t)((z->f & F_C) | F_N | (z->b == 0 ? F_Z : 0) | (z->b & F_S));
      if ((op & 0x10u) && z->b) { z->pc -= 2; return 21; }
      return 16;
    }
    default: return 8;
  }
}

__attribute__((noinline))
static int exec_ixy_cold(z80_t *z, int pfx) {
  int cyc = 4;
  uint8_t op;
  for (;;) {
    op = fetch(z);
    if (op == 0xDDu) { pfx = 1; cyc += 4; }
    else if (op == 0xFDu) { pfx = 2; cyc += 4; }
    else break;
  }
  if (op == 0xEDu) return cyc + exec_ed_cold(z, fetch(z));
  if (op == 0xCBu) {
    int8_t disp = (int8_t)fetch(z);
    uint8_t cb = fetch(z);
    uint16_t ea = (uint16_t)(((pfx == 1) ? z->ix : z->iy) + disp);
    uint8_t v = rm(z, ea);
    uint8_t r = cb_op(z, cb, v);
    if ((cb & 0xC0u) != 0x40u) {
      wm(z, ea, r);
      int reg = cb & 7;
      if (reg != 6) set_r8_z(z, reg, 0, 0, r);
      return cyc + 19;
    }
    return cyc + 16;
  }
  uint16_t hl_ea = (pfx == 1) ? z->ix : z->iy;
  if ((op & 0xC0u) == 0x40u) {
    if (op == 0x76u) { z->halted = 1; z->pc--; return cyc + 4; }
    int d = (op >> 3) & 7, s = op & 7;
    int dp = (d == 6 || s == 6) ? 0 : pfx;
    if (d == 6 || s == 6) { hl_ea = (uint16_t)(hl_ea + (int8_t)fetch(z)); cyc += 15; }
    else cyc += 4;
    set_r8_z(z, d, dp, hl_ea, get_r8_z(z, s, dp, hl_ea));
    return cyc;
  }
  if ((op & 0xC0u) == 0x80u) {
    int s = op & 7;
    if (s == 6) { hl_ea = (uint16_t)(hl_ea + (int8_t)fetch(z)); cyc += 15; }
    else cyc += 4;
    alu8_z(z, (op >> 3) & 7, get_r8_z(z, s, pfx, hl_ea));
    return cyc;
  }
  switch (op) {
    case 0x09: case 0x19: case 0x29: case 0x39: {
      uint16_t dst = get_rp_z(z, 2, pfx), src = get_rp_z(z, (op >> 4) & 3, pfx);
      set_rp_z(z, 2, pfx, add16_z(z, dst, src)); return cyc + 11;
    }
    case 0x21: set_rp_z(z, 2, pfx, fetch16(z)); return cyc + 10;
    case 0x22: wm16(z, fetch16(z), get_rp_z(z, 2, pfx)); return cyc + 16;
    case 0x23: set_rp_z(z, 2, pfx, (uint16_t)(get_rp_z(z, 2, pfx) + 1)); return cyc + 6;
    case 0x24: set_r8_z(z, 4, pfx, 0, inc8_z(z, get_r8_z(z, 4, pfx, 0))); return cyc + 4;
    case 0x25: set_r8_z(z, 4, pfx, 0, dec8_z(z, get_r8_z(z, 4, pfx, 0))); return cyc + 4;
    case 0x26: set_r8_z(z, 4, pfx, 0, fetch(z)); return cyc + 7;
    case 0x2A: set_rp_z(z, 2, pfx, rm16(z, fetch16(z))); return cyc + 16;
    case 0x2B: set_rp_z(z, 2, pfx, (uint16_t)(get_rp_z(z, 2, pfx) - 1)); return cyc + 6;
    case 0x2C: set_r8_z(z, 5, pfx, 0, inc8_z(z, get_r8_z(z, 5, pfx, 0))); return cyc + 4;
    case 0x2D: set_r8_z(z, 5, pfx, 0, dec8_z(z, get_r8_z(z, 5, pfx, 0))); return cyc + 4;
    case 0x2E: set_r8_z(z, 5, pfx, 0, fetch(z)); return cyc + 7;
    case 0x34: { hl_ea = (uint16_t)(hl_ea + (int8_t)fetch(z)); wm(z, hl_ea, inc8_z(z, rm(z, hl_ea))); return cyc + 19; }
    case 0x35: { hl_ea = (uint16_t)(hl_ea + (int8_t)fetch(z)); wm(z, hl_ea, dec8_z(z, rm(z, hl_ea))); return cyc + 19; }
    case 0x36: { hl_ea = (uint16_t)(hl_ea + (int8_t)fetch(z)); uint8_t imm = fetch(z); wm(z, hl_ea, imm); return cyc + 15; }
    case 0xE1: set_rp_z(z, 2, pfx, pop16(z)); return cyc + 10;
    case 0xE3: { uint16_t v = rm16(z, z->sp); wm16(z, z->sp, get_rp_z(z, 2, pfx)); set_rp_z(z, 2, pfx, v); return cyc + 19; }
    case 0xE5: push16(z, get_rp_z(z, 2, pfx)); return cyc + 11;
    case 0xE9: z->pc = get_rp_z(z, 2, pfx); return cyc + 4;
    case 0xF9: z->sp = get_rp_z(z, 2, pfx); return cyc + 6;
    default: z->pc--; return cyc; // unused DD/FD prefix: re-execute op unprefixed
  }
}

__attribute__((noinline))
static uint8_t io_in_cold(z80_t *z, uint16_t port) {
  return z->in_cb ? z->in_cb(z, port) : 0xFFu;
}
__attribute__((noinline))
static void io_out_cold(z80_t *z, uint16_t port, uint8_t val) {
  if (z->out_cb) z->out_cb(z, port, val);
}

// Local-register macros for the ultra-fast hot loop
#define RD16(addr)     ((uint32_t)mem[(addr) & 0xFFFFu] | ((uint32_t)mem[((addr) + 1u) & 0xFFFFu] << 8))
#define WR16(addr, v)  do { uint32_t _a = (addr), _v = (v); mem[_a & 0xFFFFu] = (uint8_t)_v; mem[(_a + 1u) & 0xFFFFu] = (uint8_t)(_v >> 8); } while (0)
#define FETCH8(dst)    do { dst = mem[pc]; pc = (pc + 1u) & 0xFFFFu; } while (0)
#define FETCH16(dst)   do { uint32_t _lo = mem[pc]; pc = (pc + 1u) & 0xFFFFu; uint32_t _hi = mem[pc]; pc = (pc + 1u) & 0xFFFFu; dst = _lo | (_hi << 8); } while (0)
#define PUSH16(v)      do { sp = (sp - 2u) & 0xFFFFu; WR16(sp, (v)); } while (0)
#define POP16(dst)     do { dst = RD16(sp); sp = (sp + 2u) & 0xFFFFu; } while (0)

#define INC8(reg)      do { reg = (reg + 1u) & 0xFFu; f = (f & 1u) | inc_tab[reg]; } while (0)
#define DEC8(reg)      do { reg = (reg - 1u) & 0xFFu; f = (f & 1u) | dec_tab[reg]; } while (0)
#define ADD8(val, cy)  do { uint32_t _v = (val), _res = a + _v + (cy), _r = _res & 0xFFu, _xab = a ^ _v, _xar = a ^ _res; \
                            f = sz_tab[_r] | ((_res >> 8) & 1u) | ((_xab ^ _res) & 0x10u) | (((~_xab & _xar) >> 5) & 0x04u); a = _r; } while (0)
#define SUB8(val, cy)  do { uint32_t _v = (val), _res = a - _v - (cy), _r = _res & 0xFFu, _xab = a ^ _v, _xar = a ^ _res; \
                            f = sz_tab[_r] | 0x02u | ((_res >> 8) & 1u) | ((_xab ^ _res) & 0x10u) | (((_xab & _xar) >> 5) & 0x04u); a = _r; } while (0)
#define CP8(val)       do { uint32_t _v = (val), _res = a - _v, _r = _res & 0xFFu, _xab = a ^ _v, _xar = a ^ _res; \
                            f = sz_tab[_r] | 0x02u | ((_res >> 8) & 1u) | ((_xab ^ _res) & 0x10u) | (((_xab & _xar) >> 5) & 0x04u); } while (0)
#define ADD_HL(val)    do { uint32_t _hl = (h << 8) | l, _v = (val), _res = _hl + _v; \
                            f = (f & 0xC4u) | ((_res >> 16) & 1u) | (((_hl ^ _v ^ _res) >> 8) & 0x10u) | ((_res >> 8) & 0x28u); \
                            h = (_res >> 8) & 0xFFu; l = _res & 0xFFu; } while (0)

#define SAVE_REGS() do { \
  z->a = (uint8_t)a; z->f = (uint8_t)f; z->b = (uint8_t)b; z->c = (uint8_t)c; \
  z->d = (uint8_t)d; z->e = (uint8_t)e; z->h = (uint8_t)h; z->l = (uint8_t)l; \
  z->pc = (uint16_t)pc; z->sp = (uint16_t)sp; z->tstates = ts; \
} while (0)

#define LOAD_REGS() do { \
  a = z->a; f = z->f; b = z->b; c = z->c; \
  d = z->d; e = z->e; h = z->h; l = z->l; \
  pc = z->pc; sp = z->sp; ts = z->tstates; \
} while (0)

#define EMIT_OUT(port_expr, val_expr) do { \
  uint32_t _p = (port_expr), _v = (val_expr); \
  if (z->ev_buf && z->ev_cnt < z->ev_cap) { \
    z->ev_buf[z->ev_cnt].t  = ts; \
    z->ev_buf[z->ev_cnt].pv = (_p << 8) | _v; \
    z->ev_cnt++; \
  } else { \
    SAVE_REGS(); io_out_cold(z, (uint16_t)_p, (uint8_t)_v); LOAD_REGS(); \
  } \
} while (0)

__attribute__((noinline))
void z80_run_until(z80_t *z, int32_t target_t) {
  if (z->halted) { z->tstates = target_t; return; }
  if (z->ei_delay) z->ei_delay = 0;

  uint8_t * const mem = z->mem;
  uint32_t a = z->a, f = z->f, b = z->b, c = z->c;
  uint32_t d = z->d, e = z->e, h = z->h, l = z->l;
  uint32_t pc = z->pc, sp = z->sp;
  int32_t  ts = z->tstates;

  while (ts < target_t) {
    uint32_t op = mem[pc];
    pc = (pc + 1u) & 0xFFFFu;

    switch (op) {
      case 0x00: ts += 4; break; // NOP
      case 0x01: { uint32_t v; FETCH16(v); b = v >> 8; c = v & 0xFFu; ts += 10; break; }
      case 0x02: mem[(b << 8) | c] = (uint8_t)a; ts += 7; break;
      case 0x03: if (++c == 256u) { c = 0; b = (b + 1u) & 0xFFu; } ts += 6; break;
      case 0x04: INC8(b); ts += 4; break;
      case 0x05: DEC8(b); ts += 4; break;
      case 0x06: FETCH8(b); ts += 7; break;
      case 0x07: { uint32_t cy = a >> 7; a = ((a << 1) | cy) & 0xFFu; f = (f & 0xC4u) | (a & 0x28u) | cy; ts += 4; break; }
      case 0x08: { uint32_t ta = a, tf = f; a = z->a2; f = z->f2; z->a2 = (uint8_t)ta; z->f2 = (uint8_t)tf; ts += 4; break; }
      case 0x09: ADD_HL((b << 8) | c); ts += 11; break;
      case 0x0A: a = mem[(b << 8) | c]; ts += 7; break;
      case 0x0B: if (c == 0) { c = 255u; b = (b - 1u) & 0xFFu; } else c--; ts += 6; break;
      case 0x0C: INC8(c); ts += 4; break;
      case 0x0D: DEC8(c); ts += 4; break;
      case 0x0E: FETCH8(c); ts += 7; break;
      case 0x0F: { uint32_t cy = a & 1u; a = (a >> 1) | (cy << 7); f = (f & 0xC4u) | (a & 0x28u) | cy; ts += 4; break; }

      case 0x10: { uint32_t _d; FETCH8(_d); b = (b - 1u) & 0xFFu; if (b) { pc = (pc + (int8_t)_d) & 0xFFFFu; ts += 13; } else ts += 8; break; }
      case 0x11: { uint32_t v; FETCH16(v); d = v >> 8; e = v & 0xFFu; ts += 10; break; }
      case 0x12: mem[(d << 8) | e] = (uint8_t)a; ts += 7; break;
      case 0x13: if (++e == 256u) { e = 0; d = (d + 1u) & 0xFFu; } ts += 6; break;
      case 0x14: INC8(d); ts += 4; break;
      case 0x15: DEC8(d); ts += 4; break;
      case 0x16: FETCH8(d); ts += 7; break;
      case 0x17: { uint32_t cy = a >> 7; a = ((a << 1) | (f & 1u)) & 0xFFu; f = (f & 0xC4u) | (a & 0x28u) | cy; ts += 4; break; }
      case 0x18: { uint32_t _d; FETCH8(_d); pc = (pc + (int8_t)_d) & 0xFFFFu; ts += 12; break; }
      case 0x19: ADD_HL((d << 8) | e); ts += 11; break;
      case 0x1A: a = mem[(d << 8) | e]; ts += 7; break;
      case 0x1B: if (e == 0) { e = 255u; d = (d - 1u) & 0xFFu; } else e--; ts += 6; break;
      case 0x1C: INC8(e); ts += 4; break;
      case 0x1D: DEC8(e); ts += 4; break;
      case 0x1E: FETCH8(e); ts += 7; break;
      case 0x1F: { uint32_t cy = a & 1u; a = (a >> 1) | ((f & 1u) << 7); f = (f & 0xC4u) | (a & 0x28u) | cy; ts += 4; break; }

      case 0x20: { uint32_t _d; FETCH8(_d); if (!(f & F_Z)) { pc = (pc + (int8_t)_d) & 0xFFFFu; ts += 12; } else ts += 7; break; }
      case 0x21: { uint32_t v; FETCH16(v); h = v >> 8; l = v & 0xFFu; ts += 10; break; }
      case 0x22: { uint32_t adr; FETCH16(adr); WR16(adr, (h << 8) | l); ts += 16; break; }
      case 0x23: if (++l == 256u) { l = 0; h = (h + 1u) & 0xFFu; } ts += 6; break;
      case 0x24: INC8(h); ts += 4; break;
      case 0x25: DEC8(h); ts += 4; break;
      case 0x26: FETCH8(h); ts += 7; break;
      case 0x27: { // DAA
        uint32_t corr = 0, cy = f & F_C;
        if ((f & F_H) || (a & 0x0Fu) > 9u) corr |= 0x06u;
        if (cy || a > 0x99u) { corr |= 0x60u; cy = F_C; }
        uint32_t r = ((f & F_N) ? (a - corr) : (a + corr)) & 0xFFu;
        f = szp_tab[r] | (f & F_N) | cy | ((a ^ r) & F_H);
        a = r; ts += 4; break;
      }
      case 0x28: { uint32_t _d; FETCH8(_d); if (f & F_Z) { pc = (pc + (int8_t)_d) & 0xFFFFu; ts += 12; } else ts += 7; break; }
      case 0x29: ADD_HL((h << 8) | l); ts += 11; break;
      case 0x2A: { uint32_t adr; FETCH16(adr); uint32_t v = RD16(adr); h = v >> 8; l = v & 0xFFu; ts += 16; break; }
      case 0x2B: if (l == 0) { l = 255u; h = (h - 1u) & 0xFFu; } else l--; ts += 6; break;
      case 0x2C: INC8(l); ts += 4; break;
      case 0x2D: DEC8(l); ts += 4; break;
      case 0x2E: FETCH8(l); ts += 7; break;
      case 0x2F: a = (~a) & 0xFFu; f = (f & 0xC5u) | 0x12u | (a & 0x28u); ts += 4; break;

      case 0x30: { uint32_t _d; FETCH8(_d); if (!(f & F_C)) { pc = (pc + (int8_t)_d) & 0xFFFFu; ts += 12; } else ts += 7; break; }
      case 0x31: { FETCH16(sp); ts += 10; break; }
      case 0x32: { uint32_t adr; FETCH16(adr); mem[adr] = (uint8_t)a; ts += 13; break; }
      case 0x33: sp = (sp + 1u) & 0xFFFFu; ts += 6; break;
      case 0x34: { uint32_t ea = (h << 8) | l; uint32_t v = (mem[ea] + 1u) & 0xFFu; mem[ea] = (uint8_t)v; f = (f & 1u) | inc_tab[v]; ts += 11; break; }
      case 0x35: { uint32_t ea = (h << 8) | l; uint32_t v = (mem[ea] - 1u) & 0xFFu; mem[ea] = (uint8_t)v; f = (f & 1u) | dec_tab[v]; ts += 11; break; }
      case 0x36: { uint32_t _v; FETCH8(_v); mem[(h << 8) | l] = (uint8_t)_v; ts += 10; break; }
      case 0x37: f = (f & 0xC4u) | F_C | (a & 0x28u); ts += 4; break;
      case 0x38: { uint32_t _d; FETCH8(_d); if (f & F_C) { pc = (pc + (int8_t)_d) & 0xFFFFu; ts += 12; } else ts += 7; break; }
      case 0x39: ADD_HL(sp); ts += 11; break;
      case 0x3A: { uint32_t adr; FETCH16(adr); a = mem[adr]; ts += 13; break; }
      case 0x3B: sp = (sp - 1u) & 0xFFFFu; ts += 6; break;
      case 0x3C: INC8(a); ts += 4; break;
      case 0x3D: DEC8(a); ts += 4; break;
      case 0x3E: FETCH8(a); ts += 7; break;
      case 0x3F: f = (f & 0xC4u) | ((f & F_C) ? F_H : F_C) | (a & 0x28u); ts += 4; break;

      // 0x40..0x7F: LD r, r' and HALT
      case 0x40: ts += 4; break;
      case 0x41: b = c; ts += 4; break;
      case 0x42: b = d; ts += 4; break;
      case 0x43: b = e; ts += 4; break;
      case 0x44: b = h; ts += 4; break;
      case 0x45: b = l; ts += 4; break;
      case 0x46: b = mem[(h << 8) | l]; ts += 7; break;
      case 0x47: b = a; ts += 4; break;
      case 0x48: c = b; ts += 4; break;
      case 0x49: ts += 4; break;
      case 0x4A: c = d; ts += 4; break;
      case 0x4B: c = e; ts += 4; break;
      case 0x4C: c = h; ts += 4; break;
      case 0x4D: c = l; ts += 4; break;
      case 0x4E: c = mem[(h << 8) | l]; ts += 7; break;
      case 0x4F: c = a; ts += 4; break;

      case 0x50: d = b; ts += 4; break;
      case 0x51: d = c; ts += 4; break;
      case 0x52: ts += 4; break;
      case 0x53: d = e; ts += 4; break;
      case 0x54: d = h; ts += 4; break;
      case 0x55: d = l; ts += 4; break;
      case 0x56: d = mem[(h << 8) | l]; ts += 7; break;
      case 0x57: d = a; ts += 4; break;
      case 0x58: e = b; ts += 4; break;
      case 0x59: e = c; ts += 4; break;
      case 0x5A: e = d; ts += 4; break;
      case 0x5B: ts += 4; break;
      case 0x5C: e = h; ts += 4; break;
      case 0x5D: e = l; ts += 4; break;
      case 0x5E: e = mem[(h << 8) | l]; ts += 7; break;
      case 0x5F: e = a; ts += 4; break;

      case 0x60: h = b; ts += 4; break;
      case 0x61: h = c; ts += 4; break;
      case 0x62: h = d; ts += 4; break;
      case 0x63: h = e; ts += 4; break;
      case 0x64: ts += 4; break;
      case 0x65: h = l; ts += 4; break;
      case 0x66: h = mem[(h << 8) | l]; ts += 7; break;
      case 0x67: h = a; ts += 4; break;
      case 0x68: l = b; ts += 4; break;
      case 0x69: l = c; ts += 4; break;
      case 0x6A: l = d; ts += 4; break;
      case 0x6B: l = e; ts += 4; break;
      case 0x6C: l = h; ts += 4; break;
      case 0x6D: ts += 4; break;
      case 0x6E: l = mem[(h << 8) | l]; ts += 7; break;
      case 0x6F: l = a; ts += 4; break;

      case 0x70: mem[(h << 8) | l] = (uint8_t)b; ts += 7; break;
      case 0x71: mem[(h << 8) | l] = (uint8_t)c; ts += 7; break;
      case 0x72: mem[(h << 8) | l] = (uint8_t)d; ts += 7; break;
      case 0x73: mem[(h << 8) | l] = (uint8_t)e; ts += 7; break;
      case 0x74: mem[(h << 8) | l] = (uint8_t)h; ts += 7; break;
      case 0x75: mem[(h << 8) | l] = (uint8_t)l; ts += 7; break;
      case 0x76: z->halted = 1; pc = (pc - 1u) & 0xFFFFu; ts = target_t; goto done; // HALT
      case 0x77: mem[(h << 8) | l] = (uint8_t)a; ts += 7; break;
      case 0x78: a = b; ts += 4; break;
      case 0x79: a = c; ts += 4; break;
      case 0x7A: a = d; ts += 4; break;
      case 0x7B: a = e; ts += 4; break;
      case 0x7C: a = h; ts += 4; break;
      case 0x7D: a = l; ts += 4; break;
      case 0x7E: a = mem[(h << 8) | l]; ts += 7; break;
      case 0x7F: ts += 4; break;

      // 0x80..0xBF: ALU A, r
      case 0x80: ADD8(b, 0); ts += 4; break;
      case 0x81: ADD8(c, 0); ts += 4; break;
      case 0x82: ADD8(d, 0); ts += 4; break;
      case 0x83: ADD8(e, 0); ts += 4; break;
      case 0x84: ADD8(h, 0); ts += 4; break;
      case 0x85: ADD8(l, 0); ts += 4; break;
      case 0x86: ADD8(mem[(h << 8) | l], 0); ts += 7; break;
      case 0x87: ADD8(a, 0); ts += 4; break;
      case 0x88: ADD8(b, f & 1u); ts += 4; break;
      case 0x89: ADD8(c, f & 1u); ts += 4; break;
      case 0x8A: ADD8(d, f & 1u); ts += 4; break;
      case 0x8B: ADD8(e, f & 1u); ts += 4; break;
      case 0x8C: ADD8(h, f & 1u); ts += 4; break;
      case 0x8D: ADD8(l, f & 1u); ts += 4; break;
      case 0x8E: ADD8(mem[(h << 8) | l], f & 1u); ts += 7; break;
      case 0x8F: ADD8(a, f & 1u); ts += 4; break;

      case 0x90: SUB8(b, 0); ts += 4; break;
      case 0x91: SUB8(c, 0); ts += 4; break;
      case 0x92: SUB8(d, 0); ts += 4; break;
      case 0x93: SUB8(e, 0); ts += 4; break;
      case 0x94: SUB8(h, 0); ts += 4; break;
      case 0x95: SUB8(l, 0); ts += 4; break;
      case 0x96: SUB8(mem[(h << 8) | l], 0); ts += 7; break;
      case 0x97: SUB8(a, 0); ts += 4; break;
      case 0x98: SUB8(b, f & 1u); ts += 4; break;
      case 0x99: SUB8(c, f & 1u); ts += 4; break;
      case 0x9A: SUB8(d, f & 1u); ts += 4; break;
      case 0x9B: SUB8(e, f & 1u); ts += 4; break;
      case 0x9C: SUB8(h, f & 1u); ts += 4; break;
      case 0x9D: SUB8(l, f & 1u); ts += 4; break;
      case 0x9E: SUB8(mem[(h << 8) | l], f & 1u); ts += 7; break;
      case 0x9F: SUB8(a, f & 1u); ts += 4; break;

      case 0xA0: a &= b; f = szp_tab[a] | F_H; ts += 4; break;
      case 0xA1: a &= c; f = szp_tab[a] | F_H; ts += 4; break;
      case 0xA2: a &= d; f = szp_tab[a] | F_H; ts += 4; break;
      case 0xA3: a &= e; f = szp_tab[a] | F_H; ts += 4; break;
      case 0xA4: a &= h; f = szp_tab[a] | F_H; ts += 4; break;
      case 0xA5: a &= l; f = szp_tab[a] | F_H; ts += 4; break;
      case 0xA6: a &= mem[(h << 8) | l]; f = szp_tab[a] | F_H; ts += 7; break;
      case 0xA7: f = szp_tab[a] | F_H; ts += 4; break;
      case 0xA8: a ^= b; f = szp_tab[a]; ts += 4; break;
      case 0xA9: a ^= c; f = szp_tab[a]; ts += 4; break;
      case 0xAA: a ^= d; f = szp_tab[a]; ts += 4; break;
      case 0xAB: a ^= e; f = szp_tab[a]; ts += 4; break;
      case 0xAC: a ^= h; f = szp_tab[a]; ts += 4; break;
      case 0xAD: a ^= l; f = szp_tab[a]; ts += 4; break;
      case 0xAE: a ^= mem[(h << 8) | l]; f = szp_tab[a]; ts += 7; break;
      case 0xAF: a = 0; f = 0x44u; ts += 4; break; // XOR A (Z|PV)

      case 0xB0: a |= b; f = szp_tab[a]; ts += 4; break;
      case 0xB1: a |= c; f = szp_tab[a]; ts += 4; break;
      case 0xB2: a |= d; f = szp_tab[a]; ts += 4; break;
      case 0xB3: a |= e; f = szp_tab[a]; ts += 4; break;
      case 0xB4: a |= h; f = szp_tab[a]; ts += 4; break;
      case 0xB5: a |= l; f = szp_tab[a]; ts += 4; break;
      case 0xB6: a |= mem[(h << 8) | l]; f = szp_tab[a]; ts += 7; break;
      case 0xB7: f = szp_tab[a]; ts += 4; break;
      case 0xB8: CP8(b); ts += 4; break;
      case 0xB9: CP8(c); ts += 4; break;
      case 0xBA: CP8(d); ts += 4; break;
      case 0xBB: CP8(e); ts += 4; break;
      case 0xBC: CP8(h); ts += 4; break;
      case 0xBD: CP8(l); ts += 4; break;
      case 0xBE: CP8(mem[(h << 8) | l]); ts += 7; break;
      case 0xBF: CP8(a); ts += 4; break;

      // 0xC0..0xFF
      case 0xC0: if (!(f & F_Z))  { POP16(pc); ts += 11; } else ts += 5; break;
      case 0xC1: { uint32_t v; POP16(v); b = v >> 8; c = v & 0xFFu; ts += 10; break; }
      case 0xC2: { uint32_t adr; FETCH16(adr); if (!(f & F_Z))  pc = adr; ts += 10; break; }
      case 0xC3: { FETCH16(pc); ts += 10; break; }
      case 0xC4: { uint32_t adr; FETCH16(adr); if (!(f & F_Z))  { PUSH16(pc); pc = adr; ts += 17; } else ts += 10; break; }
      case 0xC5: PUSH16((b << 8) | c); ts += 11; break;
      case 0xC6: { uint32_t v; FETCH8(v); ADD8(v, 0); ts += 7; break; }
      case 0xC7: PUSH16(pc); pc = 0x00u; ts += 11; break;
      case 0xC8: if (f & F_Z)     { POP16(pc); ts += 11; } else ts += 5; break;
      case 0xC9: POP16(pc); ts += 10; break;
      case 0xCA: { uint32_t adr; FETCH16(adr); if (f & F_Z)     pc = adr; ts += 10; break; }
      case 0xCB: SAVE_REGS(); z->tstates += exec_cb_cold(z); LOAD_REGS(); break;
      case 0xCC: { uint32_t adr; FETCH16(adr); if (f & F_Z)     { PUSH16(pc); pc = adr; ts += 17; } else ts += 10; break; }
      case 0xCD: { uint32_t adr; FETCH16(adr); PUSH16(pc); pc = adr; ts += 17; break; }
      case 0xCE: { uint32_t v; FETCH8(v); ADD8(v, f & 1u); ts += 7; break; }
      case 0xCF: PUSH16(pc); pc = 0x08u; ts += 11; break;

      case 0xD0: if (!(f & F_C))  { POP16(pc); ts += 11; } else ts += 5; break;
      case 0xD1: { uint32_t v; POP16(v); d = v >> 8; e = v & 0xFFu; ts += 10; break; }
      case 0xD2: { uint32_t adr; FETCH16(adr); if (!(f & F_C))  pc = adr; ts += 10; break; }
      case 0xD3: { uint32_t p; FETCH8(p); EMIT_OUT((a << 8) | p, a); ts += 11; break; } // OUT (n), A (INLINE!)
      case 0xD4: { uint32_t adr; FETCH16(adr); if (!(f & F_C))  { PUSH16(pc); pc = adr; ts += 17; } else ts += 10; break; }
      case 0xD5: PUSH16((d << 8) | e); ts += 11; break;
      case 0xD6: { uint32_t v; FETCH8(v); SUB8(v, 0); ts += 7; break; }
      case 0xD7: PUSH16(pc); pc = 0x10u; ts += 11; break;
      case 0xD8: if (f & F_C)     { POP16(pc); ts += 11; } else ts += 5; break;
      case 0xD9: { // EXX
        uint32_t tb = b, tc = c, td = d, te = e, th = h, tl = l;
        b = z->b2; c = z->c2; d = z->d2; e = z->e2; h = z->h2; l = z->l2;
        z->b2 = (uint8_t)tb; z->c2 = (uint8_t)tc; z->d2 = (uint8_t)td;
        z->e2 = (uint8_t)te; z->h2 = (uint8_t)th; z->l2 = (uint8_t)tl;
        ts += 4; break;
      }
      case 0xDA: { uint32_t adr; FETCH16(adr); if (f & F_C)     pc = adr; ts += 10; break; }
      case 0xDB: { uint32_t p; FETCH8(p); SAVE_REGS(); a = io_in_cold(z, (uint16_t)((a << 8) | p)); ts += 11; break; }
      case 0xDC: { uint32_t adr; FETCH16(adr); if (f & F_C)     { PUSH16(pc); pc = adr; ts += 17; } else ts += 10; break; }
      case 0xDD: SAVE_REGS(); z->tstates += exec_ixy_cold(z, 1); LOAD_REGS(); if (z->halted) { ts = target_t; goto done; } break;
      case 0xDE: { uint32_t v; FETCH8(v); SUB8(v, f & 1u); ts += 7; break; }
      case 0xDF: PUSH16(pc); pc = 0x18u; ts += 11; break;

      case 0xE0: if (!(f & F_PV)) { POP16(pc); ts += 11; } else ts += 5; break;
      case 0xE1: { uint32_t v; POP16(v); h = v >> 8; l = v & 0xFFu; ts += 10; break; }
      case 0xE2: { uint32_t adr; FETCH16(adr); if (!(f & F_PV)) pc = adr; ts += 10; break; }
      case 0xE3: { uint32_t v = RD16(sp); WR16(sp, (h << 8) | l); h = v >> 8; l = v & 0xFFu; ts += 19; break; }
      case 0xE4: { uint32_t adr; FETCH16(adr); if (!(f & F_PV)) { PUSH16(pc); pc = adr; ts += 17; } else ts += 10; break; }
      case 0xE5: PUSH16((h << 8) | l); ts += 11; break;
      case 0xE6: { uint32_t v; FETCH8(v); a &= v; f = szp_tab[a] | F_H; ts += 7; break; }
      case 0xE7: PUSH16(pc); pc = 0x20u; ts += 11; break;
      case 0xE8: if (f & F_PV)    { POP16(pc); ts += 11; } else ts += 5; break;
      case 0xE9: pc = (h << 8) | l; ts += 4; break;
      case 0xEA: { uint32_t adr; FETCH16(adr); if (f & F_PV)    pc = adr; ts += 10; break; }
      case 0xEB: { uint32_t td = d, te = e; d = h; e = l; h = td; l = te; ts += 4; break; }
      case 0xEC: { uint32_t adr; FETCH16(adr); if (f & F_PV)    { PUSH16(pc); pc = adr; ts += 17; } else ts += 10; break; }
      case 0xED: {
        uint32_t eop; FETCH8(eop);
        // Fast inline OUT (C), r (0x41,0x49,0x51,0x59,0x61,0x69,0x71,0x79) — hot in AY/Beeper/DAC!
        if ((eop & 0xC7u) == 0x41u) {
          uint32_t rv;
          switch ((eop >> 3) & 7u) {
            case 0: rv = b; break; case 1: rv = c; break; case 2: rv = d; break; case 3: rv = e; break;
            case 4: rv = h; break; case 5: rv = l; break; case 6: rv = 0; break; default: rv = a; break;
          }
          EMIT_OUT((b << 8) | c, rv);
          ts += 12;
        } else {
          SAVE_REGS(); z->tstates += exec_ed_cold(z, (uint8_t)eop); LOAD_REGS();
        }
        break;
      }
      case 0xEE: { uint32_t v; FETCH8(v); a ^= v; f = szp_tab[a]; ts += 7; break; }
      case 0xEF: PUSH16(pc); pc = 0x28u; ts += 11; break;

      case 0xF0: if (!(f & F_S))  { POP16(pc); ts += 11; } else ts += 5; break;
      case 0xF1: { uint32_t v; POP16(v); a = v >> 8; f = v & 0xFFu; ts += 10; break; }
      case 0xF2: { uint32_t adr; FETCH16(adr); if (!(f & F_S))  pc = adr; ts += 10; break; }
      case 0xF3: z->iff1 = z->iff2 = 0; ts += 4; break;
      case 0xF4: { uint32_t adr; FETCH16(adr); if (!(f & F_S))  { PUSH16(pc); pc = adr; ts += 17; } else ts += 10; break; }
      case 0xF5: PUSH16((a << 8) | f); ts += 11; break;
      case 0xF6: { uint32_t v; FETCH8(v); a |= v; f = szp_tab[a]; ts += 7; break; }
      case 0xF7: PUSH16(pc); pc = 0x30u; ts += 11; break;
      case 0xF8: if (f & F_S)     { POP16(pc); ts += 11; } else ts += 5; break;
      case 0xF9: sp = (h << 8) | l; ts += 6; break;
      case 0xFA: { uint32_t adr; FETCH16(adr); if (f & F_S)     pc = adr; ts += 10; break; }
      case 0xFB: z->iff1 = z->iff2 = 1; ts += 4; if (ts >= target_t) z->ei_delay = 1; break;
      case 0xFC: { uint32_t adr; FETCH16(adr); if (f & F_S)     { PUSH16(pc); pc = adr; ts += 17; } else ts += 10; break; }
      case 0xFD: SAVE_REGS(); z->tstates += exec_ixy_cold(z, 2); LOAD_REGS(); if (z->halted) { ts = target_t; goto done; } break;
      case 0xFE: { uint32_t v; FETCH8(v); CP8(v); ts += 7; break; }
      case 0xFF: PUSH16(pc); pc = 0x38u; ts += 11; break;
    }
  }

done:
  SAVE_REGS();
}

int z80_step(z80_t *z) {
  int32_t t0 = z->tstates;
  z80_run_until(z, t0 + 1);
  return z->tstates - t0;
}
