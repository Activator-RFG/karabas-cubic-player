// Fast, cycle-counted Z80 CPU emulator for Project AY (.ay) and KSS (.kss) players.
// Designed for 75 MHz RV32IM: register-cached inner loop, 256-case flat jump table,
// branchless flag tables, and zero-call inline OUT event buffering.
#pragma once
#include <stdint.h>

typedef struct z80_s z80_t;

typedef uint8_t (*z80_in_fn)(z80_t *z, uint16_t port);
typedef void    (*z80_out_fn)(z80_t *z, uint16_t port, uint8_t val);

typedef struct {
  int32_t  t;       // exact T-state of OUT instruction
  uint32_t pv;      // (port << 8) | val
} z80_out_ev_t;

struct z80_s {
  uint8_t a, f, b, c, d, e, h, l;
  uint8_t a2, f2, b2, c2, d2, e2, h2, l2;
  uint16_t ix, iy, sp, pc;
  uint8_t i, r;
  uint8_t iff1, iff2, im, halted, ei_delay;
  int32_t tstates;
  uint8_t *mem;        // 64 KB address space
  z80_in_fn  in_cb;
  z80_out_fn out_cb;
  void *user;
  // Optional inline OUT event log (avoids indirect calls & register spills in hot loops)
  z80_out_ev_t *ev_buf;
  uint32_t      ev_cnt;
  uint32_t      ev_cap;
};

void z80_reset(z80_t *z, uint8_t *mem, z80_in_fn in_cb, z80_out_fn out_cb, void *user);
void z80_irq(z80_t *z, uint8_t data_bus);
int  z80_step(z80_t *z);
void z80_run_until(z80_t *z, int32_t target_t);
