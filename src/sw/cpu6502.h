// Fast, paged NMOS 6502 CPU emulator (151 official + common undocumented opcodes).
// Shared by NES (.nsf / .nsfe) and Atari 8-bit (.sap) players.
#pragma once
#include <stdint.h>

typedef struct cpu6502_s cpu6502_t;

typedef uint8_t (*c65_rd_fn)(cpu6502_t *c, uint16_t addr);
typedef void    (*c65_wr_fn)(cpu6502_t *c, uint16_t addr, uint8_t val);

struct cpu6502_s {
  uint8_t  a, x, y, s, p;
  uint16_t pc;
  uint8_t  halted;
  uint8_t  bcd_enable;     // 0 for NES 2A03, 1 for Atari 6502
  int32_t  cycles;
  uint16_t stop_pc;        // optional sentinel PC that halts execution (e.g., RTS return trap)
  // Fast 4 KB page tables (NULL entry falls back to io_rd / io_wr)
  const uint8_t *rd_page[16];
  uint8_t       *wr_page[16];
  c65_rd_fn      io_rd;
  c65_wr_fn      io_wr;
  void          *user;
};

void cpu6502_init(cpu6502_t *c, uint8_t bcd_enable, c65_rd_fn io_rd, c65_wr_fn io_wr, void *user);
void cpu6502_run(cpu6502_t *c, int32_t max_cycles);
void cpu6502_irq(cpu6502_t *c, uint16_t vector);
