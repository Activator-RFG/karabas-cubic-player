// Atari ST / STE (.sndh) Backend for Cubic Player (Karabas Edition):
//   - Pack-Ice 2.4 ("ICE!" / "Ice!") depacker + raw "SNDH" loader
//   - Full SNDH tag parser (TITL, COMM, ##nn subsongs, TC/TA/TB/TD/!V timer Hz, TIME)
//   - Compact Motorola 68000 CPU interpreter (all 12 EA modes, MOVEP, MOVEM, MUL/DIV,
//     shifts, bit ops, Bcc/DBcc/Scc, LINK/UNLK, RTS/RTE/RTR)
//   - YM2149F PSG (2.000 MHz @ $FF8800/$FF8802), MC68901 MFP ($FFFA00), STE 8-bit DMA ($FF8900)
//   - Fast SRAM execution when tune <= 48 KB (0 SDRAM latency!), 1 MB SDRAM fallback for large tunes.
#include <string.h>
#include <stdint.h>
#include "con_fpga.h"
#include "vgm_chips.h"

#define SNDH_RAM_MAX    (1024u * 1024u)
#define SNDH_SRAM_SZ    65536u
#define SNDH_LOAD_ADDR  0x002000u   // leaves 0x0820..0x1FFC (~6 KB) dedicated 0-wait-state SRAM stack!
#define SNDH_STACK_TOP  0x001FC0u
#define SNDH_RET_MAGIC  0x000004u
#define SNDH_INIT_INSNS 1000000
#define SNDH_PLAY_INSNS   60000

// ---- Pack-Ice 2.4 Depacker (bit-exact) ----
typedef struct {
  uint8_t *stop;
  uint8_t *out;
  const uint8_t *in;
  const uint8_t *in_min;
  uint32_t bits;
} ice_st_t;

static uint32_t sndh_be32(const uint8_t *p) {
  return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}

static int ice_bit(ice_st_t *s) {
  int b = (s->bits & 0x80u) != 0;
  s->bits = (s->bits << 1) & 0xFFu;
  if (s->bits == 0) {
    if (s->in <= s->in_min) return 0;
    s->bits = *--s->in;
    b = (s->bits & 0x80u) != 0;
    s->bits = ((s->bits << 1) & 0xFFu) | 1u;
  }
  return b;
}

static int ice_bits(ice_st_t *s, int n) {
  int v = 0;
  while (n--) v = (v << 1) | ice_bit(s);
  return v;
}

static int32_t ice_unpack(uint8_t *dst, uint32_t dst_cap, const uint8_t *src, uint32_t src_sz) {
  static const uint8_t dlen_bits[6] = { 1, 2, 2, 3, 8, 15 };
  static const uint16_t dlen_ones[6] = { 1, 3, 3, 7, 255, 32767 };
  static const uint16_t dlen_add[7]  = { 1, 2, 5, 8, 15, 270, 270 };
  static const uint8_t mlen_bits[5]  = { 0, 0, 1, 2, 10 };
  static const uint8_t mlen_add[5]   = { 2, 3, 4, 6, 10 };
  static const uint8_t off_bits[3]   = { 8, 5, 12 };
  static const int16_t off_add[3]    = { 31, -1, 287 };

  if (src_sz < 12u) return -1;
  uint32_t csz = sndh_be32(src + 4);
  uint32_t usz = sndh_be32(src + 8);
  if (!csz || !usz || csz > src_sz || usz > dst_cap) return -1;

  ice_st_t st;
  st.stop = dst;
  st.out  = dst + usz;
  st.in_min = src;
  st.in   = src + csz - 1u;
  st.bits = *st.in;

  for (;;) {
    if (ice_bit(&st)) {
      int i, n = 0;
      for (i = 0; i < 6; i++) {
        n = ice_bits(&st, dlen_bits[i]);
        if (n != (int)dlen_ones[i]) break;
      }
      int len = n + dlen_add[i];
      if (st.out - st.stop < len || st.in - st.in_min < len) return -1;
      st.in -= len;
      st.out -= len;
      memcpy(st.out, st.in, (size_t)len);
    }
    if (st.out <= st.stop) break;
    int i;
    for (i = 0; i < 4; i++) if (!ice_bit(&st)) break;
    int len = (mlen_bits[i] ? ice_bits(&st, mlen_bits[i]) : 0) + mlen_add[i];
    int off;
    if (len == 2) {
      off = ice_bit(&st) ? (ice_bits(&st, 9) + 0x3F) : (ice_bits(&st, 6) - 1);
    } else {
      int j;
      for (j = 0; j < 2; j++) if (!ice_bit(&st)) break;
      off = ice_bits(&st, off_bits[j]) + off_add[j];
      if (off < 0) off += 2 - len;
    }
    if (st.out - st.stop < len) return -1;
    st.out -= len;
    uint8_t *to = st.out + len;
    const uint8_t *from = st.out + len + off + len;
    if (from - len < dst || from > dst + usz) return -1;
    for (int k = 0; k < len; k++) *--to = *--from;
  }
  return (int32_t)usz;
}

// ---- Atari ST / M68000 Machine State ----
static struct {
  uint32_t d[8], a[8];
  uint32_t pc;
  uint16_t sr;          // bits: 4=X, 3=N, 2=Z, 1=V, 0=C; 13=S
  uint8_t *sdram;       // upper SDRAM backing (0x010000..ram_sz-1) when ram_sz > 64 KB
  uint32_t ram_sz;      // 65536 (pure SRAM) or SNDH_RAM_MAX (hybrid 64 KB SRAM + SDRAM)
  uint32_t heap_ptr;    // GEMDOS Malloc/Mxalloc bump allocator
  uint32_t load_addr;
  uint32_t init_addr;
  uint32_t play_addr;
  // Atari ST hardware
  vgm_ay_t ay;
  uint8_t  ay_reg;
  uint8_t  mfp[64];
  uint32_t mfp_hz_q8[3]; // Timer A (0), B (1), D (2) rate in Q8 Hz (0 = off)
  uint32_t mfp_acc[3];   // Bresenham phase accumulators vs (CON_SR << 8)
  // STE 8-bit DMA audio
  uint8_t  dma_ctrl;    // bit0=on, bit1=loop
  uint8_t  dma_mode;    // bit7=mono, bits1:0=rate(6258/12517/25033/50066)
  uint32_t dma_start, dma_end, dma_pos_q12, dma_step_q12;
  uint8_t  dma_used;
  uint8_t  is_ste;      // 1 = Atari STE (_MCH=0x10000, _SND=3), 0 = Atari ST YM-only (_MCH=0, _SND=1)
  uint16_t mw_mask;     // STE LM1992 Microwire mask ($FF8924/$FF8925)
  uint8_t  mw_busy;     // 1 right after MWDATA write -> 1st read returns shifted mask
  // Timing & subsongs
  uint16_t tick_hz;
  uint32_t spt_q16;
  uint32_t samp_acc;
  int32_t  wait_samps;
  uint32_t total_samps;
  uint32_t max_samps;
  uint32_t tick_cnt;
  uint8_t  nsubsongs;
  uint8_t  cur_subsong; // 0-based
  uint8_t  active;
  int32_t  dc_pl, dc_pr, dc_hl, dc_hr;
} ST;

#define M68_C 0x0001u
#define M68_V 0x0002u
#define M68_Z 0x0004u
#define M68_N 0x0008u
#define M68_X 0x0010u

static void ste_dma_update_step(void) {
  static const uint32_t ste_rates[4] = { 6258u, 12517u, 25033u, 50066u };
  uint32_t sr = ste_rates[ST.dma_mode & 3u];
  ST.dma_step_q12 = (sr << 12) / CON_SR;
}

static void mfp_update_timers(void) {
  static const uint16_t pre[8] = { 0, 4, 10, 16, 50, 64, 100, 200 };
  // Timer A: TACR=$19, TADR=$1F, IERA=$07 bit5, IMRA=$13 bit5
  uint32_t pa = pre[ST.mfp[0x19] & 7u];
  uint32_t da = ST.mfp[0x1F] ? ST.mfp[0x1F] : 256u;
  ST.mfp_hz_q8[0] = (pa && (ST.mfp[0x07] & 0x20u) && (ST.mfp[0x13] & 0x20u))
                    ? (uint32_t)(((uint64_t)2457600u << 8) / (pa * da)) : 0u;
  // Timer B: TBCR=$1B, TBDR=$21, IERA=$07 bit0, IMRA=$13 bit0
  uint32_t pb = pre[ST.mfp[0x1B] & 7u];
  uint32_t db = ST.mfp[0x21] ? ST.mfp[0x21] : 256u;
  ST.mfp_hz_q8[1] = (pb && (ST.mfp[0x07] & 0x01u) && (ST.mfp[0x13] & 0x01u))
                    ? (uint32_t)(((uint64_t)2457600u << 8) / (pb * db)) : 0u;
  // Timer D: TCDCR=$1D bits2:0, TDDR=$25, IERB=$09 bit4, IMRB=$15 bit4
  uint32_t pd = pre[ST.mfp[0x1D] & 7u];
  uint32_t dd = ST.mfp[0x25] ? ST.mfp[0x25] : 256u;
  ST.mfp_hz_q8[2] = (pd && (ST.mfp[0x09] & 0x10u) && (ST.mfp[0x15] & 0x10u))
                    ? (uint32_t)(((uint64_t)2457600u << 8) / (pd * dd)) : 0u;
  for (int i = 0; i < 3; i++) {
    if (ST.mfp_hz_q8[i] > (36000u << 8)) ST.mfp_hz_q8[i] = (36000u << 8);
    if (ST.mfp_hz_q8[i] == 0u) ST.mfp_acc[i] = 0u;
  }
}

__attribute__((noinline))
static uint8_t m68_r8(uint32_t addr) {
  addr &= 0x00FFFFFFu;
  if (__builtin_expect(addr < SNDH_SRAM_SZ, 1)) return con_ram[addr];
  if (addr < ST.ram_sz) return ST.sdram[addr];
  if (addr >= 0xFF8800u && addr < 0xFF8900u) {
    if ((addr & 3u) == 0u) return ST.ay.regs[ST.ay_reg & 15u];
    return 0xFFu;
  }
  if (addr >= 0xFF8900u && addr < 0xFF8926u) {
    uint32_t r = addr & 0x3Fu;
    if (r == 0x01u) return ST.dma_ctrl;
    if (r == 0x09u) return (uint8_t)((ST.dma_pos_q12 >> 28) & 0xFFu);
    if (r == 0x0Bu) return (uint8_t)((ST.dma_pos_q12 >> 20) & 0xFFu);
    if (r == 0x0Du) return (uint8_t)((ST.dma_pos_q12 >> 12) & 0xFFu);
    if (r == 0x21u) return ST.dma_mode;
    if (r == 0x24u) {
      if (ST.mw_busy) { ST.mw_busy = 0; return (uint8_t)((ST.mw_mask >> 8) ^ 0xFFu); }
      return (uint8_t)(ST.mw_mask >> 8);
    }
    if (r == 0x25u) return (uint8_t)(ST.mw_mask & 0xFFu);
    return 0;
  }
  if (addr >= 0xFFFA00u && addr < 0xFFFA40u) {
    uint32_t r = addr - 0xFFFA00u;
    if (r == 0x23u) return (uint8_t)(ST.tick_cnt * 13u); // TCDR changing counter
    return ST.mfp[r];
  }
  return 0;
}

__attribute__((noinline))
static void m68_w8(uint32_t addr, uint8_t v) {
  addr &= 0x00FFFFFFu;
  if (__builtin_expect(addr < SNDH_SRAM_SZ, 1)) { con_ram[addr] = v; return; }
  if (addr < ST.ram_sz) { ST.sdram[addr] = v; return; }
  if (addr >= 0xFF8800u && addr < 0xFF8900u) {
    if ((addr & 3u) == 0u) ST.ay_reg = v & 0x0Fu;
    else if ((addr & 3u) == 2u) vgm_ay_write(&ST.ay, ST.ay_reg, v);
    return;
  }
  if (addr >= 0xFF8900u && addr < 0xFF8926u) {
    uint32_t r = addr & 0x3Fu;
    if (r == 0x01u) {
      uint8_t prev = ST.dma_ctrl;
      ST.dma_ctrl = v & 3u;
      if ((v & 1u) && !(prev & 1u)) { ST.dma_pos_q12 = ST.dma_start << 12; ST.dma_used = 1; }
    } else if (r == 0x03u) ST.dma_start = (ST.dma_start & 0x00FFFFu) | ((uint32_t)v << 16);
    else if (r == 0x05u) ST.dma_start = (ST.dma_start & 0xFF00FFu) | ((uint32_t)v << 8);
    else if (r == 0x07u) ST.dma_start = (ST.dma_start & 0xFFFF00u) | v;
    else if (r == 0x0Fu) ST.dma_end   = (ST.dma_end   & 0x00FFFFu) | ((uint32_t)v << 16);
    else if (r == 0x11u) ST.dma_end   = (ST.dma_end   & 0xFF00FFu) | ((uint32_t)v << 8);
    else if (r == 0x13u) ST.dma_end   = (ST.dma_end   & 0xFFFF00u) | v;
    else if (r == 0x21u) { ST.dma_mode = v; ste_dma_update_step(); }
    else if (r == 0x22u || r == 0x23u) ST.mw_busy = 1;
    else if (r == 0x24u) ST.mw_mask = (ST.mw_mask & 0x00FFu) | ((uint16_t)v << 8);
    else if (r == 0x25u) ST.mw_mask = (ST.mw_mask & 0xFF00u) | v;
    return;
  }
  if (addr >= 0xFFFA00u && addr < 0xFFFA40u) {
    ST.mfp[addr - 0xFFFA00u] = v;
    mfp_update_timers();
  }
}

__attribute__((noinline))
static uint16_t m68_r16(uint32_t addr) {
  addr &= 0x00FFFFFFu;
  if (__builtin_expect(addr + 1u < SNDH_SRAM_SZ, 1))
    return ((uint16_t)con_ram[addr] << 8) | con_ram[addr + 1u];
  if (addr >= SNDH_SRAM_SZ && addr + 1u < ST.ram_sz)
    return ((uint16_t)ST.sdram[addr] << 8) | ST.sdram[addr + 1u];
  return ((uint16_t)m68_r8(addr) << 8) | m68_r8(addr + 1u);
}

__attribute__((noinline))
static uint32_t m68_r32(uint32_t addr) {
  addr &= 0x00FFFFFFu;
  if (__builtin_expect(addr + 3u < SNDH_SRAM_SZ, 1)) {
    const uint8_t *p = con_ram + addr;
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
  }
  if (addr >= SNDH_SRAM_SZ && addr + 3u < ST.ram_sz) {
    const uint8_t *p = ST.sdram + addr;
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
  }
  return ((uint32_t)m68_r16(addr) << 16) | m68_r16(addr + 2u);
}

__attribute__((noinline))
static void m68_w16(uint32_t addr, uint16_t v) {
  addr &= 0x00FFFFFFu;
  if (__builtin_expect(addr + 1u < SNDH_SRAM_SZ, 1)) {
    con_ram[addr] = (uint8_t)(v >> 8);
    con_ram[addr + 1u] = (uint8_t)v;
    return;
  }
  if (addr >= SNDH_SRAM_SZ && addr + 1u < ST.ram_sz) {
    ST.sdram[addr] = (uint8_t)(v >> 8);
    ST.sdram[addr + 1u] = (uint8_t)v;
    return;
  }
  m68_w8(addr, (uint8_t)(v >> 8));
  m68_w8(addr + 1u, (uint8_t)v);
}

__attribute__((noinline))
static void m68_w32(uint32_t addr, uint32_t v) {
  addr &= 0x00FFFFFFu;
  if (__builtin_expect(addr + 3u < SNDH_SRAM_SZ, 1)) {
    uint8_t *p = con_ram + addr;
    p[0] = (uint8_t)(v >> 24); p[1] = (uint8_t)(v >> 16);
    p[2] = (uint8_t)(v >> 8);  p[3] = (uint8_t)v;
    return;
  }
  if (addr >= SNDH_SRAM_SZ && addr + 3u < ST.ram_sz) {
    uint8_t *p = ST.sdram + addr;
    p[0] = (uint8_t)(v >> 24); p[1] = (uint8_t)(v >> 16);
    p[2] = (uint8_t)(v >> 8);  p[3] = (uint8_t)v;
    return;
  }
  m68_w16(addr, (uint16_t)(v >> 16));
  m68_w16(addr + 2u, (uint16_t)v);
}

static inline uint16_t m68_f16(void) {
  uint32_t pc = ST.pc & 0x00FFFFFFu;
  ST.pc += 2u;
  if (__builtin_expect(pc + 1u < SNDH_SRAM_SZ, 1))
    return ((uint16_t)con_ram[pc] << 8) | con_ram[pc + 1u];
  return m68_r16(pc);
}
static inline uint32_t m68_f32(void) {
  uint32_t pc = ST.pc & 0x00FFFFFFu;
  ST.pc += 4u;
  if (__builtin_expect(pc + 3u < SNDH_SRAM_SZ, 1)) {
    const uint8_t *p = con_ram + pc;
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
  }
  return m68_r32(pc);
}
static inline uint32_t m68_rmem(uint32_t a, int sz) { return sz == 1 ? m68_r8(a) : (sz == 2 ? m68_r16(a) : m68_r32(a)); }
static inline void     m68_wmem(uint32_t a, int sz, uint32_t v) { if (sz == 1) m68_w8(a, (uint8_t)v); else if (sz == 2) m68_w16(a, (uint16_t)v); else m68_w32(a, v); }
static inline uint32_t m68_mask(int sz) { return sz == 1 ? 0xFFu : (sz == 2 ? 0xFFFFu : 0xFFFFFFFFu); }
static inline uint32_t m68_msb(int sz)  { return sz == 1 ? 0x80u : (sz == 2 ? 0x8000u : 0x80000000u); }
static inline int32_t  m68_sext(uint32_t v, int sz) { return sz == 1 ? (int32_t)(int8_t)v : (sz == 2 ? (int32_t)(int16_t)v : (int32_t)v); }

static inline void m68_set_nz(uint32_t v, int sz) {
  v &= m68_mask(sz);
  ST.sr &= (uint16_t)~(M68_N | M68_Z | M68_V | M68_C);
  if (v == 0) ST.sr |= M68_Z;
  if (v & m68_msb(sz)) ST.sr |= M68_N;
}

static int m68_cc(int cc) {
  uint16_t s = ST.sr;
  int c = (s & M68_C) != 0, v = (s & M68_V) != 0, z = (s & M68_Z) != 0, n = (s & M68_N) != 0;
  switch (cc & 15) {
    case 0: return 1;            case 1: return 0;
    case 2: return !c && !z;     case 3: return c || z;
    case 4: return !c;           case 5: return c;
    case 6: return !z;           case 7: return z;
    case 8: return !v;           case 9: return v;
    case 10: return !n;          case 11: return n;
    case 12: return n == v;      case 13: return n != v;
    case 14: return !z && (n==v);case 15: return z || (n != v);
  }
  return 0;
}

static int32_t m68_idx_disp(uint16_t ext) {
  int reg = (ext >> 12) & 7;
  uint32_t xv = (ext & 0x8000u) ? ST.a[reg] : ST.d[reg];
  int32_t xi = (ext & 0x0800u) ? (int32_t)xv : (int32_t)(int16_t)xv;
  return xi + (int32_t)(int8_t)(ext & 0xFFu);
}

// Compute EA address (for modes 2..7 memory operands). Returns 0 for Dn/An/#imm.
__attribute__((noinline))
static uint32_t m68_ea_addr(int mode, int reg, int sz) {
  switch (mode) {
    case 2: return ST.a[reg];
    case 3: { uint32_t a = ST.a[reg]; ST.a[reg] += (uint32_t)((sz == 1 && reg == 7) ? 2 : sz); return a; }
    case 4: { ST.a[reg] -= (uint32_t)((sz == 1 && reg == 7) ? 2 : sz); return ST.a[reg]; }
    case 5: return ST.a[reg] + (uint32_t)(int32_t)(int16_t)m68_f16();
    case 6: { uint16_t ext = m68_f16(); return ST.a[reg] + (uint32_t)m68_idx_disp(ext); }
    case 7:
      if (reg == 0) return (uint32_t)(int32_t)(int16_t)m68_f16();
      if (reg == 1) return m68_f32();
      if (reg == 2) { uint32_t base = ST.pc; return base + (uint32_t)(int32_t)(int16_t)m68_f16(); }
      if (reg == 3) { uint32_t base = ST.pc; uint16_t ext = m68_f16(); return base + (uint32_t)m68_idx_disp(ext); }
      return 0;
    default: return 0;
  }
}

__attribute__((noinline))
static uint32_t m68_ea_rd(int mode, int reg, int sz, uint32_t *out_addr) {
  if (mode == 0) return ST.d[reg] & m68_mask(sz);
  if (mode == 1) return ST.a[reg] & m68_mask(sz);
  if (mode == 7 && reg == 4) {
    if (sz == 1) return m68_f16() & 0xFFu;
    if (sz == 2) return m68_f16();
    return m68_f32();
  }
  uint32_t a = m68_ea_addr(mode, reg, sz);
  if (out_addr) *out_addr = a;
  return m68_rmem(a, sz);
}

static void m68_ea_wr_val(int mode, int reg, int sz, uint32_t addr, uint32_t v) {
  if (mode == 0) {
    uint32_t m = m68_mask(sz);
    ST.d[reg] = (ST.d[reg] & ~m) | (v & m);
  } else if (mode == 1) {
    ST.a[reg] = (sz == 2) ? (uint32_t)(int32_t)(int16_t)v : v;
  } else {
    m68_wmem(addr, sz, v);
  }
}

static uint32_t m68_add(uint32_t dst, uint32_t src, int sz, int with_x, int set_x) {
  uint32_t m = m68_mask(sz), msb = m68_msb(sz);
  dst &= m; src &= m;
  uint64_t x = with_x ? ((ST.sr & M68_X) ? 1u : 0u) : 0u;
  uint64_t res = (uint64_t)dst + (uint64_t)src + x;
  uint32_t r = (uint32_t)res & m;
  int c = (res > m);
  int v = (((~(dst ^ src)) & (dst ^ r) & msb) != 0);
  if (with_x) {
    ST.sr &= (uint16_t)~(M68_N | M68_V | M68_C | M68_X);
    if (r != 0) ST.sr &= (uint16_t)~M68_Z;
  } else {
    ST.sr &= (uint16_t)~(M68_N | M68_Z | M68_V | M68_C | (set_x ? M68_X : 0));
    if (r == 0) ST.sr |= M68_Z;
  }
  if (r & msb) ST.sr |= M68_N;
  if (v) ST.sr |= M68_V;
  if (c) { ST.sr |= M68_C; if (set_x) ST.sr |= M68_X; }
  return r;
}

static uint32_t m68_sub(uint32_t dst, uint32_t src, int sz, int with_x, int set_x) {
  uint32_t m = m68_mask(sz), msb = m68_msb(sz);
  dst &= m; src &= m;
  uint64_t x = with_x ? ((ST.sr & M68_X) ? 1u : 0u) : 0u;
  uint64_t res = (uint64_t)dst - (uint64_t)src - x;
  uint32_t r = (uint32_t)res & m;
  int c = ((uint64_t)src + x > (uint64_t)dst);
  int v = ((((dst ^ src) & (dst ^ r)) & msb) != 0);
  if (with_x) {
    ST.sr &= (uint16_t)~(M68_N | M68_V | M68_C | M68_X);
    if (r != 0) ST.sr &= (uint16_t)~M68_Z;
  } else {
    ST.sr &= (uint16_t)~(M68_N | M68_Z | M68_V | M68_C | (set_x ? M68_X : 0));
    if (r == 0) ST.sr |= M68_Z;
  }
  if (r & msb) ST.sr |= M68_N;
  if (v) ST.sr |= M68_V;
  if (c) { ST.sr |= M68_C; if (set_x) ST.sr |= M68_X; }
  return r;
}

static uint32_t m68_shift(int type, int dir_left, uint32_t val, int cnt, int sz) {
  uint32_t m = m68_mask(sz), msb = m68_msb(sz);
  val &= m;
  ST.sr &= (uint16_t)~(M68_N | M68_Z | M68_V | M68_C);
  if (cnt == 0) {
    if (type == 2 && (ST.sr & M68_X)) ST.sr |= M68_C; // ROXL/ROXR cnt=0: C=X
    if (val == 0) ST.sr |= M68_Z;
    if (val & msb) ST.sr |= M68_N;
    return val;
  }
  uint32_t last = 0, ovf = 0;
  for (int i = 0; i < cnt; i++) {
    if (dir_left) {
      last = (val & msb) != 0;
      uint32_t nxt = (val << 1) & m;
      if (type == 0) { // ASL
        if (((val ^ nxt) & msb) != 0) ovf = 1;
        val = nxt;
      } else if (type == 1) { // LSL
        val = nxt;
      } else if (type == 2) { // ROXL
        uint32_t x = (ST.sr & M68_X) ? 1u : 0u;
        val = nxt | x;
        if (last) ST.sr |= M68_X; else ST.sr &= (uint16_t)~M68_X;
      } else { // ROL
        val = nxt | last;
      }
    } else {
      last = val & 1u;
      if (type == 0) { // ASR
        val = (val >> 1) | (val & msb);
      } else if (type == 1) { // LSR
        val = (val >> 1);
      } else if (type == 2) { // ROXR
        uint32_t x = (ST.sr & M68_X) ? msb : 0u;
        val = (val >> 1) | x;
        if (last) ST.sr |= M68_X; else ST.sr &= (uint16_t)~M68_X;
      } else { // ROR
        val = (val >> 1) | (last ? msb : 0u);
      }
    }
  }
  if (val == 0) ST.sr |= M68_Z;
  if (val & msb) ST.sr |= M68_N;
  if (ovf) ST.sr |= M68_V;
  if (last) ST.sr |= M68_C;
  if (type <= 1) { if (last) ST.sr |= M68_X; else ST.sr &= (uint16_t)~M68_X; }
  return val;
}

__attribute__((noinline))
static void m68_run(int max_insns) {
  static const uint8_t sz_tab[4] = { 1, 2, 4, 0 };
  while (max_insns-- > 0 && ST.pc != SNDH_RET_MAGIC) {
    uint16_t op = m68_f16();
    int grp = op >> 12;
    int r_hi = (op >> 9) & 7;
    int mode = (op >> 3) & 7;
    int r_lo = op & 7;

    switch (grp) {
      case 0x0: {
        // Bit ops (dynamic/static), MOVEP, ORI/ANDI/SUBI/ADDI/EORI/CMPI
        if ((op & 0x0138u) == 0x0108u) { // MOVEP (CRITICAL for Atari ST YM2149!)
          int32_t disp = (int32_t)(int16_t)m68_f16();
          uint32_t a = ST.a[r_lo] + (uint32_t)disp;
          int om = (op >> 6) & 7;
          if (om == 4) { // MOVEP.W d(Ay), Dx
            uint16_t v = ((uint16_t)m68_r8(a) << 8) | m68_r8(a + 2u);
            ST.d[r_hi] = (ST.d[r_hi] & 0xFFFF0000u) | v;
          } else if (om == 5) { // MOVEP.L d(Ay), Dx
            ST.d[r_hi] = ((uint32_t)m68_r8(a) << 24) | ((uint32_t)m68_r8(a + 2u) << 16) |
                         ((uint32_t)m68_r8(a + 4u) << 8) | m68_r8(a + 6u);
          } else if (om == 6) { // MOVEP.W Dx, d(Ay)
            m68_w8(a, (uint8_t)(ST.d[r_hi] >> 8));
            m68_w8(a + 2u, (uint8_t)ST.d[r_hi]);
          } else if (om == 7) { // MOVEP.L Dx, d(Ay)
            m68_w8(a,      (uint8_t)(ST.d[r_hi] >> 24));
            m68_w8(a + 2u, (uint8_t)(ST.d[r_hi] >> 16));
            m68_w8(a + 4u, (uint8_t)(ST.d[r_hi] >> 8));
            m68_w8(a + 6u, (uint8_t)ST.d[r_hi]);
          }
          break;
        }
        if ((op & 0x0100u) || (op & 0x0F00u) == 0x0800u) { // BTST/BCHG/BCLR/BSET
          uint32_t bit = (op & 0x0100u) ? ST.d[r_hi] : (uint32_t)m68_f16();
          int bop = (op >> 6) & 3;
          int sz = (mode == 0) ? 4 : 1;
          bit &= (mode == 0) ? 31u : 7u;
          uint32_t ea = 0;
          uint32_t v = m68_ea_rd(mode, r_lo, sz, &ea);
          uint32_t bm = 1u << bit;
          if (v & bm) ST.sr &= (uint16_t)~M68_Z; else ST.sr |= M68_Z;
          if (bop == 1) m68_ea_wr_val(mode, r_lo, sz, ea, v ^ bm);
          else if (bop == 2) m68_ea_wr_val(mode, r_lo, sz, ea, v & ~bm);
          else if (bop == 3) m68_ea_wr_val(mode, r_lo, sz, ea, v | bm);
          break;
        }
        int iop = (op >> 9) & 7;
        int sz = sz_tab[(op >> 6) & 3];
        if (!sz) break;
        uint32_t imm = (sz == 4) ? m68_f32() : (m68_f16() & m68_mask(sz));
        if (mode == 7 && r_lo == 4) { // to CCR / SR
          if (iop == 0) ST.sr |= (uint16_t)imm;
          else if (iop == 1) ST.sr &= (uint16_t)(sz == 1 ? (0xFF00u | imm) : imm);
          else if (iop == 5) ST.sr ^= (uint16_t)imm;
          break;
        }
        uint32_t ea = 0;
        uint32_t v = m68_ea_rd(mode, r_lo, sz, &ea);
        if (iop == 0) { v |= imm; m68_set_nz(v, sz); m68_ea_wr_val(mode, r_lo, sz, ea, v); }
        else if (iop == 1) { v &= imm; m68_set_nz(v, sz); m68_ea_wr_val(mode, r_lo, sz, ea, v); }
        else if (iop == 2) { v = m68_sub(v, imm, sz, 0, 1); m68_ea_wr_val(mode, r_lo, sz, ea, v); }
        else if (iop == 3) { v = m68_add(v, imm, sz, 0, 1); m68_ea_wr_val(mode, r_lo, sz, ea, v); }
        else if (iop == 5) { v ^= imm; m68_set_nz(v, sz); m68_ea_wr_val(mode, r_lo, sz, ea, v); }
        else if (iop == 6) { (void)m68_sub(v, imm, sz, 0, 0); } // CMPI
        break;
      }

      case 0x1: case 0x2: case 0x3: { // MOVE.B / MOVE.L / MOVE.W (+ MOVEA)
        int sz = (grp == 1) ? 1 : (grp == 3 ? 2 : 4);
        uint32_t v = m68_ea_rd(mode, r_lo, sz, NULL);
        int dmode = (op >> 6) & 7;
        if (dmode == 1) { // MOVEA (no flags!)
          ST.a[r_hi] = (sz == 2) ? (uint32_t)(int32_t)(int16_t)v : v;
        } else {
          uint32_t da = (dmode >= 2) ? m68_ea_addr(dmode, r_hi, sz) : 0;
          m68_ea_wr_val(dmode, r_hi, sz, da, v);
          m68_set_nz(v, sz);
        }
        break;
      }

      case 0x4: {
        if ((op & 0x01C0u) == 0x01C0u) { // LEA
          ST.a[r_hi] = m68_ea_addr(mode, r_lo, 4);
          break;
        }
        if ((op & 0x01C0u) == 0x0180u) { // CHK (no-op trap)
          (void)m68_ea_rd(mode, r_lo, 2, NULL);
          break;
        }
        if (op == 0x4E71u) break; // NOP
        if (op == 0x4E75u) { ST.pc = m68_r32(ST.a[7]); ST.a[7] += 4u; break; } // RTS
        if (op == 0x4E73u) { ST.sr = m68_r16(ST.a[7]); ST.a[7] += 2u; ST.pc = m68_r32(ST.a[7]); ST.a[7] += 4u; break; } // RTE
        if (op == 0x4E77u) { ST.sr = (ST.sr & 0xFF00u) | (m68_r16(ST.a[7]) & 0xFFu); ST.a[7] += 2u; ST.pc = m68_r32(ST.a[7]); ST.a[7] += 4u; break; } // RTR
        if ((op & 0xFFF8u) == 0x4E50u) { // LINK
          int32_t d = (int32_t)(int16_t)m68_f16();
          ST.a[7] -= 4u; m68_w32(ST.a[7], ST.a[r_lo]);
          ST.a[r_lo] = ST.a[7]; ST.a[7] += (uint32_t)d;
          break;
        }
        if ((op & 0xFFF8u) == 0x4E58u) { // UNLK
          ST.a[7] = ST.a[r_lo]; ST.a[r_lo] = m68_r32(ST.a[7]); ST.a[7] += 4u;
          break;
        }
        if ((op & 0xFFC0u) == 0x4EC0u) { ST.pc = m68_ea_addr(mode, r_lo, 4); break; } // JMP
        if ((op & 0xFFC0u) == 0x4E80u) { uint32_t dst = m68_ea_addr(mode, r_lo, 4); ST.a[7] -= 4u; m68_w32(ST.a[7], ST.pc); ST.pc = dst; break; } // JSR
        if ((op & 0xFFF0u) == 0x4E40u) { // TRAP #n (Atari ST GEMDOS #1 / XBIOS #14)
          int vec = op & 15;
          uint16_t fn = m68_r16(ST.a[7]);
          if (vec == 1) { // GEMDOS
            if (fn == 0x30u) { ST.d[0] = 0x0015u; } // Sversion (TOS 1.62 / GEMDOS 0.21)
            else if (fn == 0x48u || fn == 0x44u) {  // Malloc(long sz) / Mxalloc(long sz, word mode)
              int32_t req = (int32_t)m68_r32(ST.a[7] + 2u);
              uint32_t lim = (ST.ram_sz > 8192u) ? (ST.ram_sz - 8192u) : 0u;
              if (req == -1) {
                ST.d[0] = (ST.heap_ptr < lim) ? (lim - ST.heap_ptr) : 0u;
              } else if (req > 0 && ST.heap_ptr + (uint32_t)req <= lim) {
                uint32_t p = ST.heap_ptr;
                uint32_t aligned = ((uint32_t)req + 15u) & ~15u;
                ST.heap_ptr += aligned;
                uint32_t *w = (uint32_t *)((p < SNDH_SRAM_SZ ? con_ram : ST.sdram) + p);
                for (uint32_t i = 0; i < (aligned >> 2); i++) w[i] = 0;
                ST.d[0] = p;
              } else {
                ST.d[0] = 0u;
              }
            } else if (fn == 0x49u || fn == 0x20u) { // Mfree / Super
              ST.d[0] = 0u;
            }
          } else if (vec == 14) { // XBIOS
            if (fn == 0x80u) ST.d[0] = ST.is_ste ? 1u : 0xFFFFFFFFu; // Locksnd -> STE/Falcon only
            else if (fn == 0x81u) ST.d[0] = 0u; // Unlocksnd -> ok
            else if (fn == 0x26u) {             // Supexec(fn_ptr)
              uint32_t target = m68_r32(ST.a[7] + 2u);
              if (target >= 0x100u && target < ST.ram_sz) {
                ST.a[7] -= 4u; m68_w32(ST.a[7], ST.pc);
                ST.pc = target;
              }
            } else ST.d[0] = 0u;
          }
          break;
        }
        if ((op & 0xFFF0u) == 0x4E60u) break; // MOVE USP
        if (op == 0x4E72u) { ST.sr = m68_f16(); return; } // STOP
        if ((op & 0xFFB8u) == 0x4880u && mode == 0) { // EXT.W / EXT.L
          if (op & 0x0040u) { uint32_t v = (uint32_t)(int32_t)(int16_t)ST.d[r_lo]; ST.d[r_lo] = v; m68_set_nz(v, 4); }
          else { uint16_t v = (uint16_t)(int16_t)(int8_t)ST.d[r_lo]; ST.d[r_lo] = (ST.d[r_lo] & 0xFFFF0000u) | v; m68_set_nz(v, 2); }
          break;
        }
        if ((op & 0xFFF8u) == 0x4840u) { // SWAP
          uint32_t v = (ST.d[r_lo] >> 16) | (ST.d[r_lo] << 16);
          ST.d[r_lo] = v; m68_set_nz(v, 4); break;
        }
        if ((op & 0xFFC0u) == 0x4840u) { // PEA
          uint32_t a = m68_ea_addr(mode, r_lo, 4);
          ST.a[7] -= 4u; m68_w32(ST.a[7], a); break;
        }
        if ((op & 0xFB80u) == 0x4880u) { // MOVEM
          uint16_t mask = m68_f16();
          int sz = (op & 0x0040u) ? 4 : 2;
          int to_reg = (op & 0x0400u) != 0;
          if (!to_reg) { // Reg -> Mem
            if (mode == 4) { // -(An): bit 0 = A7 .. bit 15 = D0
              uint32_t a = ST.a[r_lo];
              for (int i = 0; i < 16; i++) if (mask & (1u << i)) {
                int ri = 15 - i;
                uint32_t rv = (ri >= 8) ? ST.a[ri - 8] : ST.d[ri];
                a -= (uint32_t)sz;
                m68_wmem(a, sz, rv);
              }
              ST.a[r_lo] = a;
            } else {
              uint32_t a = m68_ea_addr(mode, r_lo, sz);
              for (int i = 0; i < 16; i++) if (mask & (1u << i)) {
                uint32_t rv = (i >= 8) ? ST.a[i - 8] : ST.d[i];
                m68_wmem(a, sz, rv);
                a += (uint32_t)sz;
              }
            }
          } else { // Mem -> Reg
            uint32_t a = (mode == 3) ? ST.a[r_lo] : m68_ea_addr(mode, r_lo, sz);
            for (int i = 0; i < 16; i++) if (mask & (1u << i)) {
              uint32_t v = m68_rmem(a, sz);
              if (sz == 2) v = (uint32_t)(int32_t)(int16_t)v;
              if (i >= 8) ST.a[i - 8] = v; else ST.d[i] = v;
              a += (uint32_t)sz;
            }
            if (mode == 3) ST.a[r_lo] = a;
          }
          break;
        }
        if ((op & 0xFFC0u) == 0x40C0u) { // MOVE SR, <ea>
          uint32_t ea = (mode >= 2) ? m68_ea_addr(mode, r_lo, 2) : 0;
          m68_ea_wr_val(mode, r_lo, 2, ea, ST.sr); break;
        }
        if ((op & 0xFFC0u) == 0x44C0u) { // MOVE <ea>, CCR
          uint32_t v = m68_ea_rd(mode, r_lo, 2, NULL);
          ST.sr = (ST.sr & 0xFF00u) | (uint16_t)(v & 0xFFu); break;
        }
        if ((op & 0xFFC0u) == 0x46C0u) { // MOVE <ea>, SR
          ST.sr = (uint16_t)m68_ea_rd(mode, r_lo, 2, NULL); break;
        }
        if ((op & 0xFFC0u) == 0x4AC0u) { // TAS
          uint32_t ea = 0; uint32_t v = m68_ea_rd(mode, r_lo, 1, &ea);
          m68_set_nz(v, 1); m68_ea_wr_val(mode, r_lo, 1, ea, v | 0x80u); break;
        }
        int sub = (op >> 8) & 0x0F;
        int sz = sz_tab[(op >> 6) & 3];
        if (!sz) break;
        uint32_t ea = 0;
        uint32_t v = (sub == 2) ? ((mode >= 2) ? m68_ea_addr(mode, r_lo, sz) : 0) : m68_ea_rd(mode, r_lo, sz, &ea);
        if (sub == 0) { v = m68_sub(0, v, sz, 1, 1); m68_ea_wr_val(mode, r_lo, sz, ea, v); } // NEGX
        else if (sub == 2) { m68_ea_wr_val(mode, r_lo, sz, v, 0); m68_set_nz(0, sz); }       // CLR
        else if (sub == 4) { v = m68_sub(0, v, sz, 0, 1); m68_ea_wr_val(mode, r_lo, sz, ea, v); } // NEG
        else if (sub == 6) { v = (~v) & m68_mask(sz); m68_set_nz(v, sz); m68_ea_wr_val(mode, r_lo, sz, ea, v); } // NOT
        else if (sub == 10) { m68_set_nz(v, sz); } // TST
        break;
      }

      case 0x5: { // ADDQ / SUBQ / Scc / DBcc
        if ((op & 0x00C0u) == 0x00C0u) {
          int cc = (op >> 8) & 15;
          if (mode == 1) { // DBcc
            uint32_t base = ST.pc;
            int32_t disp = (int32_t)(int16_t)m68_f16();
            if (!m68_cc(cc)) {
              uint16_t c = (uint16_t)((ST.d[r_lo] & 0xFFFFu) - 1u);
              ST.d[r_lo] = (ST.d[r_lo] & 0xFFFF0000u) | c;
              if (c != 0xFFFFu) ST.pc = base + (uint32_t)disp;
            }
          } else { // Scc
            uint32_t ea = (mode >= 2) ? m68_ea_addr(mode, r_lo, 1) : 0;
            m68_ea_wr_val(mode, r_lo, 1, ea, m68_cc(cc) ? 0xFFu : 0x00u);
          }
        } else { // ADDQ / SUBQ
          uint32_t q = r_hi ? (uint32_t)r_hi : 8u;
          int sz = sz_tab[(op >> 6) & 3];
          int is_sub = (op & 0x0100u) != 0;
          if (mode == 1) { // An: always 32-bit, no flags!
            ST.a[r_lo] = is_sub ? (ST.a[r_lo] - q) : (ST.a[r_lo] + q);
          } else {
            uint32_t ea = 0;
            uint32_t v = m68_ea_rd(mode, r_lo, sz, &ea);
            v = is_sub ? m68_sub(v, q, sz, 0, 1) : m68_add(v, q, sz, 0, 1);
            m68_ea_wr_val(mode, r_lo, sz, ea, v);
          }
        }
        break;
      }

      case 0x6: { // BRA / BSR / Bcc
        int cc = (op >> 8) & 15;
        uint32_t base = ST.pc;
        int32_t disp = (int32_t)(int8_t)(op & 0xFFu);
        if (disp == 0) disp = (int32_t)(int16_t)m68_f16();
        if (cc == 1) { // BSR
          ST.a[7] -= 4u; m68_w32(ST.a[7], ST.pc);
          ST.pc = base + (uint32_t)disp;
        } else if (m68_cc(cc)) {
          ST.pc = base + (uint32_t)disp;
        }
        break;
      }

      case 0x7: { // MOVEQ
        uint32_t v = (uint32_t)(int32_t)(int8_t)(op & 0xFFu);
        ST.d[r_hi] = v;
        m68_set_nz(v, 4);
        break;
      }

      case 0x8: { // OR / DIVU / DIVS
        int om = (op >> 6) & 7;
        if (om == 3 || om == 7) { // DIVU / DIVS
          uint32_t src = m68_ea_rd(mode, r_lo, 2, NULL);
          if (src != 0) {
            if (om == 3) {
              uint32_t q = ST.d[r_hi] / src, r = ST.d[r_hi] % src;
              if (q <= 0xFFFFu) { ST.d[r_hi] = (r << 16) | q; m68_set_nz(q, 2); }
              else ST.sr |= M68_V;
            } else {
              int32_t s = (int32_t)(int16_t)src;
              int32_t q = (int32_t)ST.d[r_hi] / s, r = (int32_t)ST.d[r_hi] % s;
              if (q >= -32768 && q <= 32767) { ST.d[r_hi] = (((uint32_t)r & 0xFFFFu) << 16) | ((uint32_t)q & 0xFFFFu); m68_set_nz((uint32_t)q, 2); }
              else ST.sr |= M68_V;
            }
          }
          break;
        }
        int sz = sz_tab[om & 3];
        uint32_t ea = 0, v = m68_ea_rd(mode, r_lo, sz, &ea);
        if (om < 4) { v = (ST.d[r_hi] | v) & m68_mask(sz); m68_ea_wr_val(0, r_hi, sz, 0, v); }
        else { v = (v | ST.d[r_hi]) & m68_mask(sz); m68_ea_wr_val(mode, r_lo, sz, ea, v); }
        m68_set_nz(v, sz);
        break;
      }

      case 0x9: case 0xD: { // SUB/SUBA/SUBX & ADD/ADDA/ADDX
        int is_sub = (grp == 9);
        int om = (op >> 6) & 7;
        if (om == 3 || om == 7) { // SUBA / ADDA
          int sz = (om == 3) ? 2 : 4;
          uint32_t src = m68_ea_rd(mode, r_lo, sz, NULL);
          if (sz == 2) src = (uint32_t)(int32_t)(int16_t)src;
          ST.a[r_hi] = is_sub ? (ST.a[r_hi] - src) : (ST.a[r_hi] + src);
          break;
        }
        if ((om >= 4) && (mode <= 1)) { // SUBX / ADDX
          int sz = sz_tab[om & 3];
          if (mode == 0) {
            uint32_t r = is_sub ? m68_sub(ST.d[r_hi], ST.d[r_lo], sz, 1, 1)
                                : m68_add(ST.d[r_hi], ST.d[r_lo], sz, 1, 1);
            m68_ea_wr_val(0, r_hi, sz, 0, r);
          } else {
            uint32_t as = m68_ea_addr(4, r_lo, sz), ad = m68_ea_addr(4, r_hi, sz);
            uint32_t vs = m68_rmem(as, sz), vd = m68_rmem(ad, sz);
            uint32_t r = is_sub ? m68_sub(vd, vs, sz, 1, 1) : m68_add(vd, vs, sz, 1, 1);
            m68_wmem(ad, sz, r);
          }
          break;
        }
        int sz = sz_tab[om & 3];
        uint32_t ea = 0, v = m68_ea_rd(mode, r_lo, sz, &ea);
        if (om < 4) {
          uint32_t r = is_sub ? m68_sub(ST.d[r_hi], v, sz, 0, 1) : m68_add(ST.d[r_hi], v, sz, 0, 1);
          m68_ea_wr_val(0, r_hi, sz, 0, r);
        } else {
          uint32_t r = is_sub ? m68_sub(v, ST.d[r_hi], sz, 0, 1) : m68_add(v, ST.d[r_hi], sz, 0, 1);
          m68_ea_wr_val(mode, r_lo, sz, ea, r);
        }
        break;
      }

      case 0xB: { // CMP / CMPA / CMPM / EOR
        int om = (op >> 6) & 7;
        if (om == 3 || om == 7) { // CMPA
          int sz = (om == 3) ? 2 : 4;
          uint32_t src = m68_ea_rd(mode, r_lo, sz, NULL);
          if (sz == 2) src = (uint32_t)(int32_t)(int16_t)src;
          (void)m68_sub(ST.a[r_hi], src, 4, 0, 0);
          break;
        }
        int sz = sz_tab[om & 3];
        if (om < 4) { // CMP
          uint32_t v = m68_ea_rd(mode, r_lo, sz, NULL);
          (void)m68_sub(ST.d[r_hi], v, sz, 0, 0);
        } else if (mode == 1) { // CMPM (Ay)+, (Ax)+
          uint32_t vs = m68_rmem(m68_ea_addr(3, r_lo, sz), sz);
          uint32_t vd = m68_rmem(m68_ea_addr(3, r_hi, sz), sz);
          (void)m68_sub(vd, vs, sz, 0, 0);
        } else { // EOR
          uint32_t ea = 0, v = m68_ea_rd(mode, r_lo, sz, &ea);
          v = (v ^ ST.d[r_hi]) & m68_mask(sz);
          m68_ea_wr_val(mode, r_lo, sz, ea, v);
          m68_set_nz(v, sz);
        }
        break;
      }

      case 0xC: { // AND / MULU / MULS / EXG
        int om = (op >> 6) & 7;
        if (om == 3 || om == 7) { // MULU / MULS
          uint32_t src = m68_ea_rd(mode, r_lo, 2, NULL);
          uint32_t res = (om == 3) ? ((ST.d[r_hi] & 0xFFFFu) * (src & 0xFFFFu))
                                   : (uint32_t)((int32_t)(int16_t)ST.d[r_hi] * (int32_t)(int16_t)src);
          ST.d[r_hi] = res; m68_set_nz(res, 4); break;
        }
        if ((op & 0x01F8u) == 0x0140u) { uint32_t t = ST.d[r_hi]; ST.d[r_hi] = ST.d[r_lo]; ST.d[r_lo] = t; break; } // EXG Dx,Dy
        if ((op & 0x01F8u) == 0x0148u) { uint32_t t = ST.a[r_hi]; ST.a[r_hi] = ST.a[r_lo]; ST.a[r_lo] = t; break; } // EXG Ax,Ay
        if ((op & 0x01F8u) == 0x0188u) { uint32_t t = ST.d[r_hi]; ST.d[r_hi] = ST.a[r_lo]; ST.a[r_lo] = t; break; } // EXG Dx,Ay
        int sz = sz_tab[om & 3];
        uint32_t ea = 0, v = m68_ea_rd(mode, r_lo, sz, &ea);
        if (om < 4) { v = (ST.d[r_hi] & v) & m68_mask(sz); m68_ea_wr_val(0, r_hi, sz, 0, v); }
        else { v = (v & ST.d[r_hi]) & m68_mask(sz); m68_ea_wr_val(mode, r_lo, sz, ea, v); }
        m68_set_nz(v, sz);
        break;
      }

      case 0xE: { // Shifts & Rotates
        int dir_l = (op & 0x0100u) != 0;
        if ((op & 0x00C0u) == 0x00C0u) { // Memory shift (16-bit, count=1)
          int type = (op >> 9) & 3;
          uint32_t ea = 0, v = m68_ea_rd(mode, r_lo, 2, &ea);
          v = m68_shift(type, dir_l, v, 1, 2);
          m68_ea_wr_val(mode, r_lo, 2, ea, v);
        } else { // Register shift
          int sz = sz_tab[(op >> 6) & 3];
          int type = (op >> 3) & 3;
          int cnt = (op & 0x0020u) ? (int)(ST.d[r_hi] & 63u) : (r_hi ? r_hi : 8);
          uint32_t v = m68_shift(type, dir_l, ST.d[r_lo], cnt, sz);
          m68_ea_wr_val(0, r_lo, sz, 0, v);
        }
        break;
      }

      default: // Line-A / Line-F: ignore
        break;
    }
  }
}

static void m68_call(uint32_t addr, uint32_t d0, int max_insns) {
  ST.d[0] = d0;
  ST.a[7] = SNDH_STACK_TOP;
  ST.a[7] -= 4u;
  m68_w32(ST.a[7], SNDH_RET_MAGIC);
  ST.pc = addr;
  ST.sr = 0x2700u;
  m68_run(max_insns);
}

static void m68_irq(uint32_t vec_addr) {
  uint32_t target = ((uint32_t)con_ram[vec_addr] << 24) | ((uint32_t)con_ram[vec_addr + 1u] << 16) |
                    ((uint32_t)con_ram[vec_addr + 2u] << 8) | con_ram[vec_addr + 3u];
  if (target < 0x100u || target >= ST.ram_sz) return;
  if (__builtin_expect(target + 16u <= SNDH_SRAM_SZ, 1)) {
    const uint8_t *p = con_ram + target;
    if (p[0] == 0x4Eu && p[1] == 0x73u) return; // bare RTE stub -> 0 cost!
    // Fast-path #1 (maxYMiser Sinus-SID / SID-Voice / Sync-Buzzer):
    //   21 fc [reg] 00 [val] xx 88 00  |  31 fc [hi] [lo] [vec+2]  |  4e 73
    if (p[0] == 0x21u && p[1] == 0xFCu && p[6] == 0x88u && p[7] == 0x00u) {
      if (p[8] == 0x31u && p[9] == 0xFCu && p[12] == (uint8_t)(vec_addr >> 8) &&
          p[13] == (uint8_t)(vec_addr + 2u) && p[14] == 0x4Eu && p[15] == 0x73u) {
        ST.ay_reg = p[2] & 0x0Fu;
        vgm_ay_write(&ST.ay, ST.ay_reg, p[4]);
        con_ram[vec_addr + 2u] = p[10];
        con_ram[vec_addr + 3u] = p[11];
        return;
      }
      // Fast-path #2 (double YM2149 reg write + vector update + RTE):
      if (target + 24u <= SNDH_SRAM_SZ && p[8] == 0x21u && p[9] == 0xFCu &&
          p[14] == 0x88u && p[15] == 0x00u && p[16] == 0x31u && p[17] == 0xFCu &&
          p[20] == (uint8_t)(vec_addr >> 8) && p[21] == (uint8_t)(vec_addr + 2u) &&
          p[22] == 0x4Eu && p[23] == 0x73u) {
        vgm_ay_write(&ST.ay, p[2] & 0x0Fu, p[4]);
        ST.ay_reg = p[10] & 0x0Fu;
        vgm_ay_write(&ST.ay, ST.ay_reg, p[12]);
        con_ram[vec_addr + 2u] = p[18];
        con_ram[vec_addr + 3u] = p[19];
        return;
      }
    }
    // Fast-path #3 (Jochen Hippel / Mad Max Timer-A Digidrum ISR, ~9.9 kHz):
    //   +00: 48 50 2f 00 41 fa [disp16] 06 a8 [inc32] 00 02 20 50 70 00 10 10 6a 0e
    //   +24: 51 f9 [addr32] 42 38 fa 19 60 00 00 0e
    //   +38: 11 fc 00 [reg] 88 00 11 fb 00 [tdisp] 88 02 20 1f 20 5f 02 38 00 df fa 0f 4e 73
    if (target + 62u <= SNDH_SRAM_SZ && p[0] == 0x48u && p[1] == 0x50u &&
        p[2] == 0x2Fu && p[3] == 0x00u && p[4] == 0x41u && p[5] == 0xFAu &&
        p[8] == 0x06u && p[9] == 0xA8u && p[14] == 0x00u && p[15] == 0x02u &&
        p[38] == 0x11u && p[39] == 0xFCu && p[42] == 0x88u && p[43] == 0x00u &&
        p[44] == 0x11u && p[45] == 0xFBu && p[48] == 0x88u && p[49] == 0x02u) {
      int16_t disp = (int16_t)(((uint16_t)p[6] << 8) | p[7]);
      uint32_t ptr_loc = (uint32_t)((int32_t)(target + 6u) + (int32_t)disp);
      if (ptr_loc + 6u <= SNDH_SRAM_SZ) {
        uint32_t inc = ((uint32_t)p[10] << 24) | ((uint32_t)p[11] << 16) | ((uint32_t)p[12] << 8) | p[13];
        uint32_t v2 = ((uint32_t)con_ram[ptr_loc + 2u] << 24) | ((uint32_t)con_ram[ptr_loc + 3u] << 16) |
                      ((uint32_t)con_ram[ptr_loc + 4u] << 8)  | con_ram[ptr_loc + 5u];
        v2 += inc;
        con_ram[ptr_loc + 2u] = (uint8_t)(v2 >> 24); con_ram[ptr_loc + 3u] = (uint8_t)(v2 >> 16);
        con_ram[ptr_loc + 4u] = (uint8_t)(v2 >> 8);  con_ram[ptr_loc + 5u] = (uint8_t)v2;
        uint32_t sptr = ((uint32_t)con_ram[ptr_loc] << 24) | ((uint32_t)con_ram[ptr_loc + 1u] << 16) |
                        ((uint32_t)con_ram[ptr_loc + 2u] << 8) | con_ram[ptr_loc + 3u];
        uint8_t sb = m68_r8(sptr);
        if (sb & 0x80u) {
          uint32_t faddr = ((uint32_t)p[26] << 24) | ((uint32_t)p[27] << 16) | ((uint32_t)p[28] << 8) | p[29];
          m68_w8(faddr, 0u);
          ST.mfp[0x19] = 0u;
          mfp_update_timers();
        } else {
          uint32_t tbl = (uint32_t)((int32_t)(target + 46u) + (int32_t)(int8_t)p[47] + (int32_t)sb);
          ST.ay_reg = p[41] & 0x0Fu;
          vgm_ay_write(&ST.ay, ST.ay_reg, m68_r8(tbl));
        }
        ST.mfp[0x0F] &= 0xDFu;
        return;
      }
    }
  } else if (m68_r16(target) == 0x4E73u) {
    return;
  }
  ST.a[7] = SNDH_STACK_TOP;
  ST.a[7] -= 4u; m68_w32(ST.a[7], SNDH_RET_MAGIC);
  ST.a[7] -= 2u; m68_w16(ST.a[7], 0x2700u);
  ST.pc = target;
  ST.sr = 0x2700u;
  m68_run(4000);
}

static void sndh_zero32(uint8_t *dst, uint32_t bytes) {
  uint32_t *w = (uint32_t *)dst;
  uint32_t n = bytes >> 2;
  for (uint32_t i = 0; i < n; i++) w[i] = 0;
}

static int sndh_parse_dec(const uint8_t *p, uint32_t max_n) {
  int v = 0, any = 0;
  for (uint32_t i = 0; i < max_n; i++) {
    if (p[i] < '0' || p[i] > '9') break;
    v = v * 10 + (p[i] - '0');
    any = 1;
  }
  return any ? v : 0;
}

static void sndh_cpy_str(char *dst, int cap, const uint8_t *src, uint32_t max_n) {
  int o = 0;
  for (uint32_t i = 0; i < max_n && src[i] && o < cap - 1; i++) {
    uint8_t c = src[i];
    if (c >= 0x20u && c < 0x7Fu) dst[o++] = (char)c;
  }
  while (o > 0 && dst[o - 1] == ' ') o--;
  dst[o] = 0;
}

static int sndh_start(const uint8_t *raw, uint32_t size, char *title, int title_cap, char *err, int err_cap) {
  (void)err_cap;
  if (!raw || size < 16u) { strcpy(err, "SNDH: file too small"); return -1; }

  uint8_t *sdram_buf = (uint8_t *)(uintptr_t)CON_UNP_BASE;
  const uint8_t *img = raw;
  uint32_t img_sz = size;

  // Unpack Pack-Ice 2.4 if packed ("ICE!" or "Ice!")
  if ((memcmp(raw, "ICE!", 4) == 0 || memcmp(raw, "Ice!", 4) == 0)) {
    // Unpack into upper half of CON_UNP_BASE scratch first (+512 KB) so M68K RAM stays clean
    uint8_t *unp = sdram_buf + 0x100000u;
    int32_t usz = ice_unpack(unp, 512u * 1024u, raw, size);
    if (usz < 24) { strcpy(err, "SNDH: ICE unpack failed"); return -1; }
    img = unp;
    img_sz = (uint32_t)usz;
  }

  if (img_sz < 16u || memcmp(img + 12, "SNDH", 4) != 0) {
    strcpy(err, "SNDH: bad header");
    return -1;
  }

  memset(&ST, 0, sizeof(ST));
  ST.nsubsongs = 1;
  ST.cur_subsong = 0;
  ST.tick_hz = 50;
  ST.is_ste = 1; // default STE for pre-2.2 SNDH without FLAG tag

  // Parse SNDH tags (starting at offset 16 until "HDNS")
  char t_title[48] = {0}, t_comm[36] = {0};
  uint32_t p = 16u;
  uint32_t limit = img_sz < 0x400u ? img_sz : 0x400u;
  while (p + 2u <= limit) {
    if (p + 4u <= limit && memcmp(img + p, "HDNS", 4) == 0) break;
    if (img[p] == 0) { p++; continue; }
    if (p + 4u <= limit && memcmp(img + p, "TITL", 4) == 0) {
      p += 4u; sndh_cpy_str(t_title, sizeof(t_title), img + p, limit - p);
      while (p < limit && img[p]) p++;
    } else if (p + 4u <= limit && memcmp(img + p, "COMM", 4) == 0) {
      p += 4u; sndh_cpy_str(t_comm, sizeof(t_comm), img + p, limit - p);
      while (p < limit && img[p]) p++;
    } else if (p + 4u <= limit && memcmp(img + p, "CONV", 4) == 0) {
      p += 4u; while (p < limit && img[p]) p++;
    } else if (p + 4u <= limit && memcmp(img + p, "RIPP", 4) == 0) {
      p += 4u; while (p < limit && img[p]) p++;
    } else if (p + 4u <= limit && memcmp(img + p, "YEAR", 4) == 0) {
      p += 4u; while (p < limit && img[p]) p++;
    } else if (p + 4u <= limit && memcmp(img + p, "FLAG", 4) == 0) {
      // SNDH 2.2 FLAG tag: "FLAG~<flags>\0" (global) or "FLAG<be16 offs...><flag strs>"
      uint32_t fbase = p;
      p += 4u;
      int has_ste = 0;
      if (p < limit && img[p] == '~') {
        p++;
        while (p < limit && img[p]) {
          if (img[p] == 'e' || img[p] == 'E' || img[p] == 'l' || img[p] == 'L') has_ste = 1;
          p++;
        }
      } else {
        uint32_t tab_n = ST.nsubsongs ? (uint32_t)ST.nsubsongs : 1u;
        for (uint32_t s = 0; s < tab_n && p + 2u <= limit; s++) {
          uint32_t off = ((uint32_t)img[p] << 8) | img[p + 1u];
          p += 2u;
          uint32_t fp = fbase + off;
          while (fp < limit && img[fp]) {
            if (img[fp] == 'e' || img[fp] == 'E' || img[fp] == 'l' || img[fp] == 'L') has_ste = 1;
            fp++;
          }
          if (fp >= p) p = fp + 1u;
        }
      }
      ST.is_ste = (uint8_t)has_ste;
    } else if (p + 4u <= limit && memcmp(img + p, "TIME", 4) == 0) {
      p += 4u + (uint32_t)ST.nsubsongs * 2u;
    } else if (img[p] == '#' && img[p + 1] == '#') {
      int n = sndh_parse_dec(img + p + 2u, 2);
      if (n >= 1 && n <= 99) ST.nsubsongs = (uint8_t)n;
      p += 4u;
    } else if (img[p] == '!' && img[p + 1] == '#') {
      int d = sndh_parse_dec(img + p + 2u, 2);
      if (d >= 1 && d <= ST.nsubsongs) ST.cur_subsong = (uint8_t)(d - 1);
      p += 4u;
    } else if ((img[p] == 'T' && (img[p + 1] == 'C' || img[p + 1] == 'A' || img[p + 1] == 'B' || img[p + 1] == 'D')) ||
               (img[p] == '!' && img[p + 1] == 'V')) {
      int hz = sndh_parse_dec(img + p + 2u, 4);
      if (hz >= 20 && hz <= 400) ST.tick_hz = (uint16_t)hz;
      p += 2u;
      while (p < limit && img[p] >= '0' && img[p] <= '9') p++;
    } else {
      p++;
    }
  }

  if (con_req_subsong >= 0 && con_req_subsong < (int)ST.nsubsongs) {
    ST.cur_subsong = (uint8_t)con_req_subsong;
  }

  // Hybrid memory layout: lower 64 KB (0x000000..0x00FFFF: vectors, 6 KB stack, driver code & ISRs)
  // ALWAYS lives in zero-wait-state SRAM (con_ram)! Tunes > 24 KB seamlessly extend into 1 MB SDRAM.
  sndh_zero32(con_ram, SNDH_SRAM_SZ);
  ST.sdram = sdram_buf;
  if (img_sz <= 24576u) {
    ST.ram_sz = SNDH_SRAM_SZ;
    ST.heap_ptr = (SNDH_LOAD_ADDR + img_sz + 0x1000u + 15u) & ~15u;
  } else {
    ST.ram_sz = SNDH_RAM_MAX;
    uint32_t clear_end = (SNDH_LOAD_ADDR + img_sz + 65536u + 3u) & ~3u;
    if (clear_end > ST.ram_sz) clear_end = ST.ram_sz;
    if (clear_end > SNDH_SRAM_SZ) sndh_zero32(ST.sdram + SNDH_SRAM_SZ, clear_end - SNDH_SRAM_SZ);
    ST.heap_ptr = (SNDH_LOAD_ADDR + img_sz + 0x10000u + 15u) & ~15u;
    if (ST.heap_ptr < SNDH_SRAM_SZ) ST.heap_ptr = SNDH_SRAM_SZ;
  }
  if (SNDH_LOAD_ADDR + img_sz > ST.ram_sz) img_sz = ST.ram_sz - SNDH_LOAD_ADDR;
  // Split image across con_ram (0x2000..0xFFFF) and ST.sdram (0x10000+)
  uint32_t sram_avail = SNDH_SRAM_SZ - SNDH_LOAD_ADDR;
  uint32_t lo_copy = (img_sz < sram_avail) ? img_sz : sram_avail;
  memcpy(con_ram + SNDH_LOAD_ADDR, img, lo_copy);
  if (img_sz > lo_copy) memcpy(ST.sdram + SNDH_SRAM_SZ, img + lo_copy, img_sz - lo_copy);

  // Install Atari ST / STE TOS Cookie Jar at $0800 (pointer at _p_cookies = $05A0):
  //   STE: '_MCH'=0x00010000, '_SND'=3 (YM+DMA); plain ST (YM-only FLAG): '_MCH'=0, '_SND'=1 (YM only!)
  m68_w32(0x05A0u, 0x00000800u);
  m68_w32(0x0800u, 0x5F4D4348u); m68_w32(0x0804u, ST.is_ste ? 0x00010000u : 0x00000000u);
  m68_w32(0x0808u, 0x5F534E44u); m68_w32(0x080Cu, ST.is_ste ? 0x00000003u : 0x00000001u);
  m68_w32(0x0810u, 0x00000000u); m68_w32(0x0814u, 0x00000000u);

  // Init YM2149F @ 2.000 MHz (Atari ST exact unipolar mono clock!)
  vgm_ay_init(&ST.ay, 2000000u);
  ST.ay.ym2149_mono = 1u;
  ST.ay_reg = 0;
  ste_dma_update_step();

  ST.load_addr = SNDH_LOAD_ADDR;
  ST.init_addr = SNDH_LOAD_ADDR + 0u;
  ST.play_addr = SNDH_LOAD_ADDR + 8u;

  // Call SNDH init(d0 = 1-based subsong)
  m68_call(ST.init_addr, (uint32_t)ST.cur_subsong + 1u, SNDH_INIT_INSNS);

  uint64_t spt = ((uint64_t)CON_SR << 16) / (uint64_t)ST.tick_hz;
  ST.spt_q16 = (uint32_t)spt;
  ST.wait_samps = 0;
  ST.max_samps = CON_SR * 180u;
  ST.active = 1;

  // Format title "Composer - Title"
  int o = 0;
  if (t_comm[0]) {
    for (int i = 0; t_comm[i] && o < title_cap - 1; i++) title[o++] = t_comm[i];
    if (t_title[0] && o + 3 < title_cap) { title[o++] = ' '; title[o++] = '-'; title[o++] = ' '; }
  }
  for (int i = 0; t_title[i] && o < title_cap - 1; i++) title[o++] = t_title[i];
  title[o] = 0;
  if (!title[0]) {
    const char *lbl = "Atari ST SNDH";
    int i = 0;
    for (; lbl[i] && i < title_cap - 1; i++) title[i] = lbl[i];
    title[i] = 0;
  }
  return 0;
}

static int sndh_render(int32_t *bl, int32_t *br, int n) {
  if (!ST.active) return 1;
  int done = 0;
  while (done < n && ST.active) {
    if (ST.wait_samps <= 0) {
      // Update Atari ST TOS timers (_frclock @ $466, _hz_200 @ $4BA)
      ST.tick_cnt++;
      m68_w32(0x0466u, ST.tick_cnt);
      m68_w32(0x04BAu, ST.tick_cnt * 4u);
      m68_call(ST.play_addr, 0, SNDH_PLAY_INSNS);
      uint64_t acc = (uint64_t)ST.samp_acc + ST.spt_q16;
      ST.wait_samps += (int32_t)(acc >> 16);
      ST.samp_acc = (uint32_t)(acc & 0xFFFFu);
    }
    int k = n - done;
    if (k > ST.wait_samps) k = ST.wait_samps;
    if (k <= 0) k = 1;

    // Check if any MFP Timer A/B/D is actively driving YM2149 digidrums / SID-voice
    static const uint32_t mfp_vec[3] = { 0x0134u, 0x0120u, 0x0110u };
    int any_tmr = 0;
    for (int t = 0; t < 3; t++) {
      if (ST.mfp_hz_q8[t] > 0) {
        uint32_t tv = m68_r32(mfp_vec[t]);
        if (tv >= 0x100u && tv < ST.ram_sz && m68_r16(tv) != 0x4E73u) { any_tmr = 1; break; }
      }
    }
    if (!any_tmr) {
      vgm_ay_render(&ST.ay, bl + done, br + done, k);
    } else {
      for (int i = 0; i < k; i++) {
        for (int t = 0; t < 3; t++) {
          uint32_t hz = ST.mfp_hz_q8[t];
          if (!hz) continue;
          ST.mfp_acc[t] += hz;
          for (int lim = 0; lim < 2 && ST.mfp_acc[t] >= (CON_SR << 8); lim++) {
            ST.mfp_acc[t] -= (CON_SR << 8);
            m68_irq(mfp_vec[t]);
          }
        }
        vgm_ay_step(&ST.ay, &bl[done + i], &br[done + i]);
      }
    }

    // Optional Atari STE 8-bit DMA audio mixing
    if ((ST.dma_ctrl & 1u) && ST.dma_end > ST.dma_start && ST.dma_step_q12 > 0) {
      int mono = (ST.dma_mode & 0x80u) != 0;
      uint32_t step = ST.dma_step_q12 * (mono ? 1u : 2u);
      for (int i = 0; i < k; i++) {
        uint32_t idx = ST.dma_pos_q12 >> 12;
        if (!mono) idx &= ~1u;
        if (idx >= ST.dma_end) {
          if (ST.dma_ctrl & 2u) { ST.dma_pos_q12 = ST.dma_start << 12; idx = ST.dma_start; }
          else { ST.dma_ctrl &= (uint8_t)~1u; break; }
        }
        int32_t dl = (int32_t)(int8_t)m68_r8(idx) << 6;
        int32_t dr = mono ? dl : ((int32_t)(int8_t)m68_r8(idx + 1u) << 6);
        bl[done + i] += dl;
        br[done + i] += dr;
        ST.dma_pos_q12 += step;
      }
    }

    for (int i = 0; i < k; i++) {
      int32_t xl = bl[done + i], xr = br[done + i];
      ST.dc_hl = xl - ST.dc_pl + ((ST.dc_hl * 509) >> 9);
      ST.dc_hr = xr - ST.dc_pr + ((ST.dc_hr * 509) >> 9);
      ST.dc_pl = xl; ST.dc_pr = xr;
      bl[done + i] = ST.dc_hl;
      br[done + i] = ST.dc_hr;
    }

    ST.wait_samps -= k;
    ST.total_samps += (uint32_t)k;
    done += k;
    if (ST.total_samps >= ST.max_samps) { ST.active = 0; break; }
  }
  return !ST.active;
}

static void sndh_stop(void) { ST.active = 0; }

static void sndh_info(fmt_info_t *o) {
  o->channels = ST.dma_used ? 4 : 3;
  o->samples = ST.nsubsongs;
  o->order = ST.cur_subsong;
  o->pattern = (int)(ST.tick_cnt / 64u);
  o->row = (int)(ST.tick_cnt & 63u);
  o->song_len = (int)(ST.max_samps / (CON_SR * 2u));
  o->speed = 1;
  o->bpm = ST.tick_hz;
}

static void sndh_vu(uint8_t *vu, int max_ch) {
  for (int i = 0; i < 3 && i < max_ch; i++) vu[i] = ST.ay.vu[i];
  if (ST.dma_used && max_ch > 3) vu[3] = (ST.dma_ctrl & 1u) ? 160u : 0u;
}

static int sndh_pos(uint32_t *cur, uint32_t *tot) {
  *cur = ST.total_samps / CON_SR;
  *tot = ST.max_samps / CON_SR;
  return 1;
}

static int sndh_subsong(int *cur0, int *tot) {
  *cur0 = (int)ST.cur_subsong;
  *tot  = (int)(ST.nsubsongs ? ST.nsubsongs : 1u);
  return (*tot > 1);
}

const con_backend_t con_be_sndh = {
  sndh_start, sndh_render, sndh_stop, sndh_info, sndh_vu, sndh_pos, sndh_subsong
};

// ============================================================================
// SC68 Container Loader (Atari ST / STE 68000 + YM2149F + MFP + STE DMA)
// Supports uncompressed, gzip (0x1F 0x8B), and Pack-Ice (ICE!) .sc68 files,
// multi-subsong tracks, 21 built-in Atari ST 68k replays + /sc68/replay/*.bin.
// ============================================================================
#include "sc68_replays.h"
#include "fs.h"

extern size_t libxmp_tinfl_decompress_mem_to_mem(void *pOut_buf, size_t out_buf_len,
                                                 const void *pSrc_buf, size_t src_buf_len, int flags);

static uint32_t sc68_le32(const uint8_t *p) {
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static int sc68_ieq_name(const char *a, const char *b) {
  while (*a && *b) {
    char ca = (*a >= 'A' && *a <= 'Z') ? (char)(*a + 32) : *a;
    char cb = (*b >= 'A' && *b <= 'Z') ? (char)(*b + 32) : *b;
    if (ca != cb) return 0;
    a++; b++;
  }
  // Allow optional ".bin" suffix on either side
  if (*a == 0 && *b == 0) return 1;
  if (*a == '.' && (a[1] == 'b' || a[1] == 'B') && (a[2] == 'i' || a[2] == 'I') && (a[3] == 'n' || a[3] == 'N') && a[4] == 0 && *b == 0) return 1;
  return 0;
}

static uint32_t sc68_gunzip(const uint8_t *src, uint32_t slen, uint8_t *dst, uint32_t dcap) {
  if (slen < 18u || src[0] != 0x1Fu || src[1] != 0x8Bu || src[2] != 8u) return 0;
  uint8_t flg = src[3];
  uint32_t pos = 10u;
  if (flg & 4u) { // FEXTRA
    if (pos + 2u > slen) return 0;
    uint16_t xl = (uint16_t)(src[pos] | ((uint16_t)src[pos + 1u] << 8));
    pos += 2u + xl;
  }
  if (flg & 8u) { while (pos < slen && src[pos]) pos++; pos++; }   // FNAME
  if (flg & 16u) { while (pos < slen && src[pos]) pos++; pos++; }  // FCOMMENT
  if (flg & 2u) pos += 2u;                                         // FHCRC
  if (pos >= slen - 8u) return 0;
  size_t got = libxmp_tinfl_decompress_mem_to_mem(dst, dcap, src + pos, slen - pos - 8u, 0);
  if (got == (size_t)(-1) || got == 0) return 0;
  return (uint32_t)got;
}

static void sc68_put_ram(uint32_t addr, const uint8_t *src, uint32_t len) {
  for (uint32_t i = 0; i < len && addr + i < ST.ram_sz; i++) {
    uint32_t a = addr + i;
    if (a < SNDH_SRAM_SZ) con_ram[a] = src[i];
    else ST.sdram[a] = src[i];
  }
}

typedef struct {
  const uint8_t *data;
  uint32_t datasz;
  const char *name;
  const char *author;
  const char *replay;
  uint32_t d0, a0, frq, time_s, frames;
  uint8_t  ym, ste, amiga;
} sc68_trk_t;

static int sc68_start(const uint8_t *raw, uint32_t size, char *title, int title_cap, char *err, int err_cap) {
  if (!raw || size < 16u) { strcpy(err, "SC68: file too small"); return -1; }

  uint8_t *sdram_buf = (uint8_t *)(uintptr_t)CON_UNP_BASE;
  uint8_t *unp_buf   = sdram_buf + 0x100000u; // +1 MB scratch (above 1 MB 68k RAM)
  const uint8_t *img = raw;
  uint32_t img_sz = size;

  // Unwrap gzip or Pack-Ice outer compression (up to 2 passes)
  for (int pass = 0; pass < 2; pass++) {
    if (img_sz >= 18u && img[0] == 0x1Fu && img[1] == 0x8Bu) {
      uint8_t *dst = unp_buf + (pass ? 0x100000u : 0u);
      uint32_t got = sc68_gunzip(img, img_sz, dst, 512u * 1024u);
      if (got < 16u) { strcpy(err, "SC68: gzip unpack failed"); return -1; }
      img = dst; img_sz = got;
    } else if (img_sz >= 16u && (memcmp(img, "ICE!", 4) == 0 || memcmp(img, "Ice!", 4) == 0)) {
      uint8_t *dst = unp_buf + (pass ? 0x100000u : 0u);
      int32_t got = ice_unpack(dst, 512u * 1024u, img, img_sz);
      if (got < 16) { strcpy(err, "SC68: ICE unpack failed"); return -1; }
      img = dst; img_sz = (uint32_t)got;
    } else break;
  }

  // Fallback: raw SNDH inside .sc68
  if (img_sz >= 16u && memcmp(img + 12, "SNDH", 4) == 0) {
    return sndh_start(img, img_sz, title, title_cap, err, err_cap);
  }

  static const char idstr[] = "SC68 Music-file / (c) (BeN)jamin Gerard / SasHipA-Dev  ";
  const uint32_t idlen = (uint32_t)sizeof(idstr); // 56 incl. NUL
  if (img_sz < idlen + 8u || memcmp(img, idstr, idlen) != 0 || memcmp(img + idlen, "SC68", 4) != 0) {
    strcpy(err, "SC68: bad header");
    return -1;
  }

  uint32_t base_sz = sc68_le32(img + idlen + 4u);
  uint32_t p = idlen + 8u;
  uint32_t end = p + (base_sz > 8u ? (base_sz - 8u) : 0u);
  if (end > img_sz) end = img_sz;

  sc68_trk_t trks[64];
  memset(trks, 0, sizeof(trks));
  int ntrk = 0, def_trk = 0;
  const char *disk_name = NULL;

  while (p + 8u <= end) {
    if (img[p] != 'S' || img[p + 1u] != 'C') break;
    char c2 = (char)img[p + 2u], c3 = (char)img[p + 3u];
    uint32_t csz = sc68_le32(img + p + 4u);
    p += 8u;
    if (p + csz > end) csz = end - p;
    const uint8_t *cp = img + p;

    if (c2 == 'E' && c3 == 'F') break;
    else if (c2 == 'F' && c3 == 'N' && csz > 0) disk_name = (const char *)cp;
    else if (c2 == 'D' && c3 == 'F' && csz >= 4u) def_trk = (int)sc68_le32(cp);
    else if (c2 == 'M' && c3 == 'U') {
      if (ntrk >= 64) break;
      sc68_trk_t *t = &trks[ntrk++];
      t->frq = 50u; t->ym = 1;
      t->d0 = (uint32_t)ntrk; // SC68 default D0 = 1-based track index
    } else if (ntrk > 0) {
      sc68_trk_t *t = &trks[ntrk - 1];
      if (c2 == 'M' && c3 == 'N' && csz > 0) t->name = (const char *)cp;
      else if (c2 == 'A' && c3 == 'N' && csz > 0) t->author = (const char *)cp;
      else if (c2 == 'R' && c3 == 'E' && csz > 0) t->replay = (const char *)cp;
      else if (c2 == 'D' && c3 == '0' && csz >= 4u) t->d0 = sc68_le32(cp);
      else if (c2 == 'A' && c3 == 'T' && csz >= 4u) t->a0 = sc68_le32(cp);
      else if (c2 == 'T' && c3 == 'I' && csz >= 4u) t->time_s = sc68_le32(cp);
      else if (c2 == 'F' && c3 == 'R' && csz >= 4u) t->frames = sc68_le32(cp);
      else if (c2 == 'F' && c3 == 'Q' && csz >= 4u) { uint32_t f = sc68_le32(cp); if (f >= 10 && f <= 400) t->frq = f; }
      else if (c2 == 'T' && c3 == 'Y' && csz >= 4u) {
        uint32_t f = sc68_le32(cp);
        t->ym    = (f & 1u) ? 1u : 0u;
        t->ste   = (f & 2u) ? 1u : 0u;
        t->amiga = (f & 4u) ? 1u : 0u;
      } else if (c2 == 'D' && c3 == 'A' && csz > 0) {
        t->data = cp; t->datasz = csz;
      }
    }
    p += csz;
  }

  if (ntrk <= 0) { strcpy(err, "SC68: no tracks"); return -1; }

  // Inherit shared fields (data, replay, a0, author, flags) across subsongs per SC68 spec
  for (int i = 1; i < ntrk; i++) {
    if (!trks[i].data)   { trks[i].data = trks[i - 1].data; trks[i].datasz = trks[i - 1].datasz; }
    if (!trks[i].replay) trks[i].replay = trks[i - 1].replay;
    if (!trks[i].a0)     trks[i].a0 = trks[i - 1].a0;
    if (!trks[i].author) trks[i].author = trks[i - 1].author;
    if (!trks[i].ym && !trks[i].ste && !trks[i].amiga) {
      trks[i].ym = trks[i - 1].ym; trks[i].ste = trks[i - 1].ste; trks[i].amiga = trks[i - 1].amiga;
    }
  }

  int sub = (con_req_subsong >= 0 && con_req_subsong < ntrk) ? con_req_subsong :
            (def_trk >= 0 && def_trk < ntrk ? def_trk : 0);
  const sc68_trk_t *t = &trks[sub];
  if (!t->data || t->datasz == 0) { strcpy(err, "SC68: empty track data"); return -1; }
  if (t->amiga && !t->ym && !t->ste) { strcpy(err, "SC68: Amiga Paula track unsupported"); return -1; }

  // Locate external 68k replay if specified
  const uint8_t *rep_data = NULL;
  uint32_t rep_sz = 0;
  uint8_t *sd_rep_buf = sdram_buf + 0x280000u;
  if (t->replay && t->replay[0]) {
    for (int i = 0; sc68_builtin_replays[i].name; i++) {
      if (sc68_ieq_name(t->replay, sc68_builtin_replays[i].name)) {
        rep_data = sc68_builtin_replays[i].data;
        rep_sz   = sc68_builtin_replays[i].size;
        break;
      }
    }
    if (!rep_data) {
      // Optional SD2 lookup: /sc68/replay/<name>.bin
      char rpath[96] = "/sc68/replay/";
      int o = 13;
      for (int i = 0; t->replay[i] && o < 88; i++) rpath[o++] = t->replay[i];
      rpath[o] = 0;
      if (!strstr(rpath, ".bin") && !strstr(rpath, ".BIN")) strcat(rpath, ".bin");
      FIL f;
      if (fs_open(rpath, &f) == 0) {
        uint32_t fsz = (uint32_t)f_size(&f);
        if (fsz > 0 && fsz <= 65536u) {
          UINT got = 0;
          if (f_read(&f, sd_rep_buf, fsz, &got) == FR_OK && got == fsz) {
            rep_data = sd_rep_buf; rep_sz = fsz;
          }
        }
        f_close(&f);
      }
    }
    if (!rep_data) {
      strcpy(err, "SC68: missing replay ");
      int o = (int)strlen(err);
      for (int i = 0; t->replay[i] && o < err_cap - 1; i++) err[o++] = t->replay[i];
      err[o] = 0;
      return -1;
    }
  }

  // Initialize Atari ST / STE 68000 + YM2149F + MFP + STE DMA engine
  memset(&ST, 0, sizeof(ST));
  ST.nsubsongs   = (uint8_t)ntrk;
  ST.cur_subsong = (uint8_t)sub;
  ST.tick_hz     = (uint16_t)(t->frq ? t->frq : 50u);
  ST.is_ste      = t->ste ? 1u : 0u;

  uint32_t playaddr = t->a0 ? t->a0 : 0x8000u;
  if (playaddr < 0x1000u || playaddr >= SNDH_RAM_MAX - 0x4000u) playaddr = 0x8000u;
  // Keep position-independent SC68 tunes (32..44 KB) inside zero-wait-state 64 KB SRAM!
  if (!t->a0 && playaddr + ((rep_sz + 1u) & ~1u) + t->datasz + 4096u > SNDH_SRAM_SZ &&
      0x4000u + ((rep_sz + 1u) & ~1u) + t->datasz + 4096u <= SNDH_SRAM_SZ) {
    playaddr = 0x4000u;
  }
  uint32_t data_addr = playaddr + ((rep_sz + 1u) & ~1u);
  uint32_t total_end = data_addr + t->datasz;

  sndh_zero32(con_ram, SNDH_SRAM_SZ);
  ST.sdram = sdram_buf;
  if (total_end + 4096u <= SNDH_SRAM_SZ) {
    ST.ram_sz = SNDH_SRAM_SZ;
    ST.heap_ptr = (total_end + 0x1000u + 15u) & ~15u;
  } else {
    ST.ram_sz = SNDH_RAM_MAX;
    uint32_t clear_end = (total_end + 65536u + 3u) & ~3u;
    if (clear_end > ST.ram_sz) clear_end = ST.ram_sz;
    if (clear_end > SNDH_SRAM_SZ) sndh_zero32(ST.sdram + SNDH_SRAM_SZ, clear_end - SNDH_SRAM_SZ);
    ST.heap_ptr = (total_end + 0x10000u + 15u) & ~15u;
    if (ST.heap_ptr < SNDH_SRAM_SZ) ST.heap_ptr = SNDH_SRAM_SZ;
  }

  // SC68 exception stubs (RTE at $0000, Zound Dragger $41A = 0x0010, TOS Cookie Jar)
  con_ram[0] = 0x4Eu; con_ram[1] = 0x73u;
  con_ram[0x41Au] = 0x00u; con_ram[0x41Bu] = 0x10u;
  m68_w32(0x05A0u, 0x00000800u);
  m68_w32(0x0800u, 0x5F4D4348u); m68_w32(0x0804u, ST.is_ste ? 0x00010000u : 0x00000000u);
  m68_w32(0x0808u, 0x5F534E44u); m68_w32(0x080Cu, ST.is_ste ? 0x00000003u : 0x00000001u);
  m68_w32(0x0810u, 0x00000000u); m68_w32(0x0814u, 0x00000000u);

  if (rep_data && rep_sz > 0) sc68_put_ram(playaddr, rep_data, rep_sz);
  sc68_put_ram(data_addr, t->data, t->datasz);

  vgm_ay_init(&ST.ay, 2000000u);
  ST.ay.ym2149_mono = 1u;
  ST.ay_reg = 0;
  ste_dma_update_step();

  ST.load_addr = playaddr;
  ST.init_addr = playaddr + 0u;
  ST.play_addr = playaddr + 8u;

  // SC68 68k INIT convention: D0=track.d0, D1=!ste, D2=datasz, A0=data_addr, JSR playaddr
  ST.d[1] = ST.is_ste ? 0u : 1u;
  ST.d[2] = t->datasz;
  ST.a[0] = data_addr;
  m68_call(ST.init_addr, t->d0, SNDH_INIT_INSNS);

  uint64_t spt = ((uint64_t)CON_SR << 16) / (uint64_t)ST.tick_hz;
  ST.spt_q16 = (uint32_t)spt;
  ST.wait_samps = 0;
  uint32_t dur_s = t->time_s ? t->time_s : (t->frames ? (t->frames / ST.tick_hz) : 180u);
  if (dur_s < 5u) dur_s = 180u;
  ST.max_samps = CON_SR * dur_s;
  ST.active = 1;

  // Format title "Author - Track" (fallback disk_name)
  int o = 0;
  if (t->author && t->author[0]) {
    for (int i = 0; t->author[i] && o < title_cap - 1; i++) {
      uint8_t c = (uint8_t)t->author[i];
      if (c >= 0x20u && c < 0x7Fu) title[o++] = (char)c;
    }
    if ((t->name || disk_name) && o + 3 < title_cap) { title[o++] = ' '; title[o++] = '-'; title[o++] = ' '; }
  }
  const char *tn = (t->name && t->name[0]) ? t->name : (disk_name ? disk_name : "Atari ST SC68");
  for (int i = 0; tn[i] && o < title_cap - 1; i++) {
    uint8_t c = (uint8_t)tn[i];
    if (c >= 0x20u && c < 0x7Fu) title[o++] = (char)c;
  }
  title[o] = 0;
  return 0;
}

const con_backend_t con_be_sc68 = {
  sc68_start, sndh_render, sndh_stop, sndh_info, sndh_vu, sndh_pos, sndh_subsong
};
