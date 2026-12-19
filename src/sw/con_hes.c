// PC Engine / TurboGrafx-16 (.hes) console backend:
// Hudson HuC6280 CPU (65C02 + MPR0..7 + block transfers + bit ops + Timer/IRQ1)
// + existing 6-channel stereo wavetable/noise/DDA HuC6280 PSG (vgm_huc_t).
#include <string.h>
#include <stdint.h>
#include "con_fpga.h"
#include "vgm_chips.h"

#define HES_CPU_HZ      7159090u
#define HES_FRAME_CYC   119318   // 60 Hz frame at 7.16 MHz
#define HES_FRAME_SAMPS 400u     // 60 Hz at 24 kHz
#define HES_ROM_MAX     (1024u * 1024u)
#define HES_IDLE_ADDR   0x1FF0u

#define HP_C 0x01u
#define HP_Z 0x02u
#define HP_I 0x04u
#define HP_D 0x08u
#define HP_B 0x10u
#define HP_T 0x20u
#define HP_V 0x40u
#define HP_N 0x80u

static struct {
  uint8_t  a, x, y, s, p;
  uint16_t pc;
  int32_t  cycles;
} H;

static uint8_t   H_mpr[8];
static uint8_t   H_idle;
static uint16_t  H_spin_pc;
static uint8_t   H_spin_cnt;

static vgm_huc_t H_psg;
static uint8_t  *H_rom;        // flat physical ROM in upper SDRAM (CON_UNP_BASE, 1 MB zero-padded)
static uint8_t   H_rom_sram[65536]; // zero-wait-state SRAM mirror for first 64 KB of HES ROM (0 SDRAM misses!)
static uint32_t  H_rom_mask;
static const uint8_t *H_rd_ptr[8];
static const uint8_t *H_pc_ptr[8]; // non-NULL for all 8 banks (bank $FF -> con_ram+$E000 idle stub page)
static uint8_t       *H_wr_ptr[8];
static uint8_t   H_vu_peak[6];
static uint8_t   H_vdc_reg;
static uint8_t   H_irq_mask;   // $1402: bit1=IRQ1(VDC) disable, bit2=Timer disable
static uint8_t   H_irq_req;    // $1403: bit1=IRQ1, bit2=Timer
static uint8_t   H_tmr_reload, H_tmr_cnt, H_tmr_en;
static int32_t   H_tmr_cyc;
static uint8_t   H_dda_frames;
static uint32_t  H_frame_idx, H_total_frames, H_samp_left;
static int32_t   H_dc_pl, H_dc_pr, H_dc_hl, H_dc_hr;
static uint8_t   H_start_song;
static uint8_t   H_active;

static void hes_sync_mpr(int i) {
  uint8_t bank = H_mpr[i];
  if (bank == 0xF8u) {
    H_rd_ptr[i] = con_ram;
    H_pc_ptr[i] = con_ram;
    H_wr_ptr[i] = con_ram;
  } else if (bank == 0xFFu) {
    H_rd_ptr[i] = NULL;
    H_pc_ptr[i] = con_ram + 0xE000u;
    H_wr_ptr[i] = NULL;
  } else if (bank >= 0xF9u && bank <= 0xFBu) {
    uint8_t *p = con_ram + 0x2000u + (uint32_t)(bank - 0xF9u) * 0x2000u;
    H_rd_ptr[i] = p;
    H_pc_ptr[i] = p;
    H_wr_ptr[i] = p;
  } else {
    uint32_t phys = ((uint32_t)bank << 13) & H_rom_mask;
    const uint8_t *p = (phys < sizeof(H_rom_sram)) ? (H_rom_sram + phys) : (H_rom + phys);
    H_rd_ptr[i] = p;
    H_pc_ptr[i] = p;
    H_wr_ptr[i] = NULL;
  }
}

static uint16_t rd_le16(const uint8_t *p) { return (uint16_t)p[0] | ((uint16_t)p[1] << 8); }
static uint32_t rd_le32(const uint8_t *p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }

__attribute__((noinline))
static uint8_t hes_io_rd(uint16_t off) {
  if (off < 0x0400u) {
    // VDC status: bit 5 (VBlank) set on read of reg 0
    if ((off & 3u) == 0u) { H_irq_req &= (uint8_t)~0x02u; return 0x20u; }
    return 0;
  }
  if (off >= 0x0C00u && off < 0x1000u) return (off & 1u) ? H_tmr_en : H_tmr_cnt;
  if (off >= 0x1400u && off < 0x1800u) {
    if ((off & 3u) == 2u) return H_irq_mask;
    if ((off & 3u) == 3u) return H_irq_req;
    return 0;
  }
  if (off >= 0x1FF0u) return con_ram[0xE000u + off]; // idle trampoline stub ($FFF0..$FFFF)
  return 0xFFu;
}

__attribute__((noinline))
static void hes_io_wr(uint16_t off, uint8_t v) {
  H_spin_cnt = 0;
  if (off < 0x0400u) {
    if ((off & 3u) == 0u) H_vdc_reg = v & 0x1Fu;
    return;
  }
  if (off >= 0x0800u && off < 0x0C00u) {
    uint8_t r = (uint8_t)(off & 0x0Fu);
    if (r == 6u && H_psg.sel < 6u && (H_psg.ctrl[H_psg.sel] & 0xC0u) == 0xC0u) H_dda_frames = 2u;
    vgm_huc_write(&H_psg, r, v);
    return;
  }
  if (off >= 0x0C00u && off < 0x1000u) {
    if ((off & 1u) == 0u) H_tmr_reload = v & 0x7Fu;
    else {
      uint8_t en = v & 1u;
      if (en && !H_tmr_en) { H_tmr_cnt = H_tmr_reload; H_tmr_cyc = 1024; }
      H_tmr_en = en;
    }
    return;
  }
  if (off >= 0x1400u && off < 0x1800u) {
    if ((off & 3u) == 2u) H_irq_mask = v & 7u;
    else if ((off & 3u) == 3u) H_irq_req &= (uint8_t)~0x04u; // ack Timer IRQ
    return;
  }
}

__attribute__((noinline))
static uint8_t h_rd(uint16_t addr) {
  const uint8_t *p = H_rd_ptr[addr >> 13];
  if (__builtin_expect(p != NULL, 1)) return p[addr & 0x1FFFu];
  return hes_io_rd(addr & 0x1FFFu);
}

__attribute__((noinline))
static void h_wr(uint16_t addr, uint8_t v) {
  int slot = addr >> 13;
  uint8_t *p = H_wr_ptr[slot];
  if (__builtin_expect(p != NULL, 1)) { p[addr & 0x1FFFu] = v; return; }
  if (H_mpr[slot] == 0xFFu) hes_io_wr(addr & 0x1FFFu, v);
}

__attribute__((noinline))
static uint16_t h_f16(uint16_t pc) {
  uint16_t off = pc & 0x1FFFu;
  const uint8_t *p = H_pc_ptr[pc >> 13];
  if (__builtin_expect(off != 0x1FFFu, 1))
    return (uint16_t)p[off] | ((uint16_t)p[off + 1u] << 8);
  uint16_t pc2 = (uint16_t)(pc + 1u);
  return (uint16_t)p[0x1FFFu] | ((uint16_t)H_pc_ptr[pc2 >> 13][0] << 8);
}

static inline void h_push(uint8_t v) { con_ram[0x0100u | H.s--] = v; }

__attribute__((noinline))
static void huc6280_run(int32_t target_cyc) {
  uint8_t  ra = H.a, rx = H.x, ry = H.y, rs = H.s, rp = H.p;
  uint16_t rpc = H.pc;
  int32_t  rcyc = H.cycles;
  uint8_t * const wram = con_ram;
  const uint8_t * const * const pcp = H_pc_ptr;

  #define RD(addr) h_rd((addr))
  #define WR(addr, val) h_wr((addr), (val))
  #define F8() ({ uint16_t _a = rpc++; pcp[_a >> 13][_a & 0x1FFFu]; })
  #define F16() ({ uint16_t _v = h_f16(rpc); rpc = (uint16_t)(rpc + 2u); _v; })
  #define PUSH(v) (wram[0x0100u | rs--] = (uint8_t)(v))
  #define POP()   (wram[0x0100u | ++rs])
  #define NZ(v)   do { uint8_t _nv = (v); rp = (uint8_t)((rp & ~(HP_N | HP_Z)) | (_nv & HP_N) | (_nv == 0 ? HP_Z : 0)); } while (0)
  #define IND()   ({ uint8_t _z = F8(); (uint16_t)wram[_z] | ((uint16_t)wram[(uint8_t)(_z + 1u)] << 8); })
  #define IZX()   ({ uint8_t _z = (uint8_t)(F8() + rx); (uint16_t)wram[_z] | ((uint16_t)wram[(uint8_t)(_z + 1u)] << 8); })
  #define IZY()   ({ uint8_t _z = F8(); uint16_t _b = (uint16_t)wram[_z] | ((uint16_t)wram[(uint8_t)(_z + 1u)] << 8); (uint16_t)(_b + ry); })

  while (rcyc < target_cyc) {
    // Check pending IRQs ONLY at event boundaries (Timer = $FFFA, IRQ1/VDC = $FFF8)
    if (H_irq_req && !(rp & HP_I)) {
      uint16_t vec = 0;
      if ((H_irq_req & 0x04u) && !(H_irq_mask & 0x04u)) { H_irq_req &= (uint8_t)~0x04u; vec = 0xFFFAu; }
      else if ((H_irq_req & 0x02u) && !(H_irq_mask & 0x02u)) { H_irq_req &= (uint8_t)~0x02u; vec = 0xFFF8u; }
      if (vec) {
        H_idle = 0; H_spin_cnt = 0;
        PUSH(rpc >> 8); PUSH(rpc); PUSH(rp & ~(HP_B | HP_T));
        rp = (uint8_t)((rp & ~(HP_D | HP_T)) | HP_I);
        rpc = (uint16_t)RD(vec) | ((uint16_t)RD((uint16_t)(vec + 1u)) << 8);
        rcyc += 8;
        if (H_tmr_en) H_tmr_cyc -= 8;
      }
    }

    if (H_idle) {
      int32_t step = target_cyc - rcyc;
      if (H_tmr_en && step > H_tmr_cyc) step = H_tmr_cyc;
      if (step < 8) step = 8;
      rcyc += step;
      if (H_tmr_en) {
        H_tmr_cyc -= step;
        while (H_tmr_cyc <= 0) {
          H_tmr_cyc += 1024;
          if (H_tmr_cnt == 0) { H_tmr_cnt = H_tmr_reload; H_irq_req |= 0x04u; }
          else H_tmr_cnt--;
        }
      }
      continue;
    }

    // Event-sliced tight inner loop: ZERO per-instruction IRQ / Idle / Timer overhead!
    int tmr_was_on = H_tmr_en;
    int32_t stop_cyc = target_cyc;
    if (tmr_was_on && rcyc + H_tmr_cyc < stop_cyc) stop_cyc = rcyc + H_tmr_cyc;
    if (stop_cyc > rcyc + 1024) stop_cyc = rcyc + 1024;
    int32_t run_start = rcyc;
    uint8_t t_flag = rp & HP_T;

    while (rcyc < stop_cyc) {
      uint8_t prev_t = t_flag;
      t_flag = 0;
      uint8_t op = F8();
      uint16_t a; uint8_t v, t, z;

      switch (op) {
        case 0xA9: ra = F8(); rcyc += 2; goto do_nz_a;
        case 0xA5: ra = wram[F8()]; rcyc += 4; goto do_nz_a;
        case 0xB5: ra = wram[(uint8_t)(F8() + rx)]; rcyc += 4; goto do_nz_a;
        case 0xAD: ra = RD(F16()); rcyc += 5; goto do_nz_a;
        case 0xBD: ra = RD((uint16_t)(F16() + rx)); rcyc += 5; goto do_nz_a;
        case 0xB9: ra = RD((uint16_t)(F16() + ry)); rcyc += 5; goto do_nz_a;
        case 0xB2: ra = RD(IND()); rcyc += 7; goto do_nz_a;
        case 0xA1: ra = RD(IZX()); rcyc += 7; goto do_nz_a;
        case 0xB1: ra = RD(IZY()); rcyc += 7; goto do_nz_a;

        case 0xA2: rx = F8(); rcyc += 2; goto do_nz_x;
        case 0xA6: rx = wram[F8()]; rcyc += 4; goto do_nz_x;
        case 0xB6: rx = wram[(uint8_t)(F8() + ry)]; rcyc += 4; goto do_nz_x;
        case 0xAE: rx = RD(F16()); rcyc += 5; goto do_nz_x;
        case 0xBE: rx = RD((uint16_t)(F16() + ry)); rcyc += 5; goto do_nz_x;

        case 0xA0: ry = F8(); rcyc += 2; goto do_nz_y;
        case 0xA4: ry = wram[F8()]; rcyc += 4; goto do_nz_y;
        case 0xB4: ry = wram[(uint8_t)(F8() + rx)]; rcyc += 4; goto do_nz_y;
        case 0xAC: ry = RD(F16()); rcyc += 5; goto do_nz_y;
        case 0xBC: ry = RD((uint16_t)(F16() + rx)); rcyc += 5; goto do_nz_y;

        case 0x85: wram[F8()] = ra; rcyc += 4; break;
        case 0x95: wram[(uint8_t)(F8() + rx)] = ra; rcyc += 4; break;
        case 0x8D: WR(F16(), ra); rcyc += 5; break;
        case 0x9D: WR((uint16_t)(F16() + rx), ra); rcyc += 5; break;
        case 0x99: WR((uint16_t)(F16() + ry), ra); rcyc += 5; break;
        case 0x92: WR(IND(), ra); rcyc += 7; break;
        case 0x81: WR(IZX(), ra); rcyc += 7; break;
        case 0x91: WR(IZY(), ra); rcyc += 7; break;

        case 0x86: wram[F8()] = rx; rcyc += 4; break;
        case 0x96: wram[(uint8_t)(F8() + ry)] = rx; rcyc += 4; break;
        case 0x8E: WR(F16(), rx); rcyc += 5; break;
        case 0x84: wram[F8()] = ry; rcyc += 4; break;
        case 0x94: wram[(uint8_t)(F8() + rx)] = ry; rcyc += 4; break;
        case 0x8C: WR(F16(), ry); rcyc += 5; break;

        case 0x64: wram[F8()] = 0; rcyc += 4; break;
        case 0x74: wram[(uint8_t)(F8() + rx)] = 0; rcyc += 4; break;
        case 0x9C: WR(F16(), 0); rcyc += 5; break;
        case 0x9E: WR((uint16_t)(F16() + rx), 0); rcyc += 5; break;

        case 0xAA: rx = ra; rcyc += 2; goto do_nz_x;
        case 0xA8: ry = ra; rcyc += 2; goto do_nz_y;
        case 0xBA: rx = rs; rcyc += 2; goto do_nz_x;
        case 0x8A: ra = rx; rcyc += 2; goto do_nz_a;
        case 0x9A: rs = rx; rcyc += 2; break;
        case 0x98: ra = ry; rcyc += 2; goto do_nz_a;
        case 0x02: t = rx; rx = ry; ry = t; rcyc += 3; break; // SXY
        case 0x22: t = ra; ra = rx; rx = t; rcyc += 3; break; // SAX
        case 0x42: t = ra; ra = ry; ry = t; rcyc += 3; break; // SAY
        case 0x62: ra = 0; rcyc += 2; break; // CLA
        case 0x82: rx = 0; rcyc += 2; break; // CLX
        case 0xC2: ry = 0; rcyc += 2; break; // CLY

        case 0x48: PUSH(ra); rcyc += 3; break;
        case 0x08: PUSH(rp | HP_B); rcyc += 3; break;
        case 0xDA: PUSH(rx); rcyc += 3; break;
        case 0x5A: PUSH(ry); rcyc += 3; break;
        case 0x68: ra = POP(); rcyc += 4; goto do_nz_a;
        case 0x28: rp = (uint8_t)(POP() & ~HP_B); rcyc += 4; if (H_irq_req && !(rp & HP_I)) goto slice_end; break;
        case 0xFA: rx = POP(); rcyc += 4; goto do_nz_x;
        case 0x7A: ry = POP(); rcyc += 4; goto do_nz_y;

        case 0x29: v = F8(); rcyc += 2; goto do_and;
        case 0x25: v = wram[F8()]; rcyc += 4; goto do_and;
        case 0x35: v = wram[(uint8_t)(F8() + rx)]; rcyc += 4; goto do_and;
        case 0x2D: v = RD(F16()); rcyc += 5; goto do_and;
        case 0x3D: v = RD((uint16_t)(F16() + rx)); rcyc += 5; goto do_and;
        case 0x39: v = RD((uint16_t)(F16() + ry)); rcyc += 5; goto do_and;
        case 0x32: v = RD(IND()); rcyc += 7; goto do_and;
        case 0x21: v = RD(IZX()); rcyc += 7; goto do_and;
        case 0x31: v = RD(IZY()); rcyc += 7; goto do_and;

        case 0x09: v = F8(); rcyc += 2; goto do_ora;
        case 0x05: v = wram[F8()]; rcyc += 4; goto do_ora;
        case 0x15: v = wram[(uint8_t)(F8() + rx)]; rcyc += 4; goto do_ora;
        case 0x0D: v = RD(F16()); rcyc += 5; goto do_ora;
        case 0x1D: v = RD((uint16_t)(F16() + rx)); rcyc += 5; goto do_ora;
        case 0x19: v = RD((uint16_t)(F16() + ry)); rcyc += 5; goto do_ora;
        case 0x12: v = RD(IND()); rcyc += 7; goto do_ora;
        case 0x01: v = RD(IZX()); rcyc += 7; goto do_ora;
        case 0x11: v = RD(IZY()); rcyc += 7; goto do_ora;

        case 0x49: v = F8(); rcyc += 2; goto do_eor;
        case 0x45: v = wram[F8()]; rcyc += 4; goto do_eor;
        case 0x55: v = wram[(uint8_t)(F8() + rx)]; rcyc += 4; goto do_eor;
        case 0x4D: v = RD(F16()); rcyc += 5; goto do_eor;
        case 0x5D: v = RD((uint16_t)(F16() + rx)); rcyc += 5; goto do_eor;
        case 0x59: v = RD((uint16_t)(F16() + ry)); rcyc += 5; goto do_eor;
        case 0x52: v = RD(IND()); rcyc += 7; goto do_eor;
        case 0x41: v = RD(IZX()); rcyc += 7; goto do_eor;
        case 0x51: v = RD(IZY()); rcyc += 7; goto do_eor;

        case 0x89: v = F8(); rp = (uint8_t)((rp & ~HP_Z) | ((ra & v) == 0 ? HP_Z : 0)); rcyc += 2; break;
        case 0x24: v = wram[F8()]; rcyc += 4; t = ra; goto do_bit;
        case 0x34: v = wram[(uint8_t)(F8() + rx)]; rcyc += 4; t = ra; goto do_bit;
        case 0x2C: v = RD(F16()); rcyc += 5; t = ra; goto do_bit;
        case 0x3C: v = RD((uint16_t)(F16() + rx)); rcyc += 5; t = ra; goto do_bit;
        case 0x04: z = F8(); v = wram[z]; wram[z] = (uint8_t)(v | ra); rcyc += 6; t = ra; goto do_bit;
        case 0x0C: a = F16(); v = RD(a); WR(a, (uint8_t)(v | ra)); rcyc += 7; t = ra; goto do_bit;
        case 0x14: z = F8(); v = wram[z]; wram[z] = (uint8_t)(v & ~ra); rcyc += 6; t = ra; goto do_bit;
        case 0x1C: a = F16(); v = RD(a); WR(a, (uint8_t)(v & ~ra)); rcyc += 7; t = ra; goto do_bit;
        case 0x83: t = F8(); v = wram[F8()]; rcyc += 7; goto do_bit;
        case 0xA3: t = F8(); v = wram[(uint8_t)(F8() + rx)]; rcyc += 7; goto do_bit;
        case 0x93: t = F8(); v = RD(F16()); rcyc += 8; goto do_bit;
        case 0xB3: t = F8(); v = RD((uint16_t)(F16() + rx)); rcyc += 8; goto do_bit;

        case 0x69: v = F8(); rcyc += 2; goto do_adc;
        case 0x65: v = wram[F8()]; rcyc += 4; goto do_adc;
        case 0x75: v = wram[(uint8_t)(F8() + rx)]; rcyc += 4; goto do_adc;
        case 0x6D: v = RD(F16()); rcyc += 5; goto do_adc;
        case 0x7D: v = RD((uint16_t)(F16() + rx)); rcyc += 5; goto do_adc;
        case 0x79: v = RD((uint16_t)(F16() + ry)); rcyc += 5; goto do_adc;
        case 0x72: v = RD(IND()); rcyc += 7; goto do_adc;
        case 0x61: v = RD(IZX()); rcyc += 7; goto do_adc;
        case 0x71: v = RD(IZY()); rcyc += 7; goto do_adc;

        case 0xE9: v = F8(); rcyc += 2; goto do_sbc;
        case 0xE5: v = wram[F8()]; rcyc += 4; goto do_sbc;
        case 0xF5: v = wram[(uint8_t)(F8() + rx)]; rcyc += 4; goto do_sbc;
        case 0xED: v = RD(F16()); rcyc += 5; goto do_sbc;
        case 0xFD: v = RD((uint16_t)(F16() + rx)); rcyc += 5; goto do_sbc;
        case 0xF9: v = RD((uint16_t)(F16() + ry)); rcyc += 5; goto do_sbc;
        case 0xF2: v = RD(IND()); rcyc += 7; goto do_sbc;
        case 0xE1: v = RD(IZX()); rcyc += 7; goto do_sbc;
        case 0xF1: v = RD(IZY()); rcyc += 7; goto do_sbc;

        case 0xC9: t = ra; v = F8(); rcyc += 2; goto do_cmp;
        case 0xC5: t = ra; v = wram[F8()]; rcyc += 4; goto do_cmp;
        case 0xD5: t = ra; v = wram[(uint8_t)(F8() + rx)]; rcyc += 4; goto do_cmp;
        case 0xCD: t = ra; v = RD(F16()); rcyc += 5; goto do_cmp;
        case 0xDD: t = ra; v = RD((uint16_t)(F16() + rx)); rcyc += 5; goto do_cmp;
        case 0xD9: t = ra; v = RD((uint16_t)(F16() + ry)); rcyc += 5; goto do_cmp;
        case 0xD2: t = ra; v = RD(IND()); rcyc += 7; goto do_cmp;
        case 0xC1: t = ra; v = RD(IZX()); rcyc += 7; goto do_cmp;
        case 0xD1: t = ra; v = RD(IZY()); rcyc += 7; goto do_cmp;
        case 0xE0: t = rx; v = F8(); rcyc += 2; goto do_cmp;
        case 0xE4: t = rx; v = wram[F8()]; rcyc += 4; goto do_cmp;
        case 0xEC: t = rx; v = RD(F16()); rcyc += 5; goto do_cmp;
        case 0xC0: t = ry; v = F8(); rcyc += 2; goto do_cmp;
        case 0xC4: t = ry; v = wram[F8()]; rcyc += 4; goto do_cmp;
        case 0xCC: t = ry; v = RD(F16()); rcyc += 5; goto do_cmp;

        case 0x1A: ra++; rcyc += 2; goto do_nz_a;
        case 0x3A: ra--; rcyc += 2; goto do_nz_a;
        case 0xE8: rx++; rcyc += 2; goto do_nz_x;
        case 0xC8: ry++; rcyc += 2; goto do_nz_y;
        case 0xCA: rx--; rcyc += 2; goto do_nz_x;
        case 0x88: ry--; rcyc += 2; goto do_nz_y;
        case 0xE6: z = F8(); v = (uint8_t)(wram[z] + 1u); wram[z] = v; rcyc += 6; goto do_nz_v;
        case 0xF6: z = (uint8_t)(F8() + rx); v = (uint8_t)(wram[z] + 1u); wram[z] = v; rcyc += 6; goto do_nz_v;
        case 0xEE: a = F16(); v = (uint8_t)(RD(a) + 1u); WR(a, v); rcyc += 7; goto do_nz_v;
        case 0xFE: a = (uint16_t)(F16() + rx); v = (uint8_t)(RD(a) + 1u); WR(a, v); rcyc += 7; goto do_nz_v;
        case 0xC6: z = F8(); v = (uint8_t)(wram[z] - 1u); wram[z] = v; rcyc += 6; goto do_nz_v;
        case 0xD6: z = (uint8_t)(F8() + rx); v = (uint8_t)(wram[z] - 1u); wram[z] = v; rcyc += 6; goto do_nz_v;
        case 0xCE: a = F16(); v = (uint8_t)(RD(a) - 1u); WR(a, v); rcyc += 7; goto do_nz_v;
        case 0xDE: a = (uint16_t)(F16() + rx); v = (uint8_t)(RD(a) - 1u); WR(a, v); rcyc += 7; goto do_nz_v;

        case 0x0A: rp = (uint8_t)((rp & ~HP_C) | (ra >> 7)); ra <<= 1; rcyc += 2; goto do_nz_a;
        case 0x06: z = F8(); v = wram[z]; rp = (uint8_t)((rp & ~HP_C) | (v >> 7)); v <<= 1; wram[z] = v; rcyc += 6; goto do_nz_v;
        case 0x16: z = (uint8_t)(F8() + rx); v = wram[z]; rp = (uint8_t)((rp & ~HP_C) | (v >> 7)); v <<= 1; wram[z] = v; rcyc += 6; goto do_nz_v;
        case 0x0E: a = F16(); v = RD(a); rp = (uint8_t)((rp & ~HP_C) | (v >> 7)); v <<= 1; WR(a, v); rcyc += 7; goto do_nz_v;
        case 0x1E: a = (uint16_t)(F16() + rx); v = RD(a); rp = (uint8_t)((rp & ~HP_C) | (v >> 7)); v <<= 1; WR(a, v); rcyc += 7; goto do_nz_v;
        case 0x4A: rp = (uint8_t)((rp & ~HP_C) | (ra & 1u)); ra >>= 1; rcyc += 2; goto do_nz_a;
        case 0x46: z = F8(); v = wram[z]; rp = (uint8_t)((rp & ~HP_C) | (v & 1u)); v >>= 1; wram[z] = v; rcyc += 6; goto do_nz_v;
        case 0x56: z = (uint8_t)(F8() + rx); v = wram[z]; rp = (uint8_t)((rp & ~HP_C) | (v & 1u)); v >>= 1; wram[z] = v; rcyc += 6; goto do_nz_v;
        case 0x4E: a = F16(); v = RD(a); rp = (uint8_t)((rp & ~HP_C) | (v & 1u)); v >>= 1; WR(a, v); rcyc += 7; goto do_nz_v;
        case 0x5E: a = (uint16_t)(F16() + rx); v = RD(a); rp = (uint8_t)((rp & ~HP_C) | (v & 1u)); v >>= 1; WR(a, v); rcyc += 7; goto do_nz_v;
        case 0x2A: t = rp & HP_C; rp = (uint8_t)((rp & ~HP_C) | (ra >> 7)); ra = (uint8_t)((ra << 1) | t); rcyc += 2; goto do_nz_a;
        case 0x26: z = F8(); v = wram[z]; t = rp & HP_C; rp = (uint8_t)((rp & ~HP_C) | (v >> 7)); v = (uint8_t)((v << 1) | t); wram[z] = v; rcyc += 6; goto do_nz_v;
        case 0x36: z = (uint8_t)(F8() + rx); v = wram[z]; t = rp & HP_C; rp = (uint8_t)((rp & ~HP_C) | (v >> 7)); v = (uint8_t)((v << 1) | t); wram[z] = v; rcyc += 6; goto do_nz_v;
        case 0x2E: a = F16(); v = RD(a); t = rp & HP_C; rp = (uint8_t)((rp & ~HP_C) | (v >> 7)); v = (uint8_t)((v << 1) | t); WR(a, v); rcyc += 7; goto do_nz_v;
        case 0x3E: a = (uint16_t)(F16() + rx); v = RD(a); t = rp & HP_C; rp = (uint8_t)((rp & ~HP_C) | (v >> 7)); v = (uint8_t)((v << 1) | t); WR(a, v); rcyc += 7; goto do_nz_v;
        case 0x6A: t = (uint8_t)((rp & HP_C) << 7); rp = (uint8_t)((rp & ~HP_C) | (ra & 1u)); ra = (uint8_t)((ra >> 1) | t); rcyc += 2; goto do_nz_a;
        case 0x66: z = F8(); v = wram[z]; t = (uint8_t)((rp & HP_C) << 7); rp = (uint8_t)((rp & ~HP_C) | (v & 1u)); v = (uint8_t)((v >> 1) | t); wram[z] = v; rcyc += 6; goto do_nz_v;
        case 0x76: z = (uint8_t)(F8() + rx); v = wram[z]; t = (uint8_t)((rp & HP_C) << 7); rp = (uint8_t)((rp & ~HP_C) | (v & 1u)); v = (uint8_t)((v >> 1) | t); wram[z] = v; rcyc += 6; goto do_nz_v;
        case 0x6E: a = F16(); v = RD(a); t = (uint8_t)((rp & HP_C) << 7); rp = (uint8_t)((rp & ~HP_C) | (v & 1u)); v = (uint8_t)((v >> 1) | t); WR(a, v); rcyc += 7; goto do_nz_v;
        case 0x7E: a = (uint16_t)(F16() + rx); v = RD(a); t = (uint8_t)((rp & HP_C) << 7); rp = (uint8_t)((rp & ~HP_C) | (v & 1u)); v = (uint8_t)((v >> 1) | t); WR(a, v); rcyc += 7; goto do_nz_v;

        // Branches & Jumps
        case 0x80: { int8_t d = (int8_t)F8(); rpc = (uint16_t)(rpc + d); rcyc += 4; if (d == -2) { H_idle = 1; goto slice_end; } break; }
        case 0x10: if (!(rp & HP_N)) goto do_br_taken; rpc++; rcyc += 2; break;
        case 0x30: if (  rp & HP_N ) goto do_br_taken; rpc++; rcyc += 2; break;
        case 0x50: if (!(rp & HP_V)) goto do_br_taken; rpc++; rcyc += 2; break;
        case 0x70: if (  rp & HP_V ) goto do_br_taken; rpc++; rcyc += 2; break;
        case 0x90: if (!(rp & HP_C)) goto do_br_taken; rpc++; rcyc += 2; break;
        case 0xB0: if (  rp & HP_C ) goto do_br_taken; rpc++; rcyc += 2; break;
        case 0xD0: if (!(rp & HP_Z)) goto do_br_taken; rpc++; rcyc += 2; break;
        case 0xF0: if (  rp & HP_Z ) goto do_br_taken; rpc++; rcyc += 2; break;
        case 0x44: { int8_t d = (int8_t)F8(); uint16_t ret = (uint16_t)(rpc - 1u); PUSH(ret >> 8); PUSH(ret); rpc = (uint16_t)(rpc + d); rcyc += 8; break; }
        case 0x4C: { uint16_t dst = F16(); uint16_t orig = (uint16_t)(rpc - 3u); rpc = dst; rcyc += 4; if (dst == orig) { H_idle = 1; goto slice_end; } break; }
        case 0x6C: a = F16(); rpc = (uint16_t)RD(a) | ((uint16_t)RD((uint16_t)(a + 1u)) << 8); rcyc += 7; break;
        case 0x7C: a = (uint16_t)(F16() + rx); rpc = (uint16_t)RD(a) | ((uint16_t)RD((uint16_t)(a + 1u)) << 8); rcyc += 7; break;
        case 0x20: { uint16_t dst = F16(); uint16_t ret = (uint16_t)(rpc - 1u); PUSH(ret >> 8); PUSH(ret); rpc = dst; rcyc += 7; break; }
        case 0x60: { uint8_t lo = POP(), hi = POP(); rpc = (uint16_t)((((uint16_t)hi << 8) | lo) + 1u); rcyc += 7; if (rpc == HES_IDLE_ADDR) { H_idle = 1; goto slice_end; } break; }
        case 0x40: { rp = (uint8_t)(POP() & ~HP_B); uint8_t lo = POP(), hi = POP(); rpc = (uint16_t)(((uint16_t)hi << 8) | lo); rcyc += 7; if (rpc == HES_IDLE_ADDR) { H_idle = 1; goto slice_end; } if (H_irq_req && !(rp & HP_I)) goto slice_end; break; }

        // Flags & HuC6280 specials
        case 0x18: rp &= (uint8_t)~HP_C; rcyc += 2; break;
        case 0x38: rp |= HP_C; rcyc += 2; break;
        case 0x58: rp &= (uint8_t)~HP_I; rcyc += 2; if (H_irq_req) goto slice_end; break;
        case 0x78: rp |= HP_I; rcyc += 2; break;
        case 0xB8: rp &= (uint8_t)~HP_V; rcyc += 2; break;
        case 0xD8: rp &= (uint8_t)~HP_D; rcyc += 2; break;
        case 0xF8: rp |= HP_D; rcyc += 2; break;
        case 0xF4: t_flag = HP_T; rcyc += 2; break;
        case 0x54: case 0xD4: case 0xEA: rcyc += 2; break;
        case 0x03: hes_io_wr(0, F8()); rcyc += 5; break;
        case 0x13: hes_io_wr(2, F8()); rcyc += 5; break;
        case 0x23: hes_io_wr(3, F8()); rcyc += 5; break;
        case 0x43: { uint8_t m = F8(); for (int i = 0; i < 8; i++) if (m & (1u << i)) ra = H_mpr[i]; rcyc += 4; break; }
        case 0x53: { uint8_t m = F8(); for (int i = 0; i < 8; i++) if (m & (1u << i)) { H_mpr[i] = ra; hes_sync_mpr(i); } rcyc += 5; break; }

        // RMB / SMB / BBR / BBS
        case 0x07: case 0x17: case 0x27: case 0x37: case 0x47: case 0x57: case 0x67: case 0x77:
          { z = F8(); wram[z] &= (uint8_t)~(1u << (op >> 4)); rcyc += 7; break; }
        case 0x87: case 0x97: case 0xA7: case 0xB7: case 0xC7: case 0xD7: case 0xE7: case 0xF7:
          { z = F8(); wram[z] |= (uint8_t)(1u << ((op >> 4) & 7)); rcyc += 7; break; }
        case 0x0F: case 0x1F: case 0x2F: case 0x3F: case 0x4F: case 0x5F: case 0x6F: case 0x7F:
          { z = F8(); int8_t d = (int8_t)F8(); if (!(wram[z] & (1u << (op >> 4)))) rpc = (uint16_t)(rpc + d); rcyc += 8; break; }
        case 0x8F: case 0x9F: case 0xAF: case 0xBF: case 0xCF: case 0xDF: case 0xEF: case 0xFF:
          { z = F8(); int8_t d = (int8_t)F8(); if (  wram[z] & (1u << ((op >> 4) & 7)) ) rpc = (uint16_t)(rpc + d); rcyc += 8; break; }

        // HuC6280 Block transfers (TII, TDD, TIN, TIA, TAI)
        case 0x73: case 0xC3: case 0xD3: case 0xE3: case 0xF3: {
          uint16_t src = F16(), dst = F16(), len = F16();
          uint32_t cnt = len ? (uint32_t)len : 65536u;
          int alt = 0;
          for (uint32_t i = 0; i < cnt; i++) {
            WR(dst, RD(src));
            if (op == 0x73u) { src++; dst++; }
            else if (op == 0xC3u) { src--; dst--; }
            else if (op == 0xD3u) { src++; }
            else if (op == 0xE3u) { src++; dst = (uint16_t)(dst + (alt ? -1 : 1)); alt ^= 1; }
            else                  { dst++; src = (uint16_t)(src + (alt ? -1 : 1)); alt ^= 1; }
          }
          rcyc += (int32_t)(17u + cnt * 6u);
          break;
        }

        case 0x00:
        default:
          H_idle = 1;
          rcyc += 8;
          goto slice_end;
      }
      continue;

    do_nz_a: v = ra; goto do_nz_v;
    do_nz_x: v = rx; goto do_nz_v;
    do_nz_y: v = ry;
    do_nz_v: NZ(v); continue;

    do_and:
      if (__builtin_expect(prev_t != 0, 0)) { v = (uint8_t)(wram[rx] & v); wram[rx] = v; goto do_nz_v; }
      ra = (uint8_t)(ra & v); goto do_nz_a;
    do_ora:
      if (__builtin_expect(prev_t != 0, 0)) { v = (uint8_t)(wram[rx] | v); wram[rx] = v; goto do_nz_v; }
      ra = (uint8_t)(ra | v); goto do_nz_a;
    do_eor:
      if (__builtin_expect(prev_t != 0, 0)) { v = (uint8_t)(wram[rx] ^ v); wram[rx] = v; goto do_nz_v; }
      ra = (uint8_t)(ra ^ v); goto do_nz_a;

    do_bit:
      rp = (uint8_t)((rp & ~(HP_N | HP_V | HP_Z)) | (v & (HP_N | HP_V)) | ((t & v) == 0 ? HP_Z : 0));
      continue;

    do_adc: {
      uint32_t cy = rp & HP_C;
      uint8_t dst = __builtin_expect(prev_t != 0, 0) ? wram[rx] : ra;
      uint32_t res = (uint32_t)dst + v + cy;
      rp &= (uint8_t)~(HP_C | HP_Z | HP_N | HP_V);
      if (res > 0xFFu) rp |= HP_C;
      if (~(dst ^ v) & (dst ^ res) & 0x80u) rp |= HP_V;
      v = (uint8_t)res;
      if (__builtin_expect(prev_t != 0, 0)) wram[rx] = v; else ra = v;
      goto do_nz_v;
    }

    do_sbc: {
      uint32_t brw = (rp & HP_C) ? 0u : 1u;
      uint32_t res = (uint32_t)ra - v - brw;
      rp &= (uint8_t)~(HP_C | HP_Z | HP_N | HP_V);
      if (res < 0x100u) rp |= HP_C;
      if ((ra ^ v) & (ra ^ res) & 0x80u) rp |= HP_V;
      ra = (uint8_t)res;
      goto do_nz_a;
    }

    do_cmp: {
      uint16_t d = (uint16_t)t - (uint16_t)v;
      rp = (uint8_t)((rp & ~(HP_C | HP_Z | HP_N)) | (t >= v ? HP_C : 0) | ((d & 0xFFu) == 0 ? HP_Z : 0) | (d & HP_N));
      continue;
    }

    do_br_taken: {
      int8_t d = (int8_t)F8();
      uint16_t dst = (uint16_t)(rpc + d);
      rpc = dst;
      rcyc += 4;
      if (__builtin_expect(!(rp & HP_I) && d < 0 && d >= -10, 0)) {
        if (dst == H_spin_pc) { if (++H_spin_cnt >= 16u) { H_idle = 1; H_spin_cnt = 0; goto slice_end; } }
        else { H_spin_pc = dst; H_spin_cnt = 1; }
      }
      continue;
    }
    }
  slice_end:
    rp = (uint8_t)((rp & ~HP_T) | t_flag);
    if (tmr_was_on && H_tmr_en) {
      H_tmr_cyc -= (rcyc - run_start);
      while (H_tmr_cyc <= 0) {
        H_tmr_cyc += 1024;
        if (H_tmr_cnt == 0) { H_tmr_cnt = H_tmr_reload; H_irq_req |= 0x04u; }
        else H_tmr_cnt--;
      }
    }
  }

  #undef RD
  #undef WR
  #undef F8
  #undef F16
  #undef PUSH
  #undef POP
  #undef NZ
  #undef IND
  #undef IZX
  #undef IZY

  H.a = ra; H.x = rx; H.y = ry; H.s = rs; H.p = rp; H.pc = rpc; H.cycles = rcyc;
}

static int hes_start(const uint8_t *raw, uint32_t size, char *title, int title_cap, char *err, int err_cap) {
  (void)err_cap;
  H_active = 0;
  title[0] = 0;
  if (!raw || size < 0x20u || memcmp(raw, "HESM", 4) != 0) { strcpy(err, "HES: bad header"); return -1; }

  H_start_song = raw[5];
  if (con_req_subsong >= 0 && con_req_subsong < 256) H_start_song = (uint8_t)con_req_subsong;
  uint16_t init_addr = rd_le16(raw + 6);
  memset(&H, 0, sizeof(H));
  H_idle = 0; H_spin_pc = 0; H_spin_cnt = 0;
  for (int i = 0; i < 8; i++) H_mpr[i] = raw[8 + i];

  // Clear 1 MB physical ROM image in upper SDRAM & load all DATA chunks
  H_rom = (uint8_t *)(uintptr_t)CON_UNP_BASE;
  memset(H_rom, 0, HES_ROM_MAX);
  H_rom_mask = HES_ROM_MAX - 1u;
  for (int i = 0; i < 8; i++) hes_sync_mpr(i);

  uint32_t pos = 0x10u;
  int chunks = 0;
  while (pos + 16u <= size) {
    if (memcmp(raw + pos, "DATA", 4) == 0) {
      uint32_t dsz  = rd_le32(raw + pos + 4);
      uint32_t load = rd_le32(raw + pos + 8);
      pos += 16u;
      if (pos + dsz > size) dsz = size - pos;
      if (load < HES_ROM_MAX) {
        uint32_t n = dsz;
        if (load + n > HES_ROM_MAX) n = HES_ROM_MAX - load;
        memcpy(H_rom + load, raw + pos, n);
      }
      pos += dsz;
      chunks++;
    } else {
      break;
    }
  }
  if (!chunks) { strcpy(err, "HES: no DATA chunk"); return -1; }
  // Mirror first 64 KB of physical HES ROM into zero-wait-state SRAM (eliminates SDRAM fetch latency!)
  memcpy(H_rom_sram, H_rom, sizeof(H_rom_sram));
  for (int i = 0; i < 8; i++) hes_sync_mpr(i);

  // Clear 8 KB PCE WRAM + install idle stub at I/O 0x1FF0 (con_ram+$FFF0: CLI; BRA -2)
  memset(con_ram, 0, 65536u);
  con_ram[0xFFF0] = 0x58u; // CLI
  con_ram[0xFFF1] = 0x80u; con_ram[0xFFF2] = 0xFEu; // BRA -2
  memset(H_vu_peak, 0, sizeof(H_vu_peak));

  vgm_huc_init(&H_psg, 3579545u);
  H_vdc_reg = 0;
  H_irq_mask = 0x01u; // Both IRQ1 (VBlank) and TIQ (Timer) enabled by default (PCE BIOS state)
  H_irq_req = 0;
  H_tmr_reload = H_tmr_cnt = H_tmr_en = 0;
  H_tmr_cyc = 1024;

  // Run HES init routine (with RTS return pointing to HES_IDLE_ADDR)
  H.s = 0xFFu;
  uint16_t ret = (uint16_t)(HES_IDLE_ADDR - 1u);
  h_push((uint8_t)(ret >> 8));
  h_push((uint8_t)ret);
  H.a = H_start_song;
  H.p = HP_I;
  H.pc = init_addr;
  H.cycles = 0;
  H_idle = 0;
  H_spin_cnt = 0;
  huc6280_run(HES_FRAME_CYC * 2);

  {
    const char *lbl = "PC Engine HES";
    int i = 0;
    for (; lbl[i] && i < title_cap - 1; i++) title[i] = lbl[i];
    title[i] = 0;
  }

  H_frame_idx = 0;
  H_total_frames = 180u * 60u;
  H_samp_left = HES_FRAME_SAMPS;
  H_dc_pl = H_dc_pr = H_dc_hl = H_dc_hr = 0;
  H_dda_frames = 0;
  H_active = 1;
  return 0;
}

static int hes_render(int32_t *bl, int32_t *br, int n) {
  int done = 0;
  while (done < n && H_active) {
    if (H_samp_left == 0u) {
      if (H_frame_idx >= H_total_frames) { H_active = 0; break; }
      H_irq_req |= 0x02u; // 60 Hz VBlank IRQ1
      if (H_dda_frames) H_dda_frames--;
      H_frame_idx++;
      H_samp_left = HES_FRAME_SAMPS;
    }
    // Fine DDA sync ONLY when Timer IRQ is active+unmasked or DDA samples are actively streaming
    int dda_on = ((H_tmr_en && !(H_irq_mask & 0x04u)) || H_dda_frames > 0);
    int k = n - done;
    if (k > (int)H_samp_left) k = (int)H_samp_left;
    if (dda_on) {
      int kmax = ((int)H_tmr_reload + 1) * 4;
      if (kmax < 4) kmax = 4;
      if (k > kmax) k = kmax;
    }

    // Step HuC6280 in exact sync with audio samples (7,159,090 / 24,000 = 298.3 cyc/sample)
    H.cycles = 0;
    huc6280_run(k * 298);

    vgm_huc_render(&H_psg, bl + done, br + done, k);
    for (int c = 0; c < 6; c++) {
      if (H_psg.vu[c] > H_vu_peak[c]) H_vu_peak[c] = H_psg.vu[c];
    }
    for (int i = 0; i < k; i++) {
      int32_t xl = bl[done + i] * 3, xr = br[done + i] * 3;
      H_dc_hl = xl - H_dc_pl + ((H_dc_hl * 252) >> 8);
      H_dc_hr = xr - H_dc_pr + ((H_dc_hr * 252) >> 8);
      H_dc_pl = xl; H_dc_pr = xr;
      bl[done + i] = H_dc_hl;
      br[done + i] = H_dc_hr;
    }
    H_samp_left -= (uint32_t)k;
    done += k;
  }
  return !H_active;
}

static void hes_stop(void) { H_active = 0; }

static void hes_info(fmt_info_t *o) {
  o->channels = 6;
  o->samples = 1;
  o->order = H_start_song;
  o->pattern = (int)(H_frame_idx / 64u);
  o->row = (int)(H_frame_idx & 63u);
  o->song_len = (int)(H_total_frames / 64u);
  o->speed = 1;
  o->bpm = 60;
}

static void hes_vu(uint8_t *vu, int max_ch) {
  for (int i = 0; i < 6 && i < max_ch; i++) {
    vu[i] = H_vu_peak[i];
    H_vu_peak[i] = 0;
  }
}

static int hes_pos(uint32_t *cur_s, uint32_t *tot_s) {
  if (cur_s) *cur_s = H_frame_idx / 60u;
  if (tot_s) *tot_s = H_total_frames / 60u;
  return 2;
}

static int hes_subsong(int *cur0, int *tot) {
  *cur0 = (int)H_start_song;
  *tot  = 32; // HES header doesn't store track count; allow stepping 0..31
  return 1;
}

const con_backend_t con_be_hes = {
  hes_start, hes_render, hes_stop, hes_info, hes_vu, hes_pos, hes_subsong
};
