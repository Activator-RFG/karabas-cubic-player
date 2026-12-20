// MSX / Sega Master System / Game Gear (.kss: KSCC / KSSX) console backend.
// Reuses fast register-cached z80_mini + AY-3-8910 + SN76489 + Konami SCC/SCC+ + YM2413 OPLL.
#include <string.h>
#include <stdint.h>
#include "con_fpga.h"
#include "z80_mini.h"
#include "vgm_chips.h"
#include "opl3/fast_opl.h"

#define KSS_FRAME_SAMPS   400u    // 60 Hz at 24 kHz
#define KSS_DEFAULT_SECS  180u
#define KSS_MAX_TSTATES   120000  // safety cap per 60 Hz play call

static z80_t          K_cpu;
static vgm_ay_t       K_ay;
static vgm_sn_t       K_sn;
static vgm_scc_t      K_scc;
static vgm_opll_map_t K_opll;
static fast_opl_t     K_opl;

static const uint8_t *K_banks_base;
static uint32_t       K_banks_bytes;
static uint8_t        K_bank_offset;
static uint8_t        K_bank_count;
static uint8_t        K_bank_8k;
static uint8_t        K_is_sms;
static uint8_t        K_has_fm;
static uint8_t        K_has_gg_stereo;
static uint8_t        K_ay_used, K_sn_used, K_scc_used, K_fm_used;
static uint8_t        K_ay_reg, K_fm_reg;
static uint8_t        K_scc_shadow[0x90];
static uint8_t        K_scc_bank_reg;
static uint8_t        K_scc_en;
extern uint8_t shared_arena2[];
#define K_ram_orig_8000 shared_arena2 // backup of base RAM at 0x8000..0xBFFF for bank 0 restore

static uint16_t       K_init_addr, K_play_addr;
static uint16_t       K_first_track, K_last_track;
static uint32_t       K_frame_idx, K_total_frames, K_samp_left;
static uint8_t        K_active;

static uint16_t rd_le16(const uint8_t *p) { return (uint16_t)p[0] | ((uint16_t)p[1] << 8); }

static void kss_select_bank(uint8_t bank, int slot) {
  // slot 0 = 0x8000 (16K or 8K), slot 1 = 0xA000 (8K only)
  uint32_t bsz = K_bank_8k ? 0x2000u : 0x4000u;
  uint32_t dst_off = (slot && K_bank_8k) ? 0xA000u : 0x8000u;
  if (bank >= K_bank_offset && (uint32_t)(bank - K_bank_offset) < K_bank_count) {
    uint32_t src_off = (uint32_t)(bank - K_bank_offset) * bsz;
    if (src_off + bsz <= K_banks_bytes) {
      memcpy(con_ram + dst_off, K_banks_base + src_off, bsz);
      // Refresh SCC shadow so ROM bank bytes at 0x9800..0x988F are NOT mistaken for SCC writes!
      if (dst_off == 0x8000u) {
        memcpy(K_scc_shadow, con_ram + 0x9800u, sizeof(K_scc_shadow));
        K_scc_bank_reg = con_ram[0x9000u];
      }
      return;
    }
  }
  // Bank out of extra range -> restore base RAM snapshot
  memcpy(con_ram + dst_off, K_ram_orig_8000 + (dst_off - 0x8000u), bsz);
  if (dst_off == 0x8000u) {
    memcpy(K_scc_shadow, con_ram + 0x9800u, sizeof(K_scc_shadow));
    K_scc_bank_reg = con_ram[0x9000u];
  }
}

static uint8_t kss_z80_in(z80_t *z, uint16_t port) {
  (void)z;
  uint8_t p = (uint8_t)port;
  if (!K_is_sms && p == 0xA2u) {
    return (K_ay_reg < 16u) ? K_ay.regs[K_ay_reg] : 0xFFu;
  }
  return 0xFFu;
}

static void kss_z80_out(z80_t *z, uint16_t port, uint8_t val) {
  (void)z;
  uint8_t p = (uint8_t)port;

  // Bank switch port (MSX/SMS KSS standard: 0xFE = 16K or 8K slot0; 0xFF = 8K slot1)
  if (p == 0xFEu) { kss_select_bank(val, 0); return; }
  if (p == 0xFFu && K_bank_8k) { kss_select_bank(val, 1); return; }

  if (K_is_sms) {
    // Sega Master System / Game Gear
    if (p == 0x06u && K_has_gg_stereo) {
      vgm_sn_stereo(&K_sn, val);
    } else if (p == 0x7Eu || p == 0x7Fu) {
      vgm_sn_write(&K_sn, val);
      K_sn_used = 1;
    } else if (K_has_fm && p == 0xF0u) {
      K_fm_reg = val;
    } else if (K_has_fm && p == 0xF1u) {
      vgm_opll_write(&K_opll, &K_opl, K_fm_reg, val);
      K_fm_used = 1;
    }
  } else {
    // MSX: AY-3-8910 (0xA0/0xA1) + YM2413 MSX-MUSIC (0x7C/0x7D)
    if (p == 0xA0u) {
      K_ay_reg = val & 0x0Fu;
    } else if (p == 0xA1u) {
      vgm_ay_write(&K_ay, K_ay_reg, val);
      K_ay_used = 1;
    } else if (p == 0x7Cu) {
      K_fm_reg = val;
    } else if (p == 0x7Du) {
      vgm_opll_write(&K_opll, &K_opl, K_fm_reg, val);
      K_fm_used = 1;
    }
  }
}

static void kss_sync_scc(void) {
  if (K_is_sms) return;
  // Enable Konami SCC ONLY when the Z80 explicitly writes 0x3F to 0x9000 (not from ROM bank loads!)
  if (!K_scc_en) {
    if (con_ram[0x9000u] == 0x3Fu && K_scc_bank_reg != 0x3Fu) {
      K_scc_en = 1;
      K_scc_bank_reg = 0x3Fu;
      memcpy(K_scc_shadow, con_ram + 0x9800u, sizeof(K_scc_shadow));
    }
    return;
  }
  if (con_ram[0x9000u] != 0x3Fu) { K_scc_bank_reg = con_ram[0x9000u]; return; }
  for (int i = 0; i < 0x80; i++) {
    uint8_t v = con_ram[0x9800 + i];
    if (v != K_scc_shadow[i]) {
      K_scc_shadow[i] = v;
      vgm_scc_write(&K_scc, 0, (uint8_t)i, v);
      K_scc_used = 1;
    }
  }
  for (int i = 0; i < 10; i++) {
    uint8_t v = con_ram[0x9880 + i];
    if (v != K_scc_shadow[0x80 + i]) {
      K_scc_shadow[0x80 + i] = v;
      vgm_scc_write(&K_scc, 1, (uint8_t)i, v);
      K_scc_used = 1;
    }
  }
  for (int i = 0; i < 5; i++) {
    uint8_t v = con_ram[0x988A + i];
    if (v != K_scc_shadow[0x8A + i]) {
      K_scc_shadow[0x8A + i] = v;
      vgm_scc_write(&K_scc, 2, (uint8_t)i, v);
      K_scc_used = 1;
    }
  }
  if (con_ram[0x988F] != K_scc_shadow[0x8F]) {
    K_scc_shadow[0x8F] = con_ram[0x988F];
    vgm_scc_write(&K_scc, 3, 0, K_scc_shadow[0x8F]);
    K_scc_used = 1;
  }
}

static int kss_start(const uint8_t *raw, uint32_t size, char *title, int title_cap, char *err, int err_cap) {
  (void)err_cap;
  K_active = 0;
  if (!raw || size < 16u) { strcpy(err, "KSS: file too small"); return -1; }
  int is_kssx = (memcmp(raw, "KSSX", 4) == 0);
  if (!is_kssx && memcmp(raw, "KSCC", 4) != 0) { strcpy(err, "KSS: bad header"); return -1; }

  uint16_t load_addr = rd_le16(raw + 4);
  uint16_t load_size = rd_le16(raw + 6);
  K_init_addr = rd_le16(raw + 8);
  K_play_addr = rd_le16(raw + 10);
  K_bank_offset = raw[12];
  K_bank_count  = raw[13] & 0x7Fu;
  K_bank_8k     = (raw[13] & 0x80u) ? 1u : 0u;
  uint8_t extra_hdr = is_kssx ? raw[14] : 0u;
  uint8_t flags = raw[15];

  K_has_fm        = (flags & 0x01u) ? 1u : 0u;
  K_is_sms        = (flags & 0x02u) ? 1u : 0u;
  K_has_gg_stereo = (K_is_sms && (flags & 0x04u)) ? 1u : 0u;

  K_first_track = 0;
  K_last_track = 0;
  if (is_kssx && extra_hdr >= 0x10u && size >= 32u) {
    K_first_track = rd_le16(raw + 24);
    K_last_track  = rd_le16(raw + 26);
  }
  uint16_t k_cur = K_first_track;
  uint16_t k_cnt = (K_last_track > K_first_track && K_last_track < 256u) ? (uint16_t)(K_last_track - K_first_track + 1u) : 16u;
  if (con_req_subsong >= 0 && con_req_subsong < (int)k_cnt) k_cur = (uint16_t)(K_first_track + (uint16_t)con_req_subsong);
  K_first_track = k_cur;

  uint32_t data_off = 16u + (uint32_t)extra_hdr;
  if (data_off > size) { strcpy(err, "KSS: truncated header"); return -1; }

  // Clear Z80 64 KB RAM and install MSX BIOS stubs + init/play trampolines
  memset(con_ram, 0x00, 65536u);
  // 0x0000: RET; 0x0001: CALL init; HALT; 0x0008: CALL play; HALT; 0x0038: RET
  con_ram[0x0000] = 0xC9u;
  con_ram[0x0001] = 0xCDu; con_ram[0x0002] = (uint8_t)K_init_addr; con_ram[0x0003] = (uint8_t)(K_init_addr >> 8);
  con_ram[0x0004] = 0x76u; // HALT
  con_ram[0x0008] = 0xCDu; con_ram[0x0009] = (uint8_t)K_play_addr; con_ram[0x000A] = (uint8_t)(K_play_addr >> 8);
  con_ram[0x000B] = 0x76u; // HALT
  con_ram[0x0038] = 0xC9u; // RET
  // MSX BIOS WRTPSG (0x0093): OUT (A0), A; LD A, E; OUT (A1), A; RET
  con_ram[0x0093] = 0xD3u; con_ram[0x0094] = 0xA0u; con_ram[0x0095] = 0x7Bu;
  con_ram[0x0096] = 0xD3u; con_ram[0x0097] = 0xA1u; con_ram[0x0098] = 0xC9u;
  // MSX BIOS RDPSG (0x0096 moved or standard 0x0096 conflicts -> keep standard 0x0093 3-byte JP to 0x00B0)
  con_ram[0x0093] = 0xC3u; con_ram[0x0094] = 0xB0u; con_ram[0x0095] = 0x00u;
  con_ram[0x0096] = 0xC3u; con_ram[0x0097] = 0xB8u; con_ram[0x0098] = 0x00u;
  con_ram[0x00B0] = 0xD3u; con_ram[0x00B1] = 0xA0u; con_ram[0x00B2] = 0x7Bu;
  con_ram[0x00B3] = 0xD3u; con_ram[0x00B4] = 0xA1u; con_ram[0x00B5] = 0xC9u;
  con_ram[0x00B8] = 0xD3u; con_ram[0x00B9] = 0xA0u; con_ram[0x00BA] = 0xDBu;
  con_ram[0x00BB] = 0xA2u; con_ram[0x00BC] = 0xC9u;

  // Load main program block
  uint32_t avail = size - data_off;
  uint32_t copy_n = load_size;
  if (copy_n > avail) copy_n = avail;
  if ((uint32_t)load_addr + copy_n > 65536u) copy_n = 65536u - (uint32_t)load_addr;
  if (copy_n > 0) memcpy(con_ram + load_addr, raw + data_off, copy_n);
  memcpy(K_ram_orig_8000, con_ram + 0x8000u, 0x4000u);

  K_banks_base  = raw + data_off + copy_n;
  K_banks_bytes = (data_off + copy_n < size) ? (size - (data_off + copy_n)) : 0u;

  // Init chips
  vgm_ay_init(&K_ay, 1789772u);
  vgm_sn_init(&K_sn, 3579545u, 0x0009u, 16u);
  vgm_scc_init(&K_scc, 1789772u);
  fast_opl_reset(&K_opl);
  vgm_opll_init(&K_opll, &K_opl);

  K_ay_used = K_sn_used = K_scc_used = K_fm_used = 0;
  K_ay_reg = K_fm_reg = 0;
  K_scc_en = 0;
  K_scc_bank_reg = con_ram[0x9000u];
  memcpy(K_scc_shadow, con_ram + 0x9800u, sizeof(K_scc_shadow));

  // Run Z80 init routine
  z80_reset(&K_cpu, con_ram, kss_z80_in, kss_z80_out, NULL);
  K_cpu.a = (uint8_t)K_first_track;
  K_cpu.h = 0;
  K_cpu.sp = 0xF380u;
  K_cpu.pc = 0x0001u;
  K_cpu.tstates = 0;
  z80_run_until(&K_cpu, 2000000);
  kss_sync_scc();

  title[0] = 0;
  {
    const char *lbl = K_is_sms ? (K_has_fm ? "SMS / FM KSS" : "SMS / GG KSS")
                               : (K_has_fm ? "MSX PSG+FM KSS" : "MSX PSG/SCC KSS");
    int i = 0;
    for (; lbl[i] && i < title_cap - 1; i++) title[i] = lbl[i];
    title[i] = 0;
  }

  K_frame_idx = 0;
  K_total_frames = KSS_DEFAULT_SECS * 60u;
  K_samp_left = 0;
  K_active = 1;
  return 0;
}

static int kss_render(int32_t *bl, int32_t *br, int n) {
  int done = 0;
  while (done < n && K_active) {
    if (K_samp_left == 0u) {
      if (K_frame_idx >= K_total_frames) { K_active = 0; break; }
      K_cpu.halted = 0;
      K_cpu.sp = 0xF380u;
      K_cpu.pc = 0x0008u;
      K_cpu.tstates = 0;
      z80_run_until(&K_cpu, KSS_MAX_TSTATES);
      kss_sync_scc();
      K_frame_idx++;
      K_samp_left = KSS_FRAME_SAMPS;
    }
    int k = n - done;
    if (k > (int)K_samp_left) k = (int)K_samp_left;
    if (K_ay_used)  vgm_ay_render(&K_ay, bl + done, br + done, k);
    if (K_sn_used)  vgm_sn_render(&K_sn, bl + done, br + done, k);
    if (K_scc_used) vgm_scc_render(&K_scc, bl + done, br + done, k);
    if (K_fm_used)  fast_opl_render(&K_opl, bl + done, br + done, k);
    K_samp_left -= (uint32_t)k;
    done += k;
  }
  return !K_active;
}

static void kss_stop(void) { K_active = 0; }

static void kss_info(fmt_info_t *o) {
  o->channels = K_is_sms ? (K_has_fm ? 13 : 4) : (K_has_fm ? 12 : 8);
  o->samples = (int)(K_last_track >= K_first_track ? (K_last_track - K_first_track + 1u) : 1u);
  o->order = (int)K_first_track;
  o->pattern = (int)(K_frame_idx / 64u);
  o->row = (int)(K_frame_idx & 63u);
  o->song_len = (int)(K_total_frames / 64u);
  o->speed = 1;
  o->bpm = 60;
}

static void kss_vu(uint8_t *vu, int max_ch) {
  int idx = 0;
  if (K_is_sms) {
    for (int i = 0; i < 4 && idx < max_ch; i++) vu[idx++] = K_sn.vu[i];
  } else {
    for (int i = 0; i < 3 && idx < max_ch; i++) vu[idx++] = K_ay.vu[i];
    if (K_scc_used) for (int i = 0; i < 5 && idx < max_ch; i++) vu[idx++] = K_scc.vu[i];
  }
  if (K_fm_used) {
    static const uint8_t kss_opl_car[9] = { 3, 4, 5, 9, 10, 11, 15, 16, 17 };
    for (int i = 0; i < 9 && idx < max_ch; i++) {
      const fast_opl_op_t *op = &K_opl.op[kss_opl_car[i]];
      uint8_t v = 0;
      if (op->eg_state) {
        int32_t att = (op->eg >> 16) + op->tl_ksl;
        if (att < 384) v = (uint8_t)(((384 - att) * 2) / 3);
      }
      if ((K_opl.rhy & 0x20u) && i >= 7) {
        const fast_opl_op_t *mop = &K_opl.op[kss_opl_car[i] - 3];
        if (mop->eg_state) {
          int32_t att = (mop->eg >> 16) + mop->tl_ksl;
          if (att < 384) {
            uint8_t mv = (uint8_t)(((384 - att) * 2) / 3);
            if (mv > v) v = mv;
          }
        }
      }
      vu[idx++] = v;
    }
  }
}

static int kss_pos(uint32_t *cur_s, uint32_t *tot_s) {
  if (cur_s) *cur_s = K_frame_idx / 60u;
  if (tot_s) *tot_s = K_total_frames / 60u;
  return 2;
}

static int kss_subsong(int *cur0, int *tot) {
  int t = (K_last_track > 0 && K_last_track < 256u) ? (int)(K_last_track + 1u) : 16;
  *cur0 = (int)K_first_track % t;
  *tot  = t;
  return (t > 1);
}

const con_backend_t con_be_kss = {
  kss_start, kss_render, kss_stop, kss_info, kss_vu, kss_pos, kss_subsong
};
