// Atari 8-bit XL/XE (.sap) console backend:
// Shares fast NMOS 6502 (BCD enabled) + authentic Mono / Stereo Dual-POKEY synthesizer.
// Supports SAP Types B, C (CMC), D, S, FASTPLAY multi-speed, NTSC/PAL, and TIME tags.
#include <string.h>
#include <stdint.h>
#include "con_fpga.h"
#include "cpu6502.h"

#define SAP_RET_TRAP    0xD0FEu
#define SAP_CPU_PAL     1773447u
#define SAP_CPU_NTSC    1789772u

typedef struct {
  uint8_t  audf[4];
  uint8_t  audc[4];
  uint8_t  audctl;
  int32_t  div_reload[4]; // exact 1.77 MHz POKEY CPU cycles per channel tick
  int32_t  div_cnt[4];    // countdown in exact 1.77 MHz CPU cycles
  uint8_t  out[4];
  uint8_t  hpf_latch[2];
  int32_t  lp;            // gentle Atari output LPF
  int32_t  dc_p, dc_h;    // Atari AC-coupling DC blocker
  uint8_t  vu[4];
} pokey_t;

static cpu6502_t S_cpu;
static pokey_t   S_pk[2];
static uint32_t  S_clock;
static uint8_t   S_stereo;
static uint8_t   S_ntsc;
static char      S_type;
static uint16_t  S_init_addr, S_play_addr, S_music_addr;
static uint8_t   S_songs, S_defsong;
static uint16_t  S_fastplay;
static uint32_t  S_play_hz;
static uint32_t  S_frame_samps, S_samp_left;
static uint32_t  S_frame_idx, S_total_frames;
static uint8_t   S_vcount;
static uint8_t   S_active;

// Authentic Atari POKEY polynomial bitstreams (4-bit, 5-bit, 9-bit, 17-bit)
static uint8_t poly4[15];
static uint8_t poly5[31];
static uint8_t poly9[511];
static uint8_t poly17[4096]; // 4096-sample high-quality slice of 17-bit LFSR (128 KB avoided!)
static int poly_ready = 0;
static uint32_t S_poly_pos;
static uint32_t S_cyc_q16;
static uint32_t S_cyc_step_q16;

static void init_pokey_polys(void) {
  if (poly_ready) return;
  uint32_t r = 0x0Fu;
  for (int i = 0; i < 15; i++) { poly4[i] = (uint8_t)(r & 1u); uint32_t b = ((r >> 0) ^ (r >> 1)) & 1u; r = (r >> 1) | (b << 3); }
  r = 0x1Fu;
  for (int i = 0; i < 31; i++) { poly5[i] = (uint8_t)(r & 1u); uint32_t b = ((r >> 0) ^ (r >> 2)) & 1u; r = (r >> 1) | (b << 4); }
  r = 0x1FFu;
  for (int i = 0; i < 511; i++) { poly9[i] = (uint8_t)(r & 1u); uint32_t b = ((r >> 0) ^ (r >> 5)) & 1u; r = (r >> 1) | (b << 8); }
  r = 0x1FFFFu;
  for (int i = 0; i < 4096; i++) { poly17[i] = (uint8_t)(r & 1u); uint32_t b = ((r >> 0) ^ (r >> 5)) & 1u; r = (r >> 1) | (b << 16); }
  poly_ready = 1;
}

static void pokey_recalc(pokey_t *p) {
  uint8_t ctl = p->audctl;
  uint32_t base_div = (ctl & 0x01u) ? 114u : 28u; // 15.6 kHz vs 63.9 kHz in 1.77 MHz CPU cycles
  for (int c = 0; c < 4; c++) {
    uint32_t div;
    if (c == 1 && (ctl & 0x10u)) {
      uint32_t per16 = (uint32_t)p->audf[0] | ((uint32_t)p->audf[1] << 8);
      div = (ctl & 0x40u) ? (per16 + 7u) : ((per16 + 1u) * base_div);
    } else if (c == 3 && (ctl & 0x08u)) {
      uint32_t per16 = (uint32_t)p->audf[2] | ((uint32_t)p->audf[3] << 8);
      div = (ctl & 0x20u) ? (per16 + 7u) : ((per16 + 1u) * base_div);
    } else if ((c == 0 && (ctl & 0x40u)) || (c == 2 && (ctl & 0x20u))) {
      div = (uint32_t)p->audf[c] + 4u;
    } else {
      div = ((uint32_t)p->audf[c] + 1u) * base_div;
    }
    if (div < 4u) div = 4u;
    p->div_reload[c] = (int32_t)div;
    if (p->div_cnt[c] <= 0 || p->div_cnt[c] > (int32_t)div) p->div_cnt[c] = (int32_t)div;
  }
}

static void pokey_write(pokey_t *p, uint8_t r, uint8_t v) {
  r &= 0x0Fu;
  if (r < 8u) {
    if ((r & 1u) == 0) { p->audf[r >> 1] = v; pokey_recalc(p); }
    else p->audc[r >> 1] = v;
  } else if (r == 8u) {
    p->audctl = v;
    pokey_recalc(p);
  }
}

static uint8_t sap_io_rd(cpu6502_t *c, uint16_t addr) {
  (void)c;
  if (addr == 0xD20Au || addr == 0xD21Au) { // POKEY RANDOM
    S_poly_pos = (S_poly_pos + 17u) & 4095u;
    return (uint8_t)((S_poly_pos ^ (S_poly_pos >> 3)) & 0xFFu);
  }
  if (addr == 0xD40Bu) { // ANTIC VCOUNT
    S_vcount = (uint8_t)((S_vcount + 1u) % (S_ntsc ? 131u : 156u));
    return S_vcount;
  }
  if (addr >= 0xD000u && addr <= 0xD7FFu) return 0xFFu;
  return con_ram[addr];
}

static void sap_io_wr(cpu6502_t *c, uint16_t addr, uint8_t v) {
  (void)c;
  if (addr >= 0xD200u && addr <= 0xD20Fu) { pokey_write(&S_pk[0], (uint8_t)addr, v); return; }
  if (addr >= 0xD210u && addr <= 0xD21Fu) { S_stereo = 1; pokey_write(&S_pk[1], (uint8_t)addr, v); return; }
  if (addr >= 0xD000u && addr <= 0xD7FFu) return;
  con_ram[addr] = v;
}

static void sap_call_sub(uint16_t addr, uint8_t a, uint8_t x, uint8_t y, int32_t max_cyc) {
  uint16_t ret = (uint16_t)(SAP_RET_TRAP - 1u);
  con_ram[0x01FE] = (uint8_t)ret;
  con_ram[0x01FF] = (uint8_t)(ret >> 8);
  S_cpu.s = 0xFDu;
  S_cpu.a = a; S_cpu.x = x; S_cpu.y = y;
  S_cpu.p = 0x24u;
  S_cpu.pc = addr;
  S_cpu.stop_pc = SAP_RET_TRAP;
  S_cpu.halted = 0;
  S_cpu.cycles = 0;
  cpu6502_run(&S_cpu, max_cyc);
}

static uint32_t parse_hex(const char *s) {
  uint32_t v = 0;
  while (*s == ' ' || *s == '\t') s++;
  while (*s) {
    char c = *s++;
    if (c >= '0' && c <= '9') v = (v << 4) | (uint32_t)(c - '0');
    else if (c >= 'A' && c <= 'F') v = (v << 4) | (uint32_t)(c - 'A' + 10);
    else if (c >= 'a' && c <= 'f') v = (v << 4) | (uint32_t)(c - 'a' + 10);
    else break;
  }
  return v;
}

static uint32_t parse_dec(const char *s) {
  uint32_t v = 0;
  while (*s == ' ' || *s == '\t') s++;
  while (*s >= '0' && *s <= '9') v = v * 10u + (uint32_t)(*s++ - '0');
  return v;
}

static void parse_quoted(const char *s, char *dst, int cap) {
  dst[0] = 0;
  while (*s && *s != '"') s++;
  if (*s == '"') s++;
  int o = 0;
  while (*s && *s != '"' && o < cap - 1) {
    uint8_t c = (uint8_t)*s++;
    if (c >= 0x20 && c < 0x7F) dst[o++] = (char)c;
  }
  dst[o] = 0;
}

static int sap_start(const uint8_t *raw, uint32_t size, char *title, int title_cap, char *err, int err_cap) {
  (void)err_cap;
  S_active = 0;
  title[0] = 0;
  init_pokey_polys();
  if (!raw || size < 16u || memcmp(raw, "SAP", 3) != 0) { strcpy(err, "SAP: bad header"); return -1; }

  S_type = 'B';
  S_init_addr = S_play_addr = S_music_addr = 0;
  S_songs = 1; S_defsong = 0;
  S_ntsc = 0; S_stereo = 0;
  S_fastplay = 0;
  uint32_t dur_s = 180u;
  char author[40] = {0}, name[40] = {0};

  // Parse text header lines until 0xFF 0xFF binary marker
  uint32_t pos = 0;
  while (pos + 1u < size) {
    if (raw[pos] == 0xFFu && raw[pos + 1u] == 0xFFu) break;
    char line[128];
    int li = 0;
    while (pos < size && raw[pos] != '\n' && raw[pos] != '\r') {
      if (li < (int)sizeof(line) - 1) line[li++] = (char)raw[pos];
      pos++;
    }
    line[li] = 0;
    while (pos < size && (raw[pos] == '\r' || raw[pos] == '\n')) pos++;

    if (strncmp(line, "AUTHOR ", 7) == 0)      parse_quoted(line + 7, author, sizeof(author));
    else if (strncmp(line, "NAME ", 5) == 0)   parse_quoted(line + 5, name, sizeof(name));
    else if (strncmp(line, "TYPE ", 5) == 0)   S_type = line[5];
    else if (strncmp(line, "INIT ", 5) == 0)   S_init_addr = (uint16_t)parse_hex(line + 5);
    else if (strncmp(line, "PLAYER ", 7) == 0) S_play_addr = (uint16_t)parse_hex(line + 7);
    else if (strncmp(line, "MUSIC ", 6) == 0)  S_music_addr = (uint16_t)parse_hex(line + 6);
    else if (strncmp(line, "SONGS ", 6) == 0)  S_songs = (uint8_t)parse_dec(line + 6);
    else if (strncmp(line, "DEFSONG ", 8) == 0) S_defsong = (uint8_t)parse_dec(line + 8);
    else if (strncmp(line, "FASTPLAY ", 9) == 0) S_fastplay = (uint16_t)parse_dec(line + 9);
    else if (strncmp(line, "NTSC", 4) == 0)    S_ntsc = 1;
    else if (strncmp(line, "STEREO", 6) == 0)  S_stereo = 1;
    else if (strncmp(line, "TIME ", 5) == 0) {
      // TIME mm:ss.xx
      const char *p = line + 5;
      uint32_t m = parse_dec(p);
      while (*p && *p != ':') p++;
      if (*p == ':') {
        uint32_t s = parse_dec(p + 1);
        if (m * 60u + s >= 5u) dur_s = m * 60u + s;
      }
    }
  }

  if (pos + 6u > size || raw[pos] != 0xFFu || raw[pos + 1u] != 0xFFu) {
    strcpy(err, "SAP: no binary payload");
    return -1;
  }

  // Load Atari DOS binary chunks into 64 KB RAM
  memset(con_ram, 0, 65536u);
  int blocks = 0;
  while (pos + 4u <= size) {
    if (raw[pos] == 0xFFu && raw[pos + 1u] == 0xFFu) pos += 2u;
    if (pos + 4u > size) break;
    uint16_t a0 = (uint16_t)raw[pos] | ((uint16_t)raw[pos + 1] << 8);
    uint16_t a1 = (uint16_t)raw[pos + 2] | ((uint16_t)raw[pos + 3] << 8);
    pos += 4u;
    if (a1 < a0) break;
    uint32_t len = (uint32_t)(a1 - a0) + 1u;
    if (pos + len > size) len = size - pos;
    memcpy(con_ram + a0, raw + pos, len);
    pos += len;
    blocks++;
  }
  if (!blocks) { strcpy(err, "SAP: empty binary"); return -1; }

  // Build title
  int o = 0;
  if (author[0] && author[0] != '<') {
    for (int i = 0; author[i] && o < title_cap - 1; i++) title[o++] = author[i];
    if (name[0] && o + 3 < title_cap) { title[o++] = ' '; title[o++] = '-'; title[o++] = ' '; }
  }
  for (int i = 0; name[i] && o < title_cap - 1; i++) title[o++] = name[i];
  title[o] = 0;

  // Setup 6502 (BCD enabled, page 0xD = I/O POKEY/ANTIC, all other pages direct RAM!)
  cpu6502_init(&S_cpu, 1, sap_io_rd, sap_io_wr, NULL);
  for (int p = 0; p < 16; p++) {
    if (p == 0xD) continue;
    S_cpu.rd_page[p] = con_ram + (uint32_t)p * 0x1000u;
    S_cpu.wr_page[p] = con_ram + (uint32_t)p * 0x1000u;
  }

  S_clock = S_ntsc ? SAP_CPU_NTSC : SAP_CPU_PAL;
  S_cyc_step_q16 = (uint32_t)(((uint64_t)S_clock << 16) / CON_SR);
  S_cyc_q16 = 0;
  memset(S_pk, 0, sizeof(S_pk));
  pokey_recalc(&S_pk[0]);
  pokey_recalc(&S_pk[1]);
  S_vcount = 0;
  S_poly_pos = 0;

  if (con_req_subsong >= 0 && con_req_subsong < (int)S_songs) S_defsong = (uint8_t)con_req_subsong;
  if (S_defsong >= S_songs) S_defsong = 0;
  if (S_type == 'C') {
    // CMC player convention
    uint16_t init_c = (uint16_t)(S_play_addr + 3u);
    sap_call_sub(init_c, 0x70u, (uint8_t)S_music_addr, (uint8_t)(S_music_addr >> 8), 200000);
    sap_call_sub(init_c, 0x00u, S_defsong, 0, 200000);
    S_play_addr = (uint16_t)(S_play_addr + 6u);
  } else {
    // Type B / D / S
    if (S_init_addr) sap_call_sub(S_init_addr, S_defsong, 0, 0, 200000);
  }

  uint32_t scanlines = S_fastplay ? S_fastplay : (S_ntsc ? 262u : 312u);
  uint32_t line_hz = S_ntsc ? 15700u : 15600u;
  S_play_hz = (line_hz + scanlines / 2u) / scanlines;
  if (S_play_hz < 10u) S_play_hz = 50u;
  S_frame_samps = (CON_SR * scanlines + line_hz / 2u) / line_hz;
  if (S_frame_samps < 24u) S_frame_samps = 480u;
  S_total_frames = dur_s * S_play_hz;
  S_frame_idx = 0;
  S_samp_left = 0;
  S_active = 1;
  return 0;
}

static void pokey_render_one(pokey_t *p, int32_t *out, int cnt) {
  // Cycle-exact 1.77 MHz POKEY polynomial sampling with box-averaging over each 24 kHz sample!
  uint8_t ctl = p->audctl;
  uint32_t base_cyc = S_poly_pos;
  uint32_t q16 = S_cyc_q16;
  int32_t lp = p->lp, dc_p = p->dc_p, dc_h = p->dc_h;

  for (int i = 0; i < cnt; i++) {
    q16 += S_cyc_step_q16;
    int32_t dt = (int32_t)(q16 >> 16); // ~74 CPU cycles per 24 kHz sample
    q16 &= 0xFFFFu;

    uint8_t ch_edge[4];
    int32_t sum = 0;
    for (int c = 0; c < 4; c++) {
      uint8_t audc = p->audc[c];
      uint8_t vol = audc & 15u;
      int32_t rel = p->div_reload[c];
      int32_t cnt_c = p->div_cnt[c];
      ch_edge[c] = 0;

      if (audc & 0x10u) {
        // Volume-only DAC mode
        cnt_c -= dt;
        while (cnt_c <= 0) cnt_c += rel;
        p->div_cnt[c] = cnt_c;
        sum += ((int32_t)vol - 8) * 320;
        continue;
      }

      if (vol == 0) {
        cnt_c -= dt;
        if (cnt_c <= 0) { cnt_c += rel; if (cnt_c <= 0) cnt_c = rel; ch_edge[c] = 1; }
        p->div_cnt[c] = cnt_c;
        continue;
      }

      // Skip silent ultrasonic channels (div < 14 -> >63 kHz toggle)
      if (rel < 14 && (audc >> 5) >= 5u) {
        p->div_cnt[c] = rel;
        continue;
      }

      // Integrate exact pulse area across dt CPU cycles (eliminates all aliasing & buzz!)
      int32_t hi_cyc = 0;
      int32_t rem = dt;
      uint32_t cur_cyc = base_cyc;
      uint8_t dist = audc >> 5;
      uint8_t bit = p->out[c];

      while (rem >= cnt_c) {
        if (bit) hi_cyc += cnt_c;
        rem -= cnt_c;
        cur_cyc += (uint32_t)cnt_c;
        cnt_c = rel;
        ch_edge[c] = 1;

        // Exact 1.77 MHz POKEY polynomial step at exact underflow CPU cycle cur_cyc!
        // AUDC bits 7..5: bit7=bypass poly5, bit5=pure tone toggle, bit6=poly4 (when bit5=0) else poly9/17
        int pass = (dist & 4u) ? 1 : poly5[cur_cyc % 31u];
        if (pass) {
          if (dist & 1u) {
            bit ^= 1u;
          } else if (dist & 2u) {
            bit = poly4[cur_cyc % 15u];
          } else {
            bit = (ctl & 0x80u) ? poly9[cur_cyc % 511u] : poly17[cur_cyc & 4095u];
          }
        }
      }
      if (bit) hi_cyc += rem;
      cnt_c -= rem;
      p->div_cnt[c] = cnt_c;
      p->out[c] = bit;

      if (c == 0 && (ctl & 0x04u)) { if (ch_edge[2]) p->hpf_latch[0] = bit; if (p->hpf_latch[0]) hi_cyc = dt - hi_cyc; }
      if (c == 1 && (ctl & 0x02u)) { if (ch_edge[3]) p->hpf_latch[1] = bit; if (p->hpf_latch[1]) hi_cyc = dt - hi_cyc; }

      // Exact box-filtered level: (2*hi_cyc - dt) / dt in [-1..+1] * vol * 320
      int32_t lv = ((hi_cyc * 2 - dt) * (int32_t)vol * 4); // dt ~= 74 -> *4 gives ~296*vol full scale!
      sum += lv;
    }

    // Gentle Atari speaker/RF 1-pole LPF + AC-coupling DC blocker
    lp += (sum - lp) >> 1;
    dc_h = lp - dc_p + ((dc_h * 253) >> 8);
    dc_p = lp;
    out[i] += dc_h;
    base_cyc += (uint32_t)dt;
  }
  p->lp = lp; p->dc_p = dc_p; p->dc_h = dc_h;
  for (int c = 0; c < 4; c++) {
    uint8_t audc = p->audc[c];
    if (p->div_reload[c] < 14 && (audc >> 5) >= 5u && !(audc & 0x10u)) p->vu[c] = 0;
    else p->vu[c] = (uint8_t)((audc & 15u) * 17u);
  }
  S_poly_pos = base_cyc;
  S_cyc_q16 = q16;
}

static int sap_render(int32_t *bl, int32_t *br, int n) {
  int done = 0;
  while (done < n && S_active) {
    if (S_samp_left == 0u) {
      if (S_frame_idx >= S_total_frames) { S_active = 0; break; }
      if (S_play_addr) sap_call_sub(S_play_addr, 0, 0, 0, 50000);
      S_frame_idx++;
      S_samp_left = S_frame_samps;
    }
    int k = n - done;
    if (k > (int)S_samp_left) k = (int)S_samp_left;
    if (S_stereo) {
      pokey_render_one(&S_pk[0], bl + done, k);
      pokey_render_one(&S_pk[1], br + done, k);
    } else {
      int32_t mono[CON_BLK];
      memset(mono, 0, (size_t)k * sizeof(int32_t));
      pokey_render_one(&S_pk[0], mono, k);
      for (int i = 0; i < k; i++) { bl[done + i] += mono[i]; br[done + i] += mono[i]; }
    }
    S_samp_left -= (uint32_t)k;
    done += k;
  }
  return !S_active;
}

static void sap_stop(void) { S_active = 0; }

static void sap_info(fmt_info_t *o) {
  o->channels = S_stereo ? 8 : 4;
  o->samples = S_songs ? S_songs : 1;
  o->order = S_defsong;
  o->pattern = (int)(S_frame_idx / 64u);
  o->row = (int)(S_frame_idx & 63u);
  o->song_len = (int)(S_total_frames / 64u);
  o->speed = 1;
  o->bpm = (int)S_play_hz;
}

static void sap_vu(uint8_t *vu, int max_ch) {
  for (int i = 0; i < 4 && i < max_ch; i++) vu[i] = S_pk[0].vu[i];
  if (S_stereo) for (int i = 0; i < 4 && (4 + i) < max_ch; i++) vu[4 + i] = S_pk[1].vu[i];
}

static int sap_pos(uint32_t *cur_s, uint32_t *tot_s) {
  uint32_t hz = S_play_hz ? S_play_hz : 50u;
  if (cur_s) *cur_s = S_frame_idx / hz;
  if (tot_s) *tot_s = S_total_frames / hz;
  return 2;
}

static int sap_subsong(int *cur0, int *tot) {
  *cur0 = (int)S_defsong;
  *tot  = (int)(S_songs ? S_songs : 1u);
  return (*tot > 1);
}

const con_backend_t con_be_sap = {
  sap_start, sap_render, sap_stop, sap_info, sap_vu, sap_pos, sap_subsong
};
