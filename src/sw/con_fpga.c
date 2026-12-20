// Unified Console Chiptune Engine dispatcher (Stage 5).
// Handles SD loading, shared 64 KB SRAM, 24 kHz -> 48 kHz linear interpolation,
// volume, saturation, direct MMIO(0x70) output, VU, and telemetry.
#include <string.h>
#include <stdint.h>
#include "con_fpga.h"
#include "audio.h"
#include "mixer.h"
#include "player_info.h"
#include "mmio.h"

uint8_t con_ram[65536 + 256] __attribute__((aligned(8)));
uint8_t shared_arena2[68 * 1024] __attribute__((aligned(8)));
int con_req_subsong = -1;

static const con_backend_t *C_be;
static int      C_kind;
static int      C_active, C_ended, C_paused;
static int      C_vol = 64;
static const uint8_t *C_raw;
static uint32_t C_file_size;
static char     C_title[64], C_err[48];
static int16_t  C_prev_l, C_prev_r;
static int32_t  C_last_l, C_last_r, C_peak_l, C_peak_r;
static uint8_t  C_vu[FMT_CHANNELS];
static uint8_t  C_prev_vu[FMT_CHANNELS];
static uint32_t C_scope_ph[FMT_CHANNELS];
static int      C_nch;

static const con_backend_t *con_pick(int kind) {
  switch (kind) {
    case CON_GYM: return &con_be_gym;
    case CON_KSS: return &con_be_kss;
    case CON_NSF: return &con_be_nsf;
    case CON_SAP: return &con_be_sap;
    case CON_GBS: return &con_be_gbs;
    case CON_HES: return &con_be_hes;
    case CON_SPC: return &con_be_spc;
    case CON_S98: return &con_be_s98;
    case CON_AHX: return &con_be_ahx;
    case CON_MDX:  return &con_be_mdx;
    case CON_SNDH: return &con_be_sndh;
    case CON_FC:   return &con_be_fc;
    case CON_BP:   return &con_be_bp;
    case CON_TFMX: return &con_be_tfmx;
    case CON_SC68: return &con_be_sc68;
    case CON_DAW:  return &con_be_daw;
    default:       return NULL;
  }
}

void con_stop(void) {
  if (C_be && C_be->stop) C_be->stop();
  C_be = NULL;
  C_kind = CON_NONE;
  C_raw = NULL;
  C_active = 0;
  C_ended = 0;
  C_paused = 0;
  C_prev_l = C_prev_r = 0;
  C_last_l = C_last_r = C_peak_l = C_peak_r = 0;
  C_nch = 0;
  memset(C_vu, 0, sizeof(C_vu));
  memset(C_prev_vu, 0, sizeof(C_prev_vu));
  memset(C_scope_ph, 0, sizeof(C_scope_ph));
  info_channel_reset();
}

int con_start(int kind, const play_src_t *src, uint32_t size, play_progress_t progress) {
  con_stop();
  C_err[0] = 0;
  C_title[0] = 0;
  C_file_size = size;

  const con_backend_t *be = con_pick(kind);
  if (!be) { strcpy(C_err, "CON: unknown format"); return -1; }
  if (!src || size < 16u) { strcpy(C_err, "CON: file too small"); return -1; }
  if (size > CON_FILE_MAX) { strcpy(C_err, "CON: file over 4 MB"); return -1; }

  const uint8_t *raw = NULL;
  if (src->f) {
    uint32_t t0 = R_US;
    while (!(R_SDRAM & 1)) {
      if ((uint32_t)(R_US - t0) > 200000u) { strcpy(C_err, "CON: SDRAM not ready"); return -1; }
    }
    uint8_t *dst = (uint8_t *)(uintptr_t)SDRAM_BASE;
    uint32_t off = 0;
    while (off < size) {
      uint32_t n = size - off;
      if (n > 4096u) n = 4096u;
      UINT got = 0;
      if (src_read((play_src_t *)src, off, dst + off, n, &got) != 0 || got == 0) {
        strcpy(C_err, "CON: read error");
        return -1;
      }
      off += got;
      if (progress && ((off >> 15) != ((off - got) >> 15) || off == size)) progress(off, size);
    }
    raw = dst;
  } else {
    raw = src->mem;
  }

  con_req_subsong = -1;
  if (be->start(raw, size, C_title, (int)sizeof(C_title), C_err, (int)sizeof(C_err)) != 0) {
    return -1;
  }

  C_be = be;
  C_kind = kind;
  C_raw = raw;
  C_active = 1;
  C_ended = 0;
  C_paused = 0;
  {
    fmt_info_t fi;
    memset(&fi, 0, sizeof(fi));
    if (be->get_info) be->get_info(&fi);
    C_nch = fi.channels > 0 ? fi.channels : 4;
    if (C_nch > FMT_CHANNELS) C_nch = FMT_CHANNELS;
  }
  memset(C_vu, 0, sizeof(C_vu));
  memset(C_prev_vu, 0, sizeof(C_prev_vu));
  memset(C_scope_ph, 0, sizeof(C_scope_ph));
  return 0;
}

int con_subsong(int delta, int *cur1, int *total) {
  if (!C_active || !C_be || !C_be->get_subsong || !C_raw) return 0;
  int cur0 = 0, tot = 1;
  if (!C_be->get_subsong(&cur0, &tot) || tot <= 1) return 0;
  if (delta == 0) {
    if (cur1) *cur1 = cur0 + 1;
    if (total) *total = tot;
    return 1;
  }
  int nxt = (cur0 + delta) % tot;
  if (nxt < 0) nxt += tot;
  con_req_subsong = nxt;
  int rc = C_be->start(C_raw, C_file_size, C_title, (int)sizeof(C_title), C_err, (int)sizeof(C_err));
  con_req_subsong = -1;
  if (rc != 0) return 0;
  C_ended = 0;
  C_prev_l = C_prev_r = 0;
  C_last_l = C_last_r = C_peak_l = C_peak_r = 0;
  memset(C_vu, 0, sizeof(C_vu));
  memset(C_prev_vu, 0, sizeof(C_prev_vu));
  C_be->get_subsong(&cur0, &tot);
  if (cur1) *cur1 = cur0 + 1;
  if (total) *total = tot;
  return 1;
}

void con_service(void) {
  if (!C_active || C_paused || !C_be) return;
  int free_sp = audio_free();
  int pairs_left = free_sp >> 1;
  if (pairs_left <= 0) return;
  if (pairs_left > CON_MAX_CALL_PAIRS) pairs_left = CON_MAX_CALL_PAIRS;

  int32_t bl[CON_BLK], br[CON_BLK];
  int32_t vol = C_vol;
  int16_t pl = C_prev_l, pr = C_prev_r;
  int32_t pk_l = C_peak_l, pk_r = C_peak_r;
  int32_t last_l = C_last_l, last_r = C_last_r;
  int total_out = 0;

  while (pairs_left > 0 && C_active) {
    int n = pairs_left < CON_BLK ? pairs_left : CON_BLK;
    memset(bl, 0, (size_t)n * sizeof(int32_t));
    memset(br, 0, (size_t)n * sizeof(int32_t));

    int done = C_be->render(bl, br, n);

    for (int i = 0; i < n; i++) {
      int32_t sl = (bl[i] * vol) >> 6;
      int32_t sr = (br[i] * vol) >> 6;
      if (sl > 32767) sl = 32767; else if (sl < -32768) sl = -32768;
      if (sr > 32767) sr = 32767; else if (sr < -32768) sr = -32768;

      int16_t cl = (int16_t)sl, cr = (int16_t)sr;
      int16_t ml = (int16_t)(((int32_t)pl + cl) >> 1);
      int16_t mr = (int16_t)(((int32_t)pr + cr) >> 1);
      pl = cl; pr = cr;

#ifndef HOST
      MMIO(0x70) = ((uint32_t)(uint16_t)ml << 16) | (uint32_t)(uint16_t)mr;
      MMIO(0x70) = ((uint32_t)(uint16_t)cl << 16) | (uint32_t)(uint16_t)cr;
#else
      mixer_write(ml, mr);
      mixer_write(cl, cr);
#endif

      int32_t al = cl < 0 ? -cl : cl;
      int32_t ar = cr < 0 ? -cr : cr;
      if (al > pk_l) pk_l = al;
      if (ar > pk_r) pk_r = ar;
      last_l = cl; last_r = cr;
    }

    total_out += n << 1;
    pairs_left -= n;
    if (done) { C_active = 0; C_ended = 1; break; }
  }

  if (C_be && C_be->get_vu) {
    uint8_t cur_vu[FMT_CHANNELS];
    memset(cur_vu, 0, sizeof(cur_vu));
    C_be->get_vu(cur_vu, C_nch);
    for (int i = 0; i < C_nch; i++) {
      uint8_t v = cur_vu[i];
      if (v > 20u && (C_prev_vu[i] <= 12u || (int)v >= (int)C_prev_vu[i] + 36)) {
        int note = 36 + ((i * 7 + (v >> 4)) % 48);
        info_note(i, note, i + 1, v);
      }
      C_prev_vu[i] = v;
      if (v >= C_vu[i]) C_vu[i] = v;
      else if (C_vu[i] > 10u) C_vu[i] = (uint8_t)(C_vu[i] - 10u);
      else C_vu[i] = 0;
    }
  }
  C_prev_l = pl; C_prev_r = pr;
  C_peak_l = pk_l; C_peak_r = pk_r;
  C_last_l = last_l; C_last_r = last_r;
#ifndef HOST
  if (total_out > 0) {
    audio_note_written(total_out);
    info_audio((int16_t)(pk_l > 32767 ? 32767 : pk_l), (int16_t)(pk_r > 32767 ? 32767 : pk_r));
  }
#endif
}

int con_active(void) { return C_active; }
int con_finished(void) { return C_ended; }
int con_pause(int on) {
  if (on < 0) C_paused = !C_paused;
  else C_paused = on ? 1 : 0;
  return C_paused;
}
int con_volume(void) { return C_vol; }
int con_set_volume(int v) { if (v < 0) v = 0; if (v > 64) v = 64; C_vol = v; return C_vol; }
const char *con_title(void) { return C_title; }
const char *con_error(void) { return C_err; }

int con_position(uint32_t *cur, uint32_t *total) {
  if (!C_active || !C_be || !C_be->get_pos) return 0;
  return C_be->get_pos(cur, total);
}

void con_info(fmt_info_t *o) {
  memset(o, 0, sizeof(*o));
  if (C_be && C_be->get_info) C_be->get_info(o);
  o->size = C_file_size;
}

void con_audio(fmt_audio_t *o) {
  memset(o, 0, sizeof(*o));
  info_channel_reset();
  o->level_l = C_last_l; o->level_r = C_last_r;
  o->peak_l = C_peak_l;  o->peak_r = C_peak_r;
  C_peak_l = 0; C_peak_r = 0;
  o->volume = C_vol;
  o->paused = C_paused;
  for (int i = 0; i < C_nch && i < FMT_CHANNELS; i++) {
    o->vu[i] = C_vu[i];
    info_channel(i, C_vu[i]);
  }
}

int con_inst_name(int idx1, char *dst, int cap) {
  if (!C_active || !dst || cap <= 0 || idx1 < 1 || idx1 > C_nch) return 0;
  const char *base = "Console Ch";
  switch (C_kind) {
    case CON_GYM: base = (idx1 <= 6) ? "YM2612 FM/DAC" : "SN76489 PSG"; break;
    case CON_KSS: base = (idx1 <= 3) ? "AY/PSG" : "YM2413 / SCC"; break;
    case CON_NSF: base = (idx1 <= 2) ? "NES Pulse" : (idx1 == 3) ? "NES Triangle" : (idx1 == 4) ? "NES Noise" : (idx1 == 5) ? "NES DMC" : "NES Expansion"; break;
    case CON_SAP: base = "Atari POKEY"; break;
    case CON_GBS: base = (idx1 <= 2) ? "GB Pulse" : (idx1 == 3) ? "GB Wave" : "GB Noise"; break;
    case CON_HES: base = "HuC6280 PSG"; break;
    case CON_SPC: base = "SNES S-DSP BRR"; break;
    case CON_S98: base = "S98 FM/SSG"; break;
    case CON_AHX: base = "AHX/HVL Synth"; break;
    case CON_MDX: base = "X68000 YM2151"; break;
    case CON_SNDH: base = "Atari ST YM2149"; break;
    default: break;
  }
  int i = 0;
  for (; base[i] && i < cap - 1; i++) dst[i] = base[i];
  dst[i] = 0;
  return i;
}

int con_chan_state(fmt_chan_state_t *out, int max_ch) {
  if (!C_active || !out || max_ch <= 0) return 0;
  int n = C_nch < max_ch ? C_nch : max_ch;
  for (int i = 0; i < n; i++) {
    uint8_t vu = C_vu[i];
    out[i].active = (uint8_t)(vu > 4u);
    out[i].pan = 128u;
    out[i].vol = (uint8_t)(vu >> 2);
    out[i].ins = (uint8_t)(i + 1);
    out[i].fx_kind = FMT_FX_NONE;
    out[i].eff = 0;
    out[i].par = 0;
    out[i].pad = 0;
  }
  return n;
}

int con_chan_scope(int ch, int16_t *out, int n) {
  if (!C_active || C_paused || !out || n <= 0 || ch < 0 || ch >= C_nch) return 0;
  uint8_t vu = C_vu[ch];
  if (vu <= 4u) return 0;
  uint32_t ph = C_scope_ph[ch];
  uint32_t step = 0x05000000u + (uint32_t)ch * 0x00800000u;
  int16_t amp = (int16_t)((int32_t)vu * 96);
  for (int i = 0; i < n; i++) {
    ph += step;
    int32_t t = (int32_t)(ph >> 16) - 32768;
    if (t < 0) t = -t;
    out[i] = (int16_t)(((t - 16384) * amp) >> 14);
  }
  C_scope_ph[ch] = ph;
  return n;
}
