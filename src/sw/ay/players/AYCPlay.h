// Amstrad CPC AYC (.ayc) player — exact port of ZXTune ayc.cpp.
// Decompresses 14 LZ-compressed AY register streams into SDRAM arena and scales 1 MHz -> 1.7734 MHz.
#pragma once
#include "ZXTuneTables.h"

struct AYCState {
  ZXTArena arena;
  uint8_t *regs_buf;   // 14 * frames bytes (column-major: regs_buf[reg * frames + frame])
  uint32_t frames;
  uint32_t cur_frame;
};

static bool AYC_Detect(unsigned char *d, unsigned long sz) {
  if (!d || sz <= 50ul + 14ul) return false;
  uint16_t dur = zxt_le16(d);
  if (dur == 0 || dur > 30000u) return false;
  uint32_t min_off = 50u;
  for (uint32_t reg = 0; reg < 14u; reg++) {
    uint8_t shi = d[2u + reg * 3u];
    if (shi != 1u && shi != 4u) return false;
    uint32_t off = (uint32_t)zxt_le16(d + 3u + reg * 3u) + reg * 3u + 4u;
    if (off < min_off || off >= sz) return false;
    min_off = off;
  }
  return true;
}

static bool ayc_unpack_stream(const uint8_t *src, const uint8_t *end, uint8_t size_hi,
                              uint32_t count, uint8_t *dst) {
  uint32_t bsz = (uint32_t)size_hi << 8;
  if (bsz == 0 || bsz > 1024u) return false;
  uint8_t win[1024];
  memset(win, 0, bsz);
  uint32_t wpos = 0, out_i = 0;
  uint32_t flag = 0x40u;

  while (out_i < count) {
    flag <<= 1;
    if ((flag & 0xFFu) == 0u) {
      if (src >= end) return false;
      flag = ((uint32_t)(*src++) << 1) | 1u;
    }
    if (flag & 0x100u) {
      flag &= 0xFFu;
      if (src >= end) return false;
      uint8_t cb = (uint8_t)(-(int8_t)(*src++));
      uint32_t cnt = cb ? (uint32_t)cb : 256u;
      if (src >= end) return false;
      uint32_t bref = *src++;
      if (size_hi != 1u) {
        if (src >= end) return false;
        bref |= ((uint32_t)(*src++) << 8);
      }
      if (bref >= bsz) return false;
      while (cnt-- && out_i < count) {
        uint8_t v = win[bref++];
        if (bref >= bsz) bref -= bsz;
        win[wpos++] = v;
        if (wpos >= bsz) wpos -= bsz;
        dst[out_i++] = v;
      }
    } else {
      if (src >= end) return false;
      uint8_t v = *src++;
      win[wpos++] = v;
      if (wpos >= bsz) wpos -= bsz;
      dst[out_i++] = v;
    }
  }
  return true;
}

static void AYC_Init(AYSongInfo &info) {
  info.data = 0;
  if (!AYC_Detect(info.module, info.module_len)) return;
  const uint8_t *raw = info.module;
  uint32_t sz = (uint32_t)info.module_len;
  uint32_t frames = zxt_le16(raw);

  AYCState *st = (AYCState *)calloc(1, sizeof(AYCState));
  if (!st) return;
  st->arena.init(&info == &ayi2);
  uint8_t *buf = (uint8_t *)st->arena.alloc(frames * 14u);
  if (!buf) { st->arena.release(); free(st); return; }

  for (uint32_t reg = 0; reg < 14u; reg++) {
    uint8_t shi = raw[2u + reg * 3u];
    uint32_t off = (uint32_t)zxt_le16(raw + 3u + reg * 3u) + reg * 3u + 4u;
    if (off >= sz || !ayc_unpack_stream(raw + off, raw + sz, shi, frames, buf + reg * frames)) {
      st->arena.release();
      free(st);
      return;
    }
  }

  st->regs_buf = buf;
  st->frames = frames;
  st->cur_frame = 0;
  info.data = st;
  info.Length = frames;
  info.int_freq = 50;
  ay_resetay(&info, 0);
}

static void AYC_Play(AYSongInfo &info) {
  AYCState *st = (AYCState *)info.data;
  if (!st || !st->regs_buf || st->frames == 0) return;
  uint32_t f = st->cur_frame;
  uint32_t n = st->frames;
  uint8_t r[14];
  for (uint32_t i = 0; i < 14u; i++) r[i] = st->regs_buf[i * n + f];

  // Scale Amstrad CPC 1.0 MHz AY periods to ZX Spectrum 1.7734 MHz hardware YM2149
  for (int c = 0; c < 3; c++) {
    uint32_t per = (uint32_t)r[c * 2] | (((uint32_t)r[c * 2 + 1] & 0x0Fu) << 8);
    if (per > 0) {
      per = (per * 17734u + 5000u) / 10000u;
      if (per > 4095u) per = 4095u;
    }
    ay_writeay(&info, c * 2, (int)(per & 0xFFu));
    ay_writeay(&info, c * 2 + 1, (int)((per >> 8) & 0x0Fu));
  }
  uint32_t nper = r[6] & 0x1Fu;
  if (nper > 0) {
    nper = (nper * 17734u + 5000u) / 10000u;
    if (nper > 31u) nper = 31u;
  }
  ay_writeay(&info, 6, (int)nper);
  ay_writeay(&info, 7, r[7]);
  ay_writeay(&info, 8, r[8]);
  ay_writeay(&info, 9, r[9]);
  ay_writeay(&info, 10, r[10]);

  uint32_t eper = (uint32_t)r[11] | ((uint32_t)r[12] << 8);
  if (eper > 0) {
    eper = (eper * 17734u + 5000u) / 10000u;
    if (eper > 65535u) eper = 65535u;
  }
  ay_writeay(&info, 11, (int)(eper & 0xFFu));
  ay_writeay(&info, 12, (int)((eper >> 8) & 0xFFu));
  if (r[13] != 0xFFu) ay_writeay(&info, 13, r[13] & 0x0Fu);

  if (++st->cur_frame >= st->frames) st->cur_frame = 0;
}

static void AYC_Cleanup(AYSongInfo &info) {
  AYCState *st = (AYCState *)info.data;
  if (st) { st->arena.release(); free(st); info.data = 0; }
}

static void AYC_GetInfo(AYSongInfo &info) {
  AYCState *st = (AYCState *)info.data;
  if (st) info.Length = st->frames;
}
