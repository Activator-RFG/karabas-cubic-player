// Sega Genesis / Mega Drive (.gym) console backend:
// Supports raw GYM, GYMX header (metadata + loop point), and zlib-compressed GYMX.
// Synthesizes YM2612 (6-ch 4-op FM + 8-bit DAC) + SN76489 PSG at 24 kHz via vgm_chips.
#include <string.h>
#include <stdint.h>
#include "con_fpga.h"
#include "vgm_chips.h"

extern size_t libxmp_tinfl_decompress_mem_to_mem(void *pOut_buf, size_t out_buf_len,
                                                 const void *pSrc_buf, size_t src_buf_len, int flags);
#define GYM_TINFL_FAILED ((size_t)(-1))
#define GYM_UNP_CAP      (8u * 1024u * 1024u)
#define GYM_FRAME_SAMPS  400u // 60 Hz at 24,000 Hz

static vgm_ym2612_t G_ym;
static vgm_sn_t     G_sn;
static const uint8_t *G_data;
static uint32_t G_len;
static uint32_t G_pos;
static uint32_t G_loop_frame;
static uint32_t G_loop_pos;
static uint32_t G_cur_frame;
static uint32_t G_total_frames;
static uint32_t G_samp_left;
static uint32_t G_loops_done;
static uint8_t  G_active;

static uint32_t rd_le32(const uint8_t *p) {
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void cpy_trim(char *dst, int cap, const uint8_t *src, int maxn) {
  int o = 0;
  for (int i = 0; i < maxn && src[i] && o < cap - 1; i++) {
    uint8_t c = src[i];
    if (c >= 0x20 && c < 0x7F) dst[o++] = (char)c;
  }
  while (o > 0 && dst[o - 1] == ' ') o--;
  dst[o] = 0;
}

static int gym_start(const uint8_t *raw, uint32_t size, char *title, int title_cap, char *err, int err_cap) {
  (void)err_cap;
  G_active = 0;
  if (!raw || size < 16u) { strcpy(err, "GYM: file too small"); return -1; }

  const uint8_t *stream = raw;
  uint32_t stream_len = size;
  G_loop_frame = 0;
  title[0] = 0;

  if (size >= 428u && memcmp(raw, "GYMX", 4) == 0) {
    char song[36], game[36];
    cpy_trim(song, sizeof(song), raw + 4, 32);
    cpy_trim(game, sizeof(game), raw + 36, 32);
    int o = 0;
    if (game[0]) {
      for (int i = 0; game[i] && o < title_cap - 1; i++) title[o++] = game[i];
      if (song[0] && o + 3 < title_cap) { title[o++] = ' '; title[o++] = '-'; title[o++] = ' '; }
    }
    for (int i = 0; song[i] && o < title_cap - 1; i++) title[o++] = song[i];
    title[o] = 0;

    G_loop_frame = rd_le32(raw + 420);
    uint32_t packed = rd_le32(raw + 424);
    if (packed != 0u) {
      uint8_t *dst = (uint8_t *)(uintptr_t)CON_UNP_BASE;
      // Flag 1 = TINFL_FLAG_PARSE_ZLIB_HEADER
      size_t got = libxmp_tinfl_decompress_mem_to_mem(dst, GYM_UNP_CAP, raw + 428, size - 428u, 1);
      if (got == GYM_TINFL_FAILED || got == 0) {
        // Fallback: raw deflate without zlib header
        got = libxmp_tinfl_decompress_mem_to_mem(dst, GYM_UNP_CAP, raw + 428, size - 428u, 0);
      }
      if (got == GYM_TINFL_FAILED || got == 0) {
        strcpy(err, "GYM: inflate failed");
        return -1;
      }
      stream = dst;
      stream_len = (uint32_t)got;
    } else {
      stream = raw + 428;
      stream_len = size - 428u;
    }
  }

  // Scan stream once to count frames and locate loop byte offset
  uint32_t frames = 0, p = 0, loop_off = 0;
  while (p < stream_len) {
    uint8_t cmd = stream[p++];
    if (cmd == 0x00u) {
      frames++;
      if (G_loop_frame && frames == G_loop_frame) loop_off = p;
    } else if (cmd == 0x01u || cmd == 0x02u) {
      p += 2u;
    } else if (cmd == 0x03u) {
      p += 1u;
    } else {
      break;
    }
  }
  if (frames == 0) { strcpy(err, "GYM: no frames"); return -1; }

  vgm_ym2612_init(&G_ym, 7670454u);
  vgm_sn_init(&G_sn, 3579545u, 0x0009u, 16u);
  G_data = stream;
  G_len = stream_len;
  G_pos = 0;
  G_loop_pos = loop_off;
  G_cur_frame = 0;
  G_total_frames = frames;
  G_samp_left = 0;
  G_loops_done = 0;
  G_active = 1;
  return 0;
}

static void gym_step_events(void) {
  while (G_pos < G_len) {
    uint8_t cmd = G_data[G_pos++];
    if (cmd == 0x00u) {
      G_cur_frame++;
      G_samp_left = GYM_FRAME_SAMPS;
      return;
    } else if (cmd == 0x01u) {
      if (G_pos + 2u > G_len) break;
      uint8_t reg = G_data[G_pos++];
      uint8_t val = G_data[G_pos++];
      if (reg == 0x2Au) vgm_ym2612_dac(&G_ym, val);
      else vgm_ym2612_write(&G_ym, 0, reg, val);
    } else if (cmd == 0x02u) {
      if (G_pos + 2u > G_len) break;
      uint8_t reg = G_data[G_pos++];
      uint8_t val = G_data[G_pos++];
      vgm_ym2612_write(&G_ym, 1, reg, val);
    } else if (cmd == 0x03u) {
      if (G_pos + 1u > G_len) break;
      vgm_sn_write(&G_sn, G_data[G_pos++]);
    } else {
      break;
    }
  }
  // End of stream
  if (G_loop_frame && G_loop_pos < G_len && G_loops_done < 1u) {
    G_loops_done++;
    G_pos = G_loop_pos;
    G_cur_frame = G_loop_frame;
    G_samp_left = GYM_FRAME_SAMPS;
  } else {
    G_active = 0;
  }
}

static int gym_render(int32_t *bl, int32_t *br, int n) {
  int done = 0;
  while (done < n && G_active) {
    if (G_samp_left == 0u) {
      gym_step_events();
      if (!G_active) break;
    }
    int k = n - done;
    if (k > (int)G_samp_left) k = (int)G_samp_left;
    vgm_ym2612_render(&G_ym, bl + done, br + done, k);
    vgm_sn_render(&G_sn, bl + done, br + done, k);
    G_samp_left -= (uint32_t)k;
    done += k;
  }
  return !G_active;
}

static void gym_stop(void) { G_active = 0; }

static void gym_info(fmt_info_t *o) {
  o->channels = 10; // 6 FM + 4 PSG
  o->samples = 1;
  o->order = 0;
  o->pattern = (int)(G_cur_frame / 64u);
  o->row = (int)(G_cur_frame & 63u);
  o->song_len = (int)(G_total_frames / 64u);
  o->speed = 1;
  o->bpm = 60;
}

static void gym_vu(uint8_t *vu, int max_ch) {
  for (int i = 0; i < 6 && i < max_ch; i++) vu[i] = G_ym.ch[i].vu;
  if (G_ym.dac_en && max_ch >= 6 && G_ym.dac_vu > vu[5]) vu[5] = G_ym.dac_vu;
  for (int i = 0; i < 4 && (6 + i) < max_ch; i++) vu[6 + i] = G_sn.vu[i];
}

static int gym_pos(uint32_t *cur_s, uint32_t *tot_s) {
  if (cur_s) *cur_s = G_cur_frame / 60u;
  if (tot_s) *tot_s = G_total_frames / 60u;
  return 2;
}

const con_backend_t con_be_gym = {
  gym_start, gym_render, gym_stop, gym_info, gym_vu, gym_pos
};
