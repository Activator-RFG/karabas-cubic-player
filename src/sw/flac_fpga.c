// Lossless FLAC player (pure-integer dr_flac, 8/16/24-bit, mono/stereo, 8..96 kHz)
// Stages file into 32 MB SDRAM, reads via aligned 32-bit SDRAM->SRAM callback,
// decodes 1 small chunk per service call, and emits straight to the 48 kHz DAC FIFO.
#include <string.h>
#include <stdint.h>
#include <stdlib.h>

#define DR_FLAC_IMPLEMENTATION
#define DR_FLAC_NO_STDIO
#define DR_FLAC_NO_OGG
#define DR_FLAC_NO_CRC
#include "flac/dr_flac.h"

#include "flac_fpga.h"
#include "mmio.h"
#include "audio.h"
#include "player_info.h"
#include "resample.h"
#include "sdram_fast.h"

#define FLAC_OUT_RATE 48000u
#define FLAC_CHUNK    512

typedef struct {
  const uint8_t *base;
  uint32_t size;
  uint32_t pos;
} flac_mem_t;

static drflac  *F_dec = NULL;
static flac_mem_t F_mem;
static uint32_t F_rate = 44100;
static uint32_t F_chn = 2;
static uint32_t F_bps = 16;
static uint64_t F_total_frames = 0;
static uint64_t F_played_frames = 0;
static uint32_t F_file_size = 0;
static int      F_active = 0;
static int      F_ended = 0;
static int      F_paused = 0;
static int      F_vol = 64;
static char     F_err[48];
static char     F_title[128];
static char     F_artist[64];
static char     F_track[80];
static rs_t     F_rs;
static int32_t  F_last_l = 0, F_last_r = 0, F_peak_l = 0, F_peak_r = 0;
static uint8_t  F_vu[FMT_CHANNELS];
static int16_t  F_pcm[FLAC_CHUNK * 8] __attribute__((aligned(4)));

static void flac_set_err(const char *s) {
  int i = 0;
  for (; s && s[i] && i < (int)sizeof(F_err) - 1; i++) F_err[i] = s[i];
  F_err[i] = 0;
}

static size_t flac_cb_read(void *pUserData, void *pBufferOut, size_t bytesToRead) {
  flac_mem_t *m = (flac_mem_t *)pUserData;
  if (!m || !bytesToRead) return 0;
  uint32_t rem = (m->pos < m->size) ? (m->size - m->pos) : 0u;
  uint32_t take = (bytesToRead > (size_t)rem) ? rem : (uint32_t)bytesToRead;
  if (take > 0u) {
    sdram_copy_fast((uint8_t *)pBufferOut, m->base + m->pos, take);
    m->pos += take;
  }
  return (size_t)take;
}

static drflac_bool32 flac_cb_seek(void *pUserData, int offset, drflac_seek_origin origin) {
  flac_mem_t *m = (flac_mem_t *)pUserData;
  if (!m) return DRFLAC_FALSE;
  int64_t np = 0;
  if (origin == DRFLAC_SEEK_SET) np = (int64_t)offset;
  else if (origin == DRFLAC_SEEK_CUR) np = (int64_t)m->pos + (int64_t)offset;
  else if (origin == DRFLAC_SEEK_END) np = (int64_t)m->size + (int64_t)offset;
  else return DRFLAC_FALSE;
  if (np < 0 || np > (int64_t)m->size) return DRFLAC_FALSE;
  m->pos = (uint32_t)np;
  return DRFLAC_TRUE;
}

static drflac_bool32 flac_cb_tell(void *pUserData, drflac_int64 *pCursor) {
  flac_mem_t *m = (flac_mem_t *)pUserData;
  if (!m || !pCursor) return DRFLAC_FALSE;
  *pCursor = (drflac_int64)m->pos;
  return DRFLAC_TRUE;
}

static int ci_starts(const char *s, uint32_t len, const char *pfx) {
  uint32_t i = 0;
  while (pfx[i]) {
    if (i >= len) return 0;
    char a = s[i], b = pfx[i];
    if (a >= 'a' && a <= 'z') a = (char)(a - 32);
    if (b >= 'a' && b <= 'z') b = (char)(b - 32);
    if (a != b) return 0;
    i++;
  }
  return 1;
}

static void copy_tag(char *dst, int cap, const char *src, uint32_t len) {
  int o = 0;
  for (uint32_t i = 0; i < len && o < cap - 1; i++) {
    uint8_t c = (uint8_t)src[i];
    if (c >= 0x20) dst[o++] = (char)c;
  }
  while (o > 0 && dst[o - 1] == ' ') o--;
  dst[o] = 0;
}

static void flac_meta_cb(void *pUserData, drflac_metadata *pMetadata) {
  (void)pUserData;
  if (pMetadata->type != DRFLAC_METADATA_BLOCK_TYPE_VORBIS_COMMENT) return;
  drflac_vorbis_comment_iterator it;
  drflac_init_vorbis_comment_iterator(&it,
      pMetadata->data.vorbis_comment.commentCount,
      pMetadata->data.vorbis_comment.pComments);
  drflac_uint32 clen = 0;
  const char *cstr;
  while ((cstr = drflac_next_vorbis_comment(&it, &clen)) != NULL) {
    if (ci_starts(cstr, clen, "TITLE=") && !F_track[0]) {
      copy_tag(F_track, sizeof(F_track), cstr + 6, clen - 6);
    } else if (ci_starts(cstr, clen, "ARTIST=") && !F_artist[0]) {
      copy_tag(F_artist, sizeof(F_artist), cstr + 7, clen - 7);
    }
  }
}

void flac_fpga_stop(void) {
  if (F_dec) {
    drflac_close(F_dec);
    F_dec = NULL;
  }
  F_active = 0;
  F_ended = 0;
  F_paused = 0;
  F_played_frames = F_total_frames = 0;
  F_last_l = F_last_r = F_peak_l = F_peak_r = 0;
  memset(F_vu, 0, sizeof(F_vu));
  memset(&F_rs, 0, sizeof(F_rs));
}

int flac_fpga_start(const play_src_t *src, uint32_t size, play_progress_t progress) {
  flac_fpga_stop();
  if (!src || size < 42) { flac_set_err("FLAC: file too small"); return -1; }
  if (size > SDRAM_FILE_MAX) { flac_set_err("FLAC: over 32 MB"); return -1; }

  const uint8_t *buf = NULL;
  if (src->f) {
    uint32_t t0 = R_US;
    while (!(R_SDRAM & 1)) {
      if ((uint32_t)(R_US - t0) > 200000u) { flac_set_err("FLAC: SDRAM not ready"); return -1; }
    }
    uint8_t *dst = (uint8_t *)SDRAM_BASE;
    uint32_t off = 0;
    while (off < size) {
      uint32_t n = size - off;
      if (n > 8192u) n = 8192u;
      UINT got = 0;
      if (src_read((play_src_t *)src, off, dst + off, n, &got) != 0 || got == 0) {
        flac_set_err("FLAC: read error");
        return -1;
      }
      off += got;
      if (progress && ((off >> 16) != ((off - got) >> 16) || off == size)) progress(off, size);
    }
    buf = dst;
  } else {
    buf = src->mem;
  }

  F_mem.base = buf;
  F_mem.size = size;
  F_mem.pos = 0;

  F_title[0] = F_artist[0] = F_track[0] = 0;
  F_dec = drflac_open_with_metadata(flac_cb_read, flac_cb_seek, flac_cb_tell, flac_meta_cb, &F_mem, NULL);
  if (!F_dec) {
    flac_set_err("FLAC: bad stream");
    return -1;
  }
  if (F_dec->channels == 0 || F_dec->channels > 8 || F_dec->sampleRate < 4000u || F_dec->sampleRate > 192000u) {
    flac_set_err("FLAC: unsupported rate/ch");
    flac_fpga_stop();
    return -1;
  }

  F_rate = F_dec->sampleRate;
  F_chn  = F_dec->channels;
  F_bps  = F_dec->bitsPerSample;
  F_total_frames = F_dec->totalPCMFrameCount;
  F_played_frames = 0;
  F_file_size = size;

  if (F_artist[0] && F_track[0]) {
    int o = 0;
    for (int i = 0; F_artist[i] && o < (int)sizeof(F_title) - 5; i++) F_title[o++] = F_artist[i];
    F_title[o++] = ' '; F_title[o++] = '-'; F_title[o++] = ' ';
    for (int i = 0; F_track[i] && o < (int)sizeof(F_title) - 1; i++) F_title[o++] = F_track[i];
    F_title[o] = 0;
  } else if (F_track[0]) {
    int o = 0;
    for (int i = 0; F_track[i] && o < (int)sizeof(F_title) - 1; i++) F_title[o++] = F_track[i];
    F_title[o] = 0;
  }

  rs_init(&F_rs, F_rate);
  info_begin();
  F_active = 1;
  F_ended = 0;
  F_paused = 0;
  F_err[0] = 0;
  return 0;
}

__attribute__((noinline)) void flac_fpga_service(void) {
  if (!F_active || F_paused || F_ended || !F_dec) return;

  // Decode at most ONE 512-frame chunk per call so keys and UI never wait.
  uint32_t need = (F_rate < 24000u) ? 3200u : 1200u;
  if ((uint32_t)audio_free() < need) return;

  drflac_uint64 got = drflac_read_pcm_frames_s16(F_dec, FLAC_CHUNK, F_pcm);
  if (got == 0) {
    F_ended = 1;
    F_active = 0;
    return;
  }
  F_played_frames += got;
  pcm_emit_to_fifo(F_pcm, (int)got, (int)F_chn, F_rate, F_vol,
                   &F_rs, &F_last_l, &F_last_r, &F_peak_l, &F_peak_r);
}

int flac_fpga_active(void)   { return F_active; }
int flac_fpga_finished(void) { return F_ended; }
const char *flac_fpga_error(void) { return F_err; }
const char *flac_fpga_title(void) { return F_title; }

int flac_fpga_position(uint32_t *cur, uint32_t *total) {
  if (!F_active || !F_rate) return 0;
  if (cur) *cur = (uint32_t)(F_played_frames / F_rate);
  if (total) *total = (uint32_t)(F_total_frames / F_rate);
  return 2;
}

void flac_fpga_info(fmt_info_t *o) {
  o->channels = (int)(F_chn <= 2 ? F_chn : 2);
  o->samples = (int)F_bps;
  o->order = 0;
  o->pattern = 0;
  o->row = (int)((F_played_frames / (F_rate ? F_rate / 8u : 1u)) & 63u);
  o->song_len = 0;
  o->speed = (int)(F_rate / 1000u);
  o->bpm = 120;
  o->size = F_file_size;
  o->sample_rate = F_rate;
  o->bitrate = 0;
  o->bits = (uint8_t)F_bps;
}

void flac_fpga_audio(fmt_audio_t *o) {
  info_channel_reset();
  uint8_t vl = (uint8_t)(F_peak_l >> 7); if (F_peak_l > 32640) vl = 255;
  uint8_t vr = (uint8_t)(F_peak_r >> 7); if (F_peak_r > 32640) vr = 255;
  memset(F_vu, 0, sizeof(F_vu));
  F_vu[0] = vl; F_vu[1] = vr;
  info_channel(0, vl);
  info_channel(1, vr);
  o->level_l = F_last_l; o->level_r = F_last_r;
  o->peak_l = F_peak_l; o->peak_r = F_peak_r;
  F_peak_l = 0; F_peak_r = 0;
  memcpy(o->vu, F_vu, sizeof(o->vu));
  o->volume = F_vol;
  o->paused = F_paused;
}

int flac_fpga_get_volume(void) { return F_vol; }
int flac_fpga_set_volume(int v) {
  if (v < 0) v = 0; else if (v > 64) v = 64;
  F_vol = v;
  return F_vol;
}
int flac_fpga_pause(int on) {
  F_paused = (on < 0) ? !F_paused : (on ? 1 : 0);
  return F_paused;
}

int flac_fpga_chan_state(fmt_chan_state_t *out, int max_ch) {
  if (!F_active || max_ch < 2) return 0;
  memset(out, 0, 2 * sizeof(*out));
  out[0].active = 1; out[0].pan = 0;   out[0].vol = (uint8_t)F_vol; out[0].ins = 1;
  out[1].active = 1; out[1].pan = 255; out[1].vol = (uint8_t)F_vol; out[1].ins = 2;
  return 2;
}

int flac_fpga_chan_scope(int ch, int16_t *dst, int n) {
  if (!F_active) return 0;
  return tap_chan_scope(ch, dst, n);
}
