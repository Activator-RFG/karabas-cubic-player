// PCM WAV player (8-bit unsigned / 16-bit signed LE, mono or stereo, 4..48 kHz)
// Loads file into 32 MB SDRAM and streams via integer resampler to 48 kHz DAC FIFO.
#include <string.h>
#include <stdint.h>
#include "wav_fpga.h"
#include "mmio.h"
#include "audio.h"
#include "analysis.h"
#include "player_info.h"
#include "resample.h"

static const uint8_t *W_data = NULL;
static uint32_t W_frames = 0;
static uint32_t W_pos = 0;
static uint32_t W_rate = 44100;
static uint16_t W_chn = 2;
static uint16_t W_bits = 16;
static uint32_t W_file_size = 0;
static int W_active = 0;
static int W_ended = 0;
static int W_paused = 0;
static int W_vol = 64;
static char W_err[48];
static rs_t W_rs;
static int32_t W_last_l = 0, W_last_r = 0;
static int32_t W_peak_l = 0, W_peak_r = 0;
static uint8_t W_vu[FMT_CHANNELS];

static void wav_set_err(const char *s) {
  int i = 0;
  for (; s && s[i] && i < (int)sizeof(W_err) - 1; i++) W_err[i] = s[i];
  W_err[i] = 0;
}

static uint16_t r16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint32_t r32(const uint8_t *p) {
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

void wav_fpga_stop(void) {
  W_active = 0;
  W_ended = 0;
  W_paused = 0;
  W_data = NULL;
  W_frames = W_pos = 0;
  W_last_l = W_last_r = W_peak_l = W_peak_r = 0;
  memset(W_vu, 0, sizeof(W_vu));
  memset(&W_rs, 0, sizeof(W_rs));
}

int wav_fpga_start(const play_src_t *src, uint32_t size, play_progress_t progress) {
  wav_fpga_stop();
  if (!src || size < 44) { wav_set_err("WAV: too small"); return -1; }
  if (size > SDRAM_FILE_MAX) { wav_set_err("WAV: over 32 MB"); return -1; }

  const uint8_t *buf = NULL;
  if (src->f) {
    uint32_t t0 = R_US;
    while (!(R_SDRAM & 1)) {
      if ((uint32_t)(R_US - t0) > 200000u) { wav_set_err("WAV: SDRAM not ready"); return -1; }
    }
    uint8_t *dst = (uint8_t *)SDRAM_BASE;
    uint32_t off = 0;
    while (off < size) {
      uint32_t n = size - off;
      if (n > 8192) n = 8192;
      UINT got = 0;
      if (src_read((play_src_t *)src, off, dst + off, n, &got) != 0 || got == 0) {
        wav_set_err("WAV: read error");
        return -1;
      }
      off += got;
      if (progress && ((off >> 16) != ((off - got) >> 16) || off == size)) progress(off, size);
    }
    buf = dst;
  } else {
    buf = src->mem;
  }

  if (memcmp(buf, "RIFF", 4) != 0 || memcmp(buf + 8, "WAVE", 4) != 0) {
    wav_set_err("WAV: bad RIFF/WAVE");
    return -1;
  }

  int got_fmt = 0, got_data = 0;
  uint16_t afmt = 0, chn = 0, bits = 0;
  uint32_t rate = 0, data_off = 0, data_len = 0;
  uint32_t pos = 12;
  while (pos + 8 <= size) {
    uint32_t clen = r32(buf + pos + 4);
    if (memcmp(buf + pos, "fmt ", 4) == 0 && clen >= 16 && pos + 8 + 16 <= size) {
      afmt = r16(buf + pos + 8);
      chn  = r16(buf + pos + 10);
      rate = r32(buf + pos + 12);
      bits = r16(buf + pos + 22);
      got_fmt = 1;
    } else if (memcmp(buf + pos, "data", 4) == 0) {
      data_off = pos + 8;
      data_len = (data_off + clen <= size) ? clen : (size - data_off);
      got_data = 1;
    }
    uint32_t step = 8u + ((clen + 1u) & ~1u);
    if (step < 8u || pos + step > size) break;
    pos += step;
  }

  if (!got_fmt || !got_data) { wav_set_err("WAV: missing fmt/data"); return -1; }
  if (afmt != 1) { wav_set_err("WAV: only PCM supported"); return -1; }
  if ((chn != 1 && chn != 2) || (bits != 8 && bits != 16)) {
    wav_set_err("WAV: need 8/16-bit mono/stereo");
    return -1;
  }
  if (rate < 4000u || rate > 48000u) { wav_set_err("WAV: rate 4..48 kHz only"); return -1; }

  uint32_t frame_bytes = (uint32_t)chn * (uint32_t)(bits >> 3);
  W_data = buf + data_off;
  W_frames = data_len / frame_bytes;
  if (W_frames == 0) { wav_set_err("WAV: empty data"); return -1; }
  W_pos = 0;
  W_rate = rate;
  W_chn = chn;
  W_bits = bits;
  W_file_size = size;
  rs_init(&W_rs, W_rate);

  W_active = 1;
  W_ended = 0;
  W_paused = 0;
  W_err[0] = 0;

  // Prefill FIFO immediately so U stays 0 on start
  wav_fpga_service();
  return 0;
}

void wav_fpga_service(void) {
  if (!W_active || W_paused || W_ended || !W_data) return;

  int budget = 2048;
  int vol = W_vol;
  while (budget > 0 && audio_free() > 256) {
    if (W_pos >= W_frames) {
      W_ended = 1;
      W_active = 0;
      break;
    }
    int16_t l, r;
    if (W_bits == 16) {
      if (W_chn == 2) {
        const uint8_t *p = W_data + W_pos * 4u;
        l = (int16_t)r16(p);
        r = (int16_t)r16(p + 2);
      } else {
        l = r = (int16_t)r16(W_data + W_pos * 2u);
      }
    } else {
      if (W_chn == 2) {
        const uint8_t *p = W_data + W_pos * 2u;
        l = (int16_t)(((int)p[0] - 128) << 8);
        r = (int16_t)(((int)p[1] - 128) << 8);
      } else {
        l = r = (int16_t)(((int)W_data[W_pos] - 128) << 8);
      }
    }
    W_pos++;

    l = (int16_t)(((int32_t)l * vol) >> 6);
    r = (int16_t)(((int32_t)r * vol) >> 6);

    int16_t out[2][2];
    int n = (W_rate == 48000u) ? 1 : rs_frame(&W_rs, l, r, out);
    if (W_rate == 48000u) { out[0][0] = l; out[0][1] = r; }
    for (int k = 0; k < n; k++) {
      int16_t ol = out[k][0], or_ = out[k][1];
      audio_write(ol, or_);
      int32_t al = ol < 0 ? -ol : ol;
      int32_t ar = or_ < 0 ? -or_ : or_;
      W_last_l = ol; W_last_r = or_;
      if (al > W_peak_l) W_peak_l = al;
      if (ar > W_peak_r) W_peak_r = ar;
      budget--;
    }
  }
  uint8_t vl = (uint8_t)(W_peak_l > 255 * 100 ? 255 : W_peak_l / 100);
  uint8_t vr = (uint8_t)(W_peak_r > 255 * 100 ? 255 : W_peak_r / 100);
  if (vl > W_vu[0]) W_vu[0] = vl;
  if (vr > W_vu[1]) W_vu[1] = vr;
}

int wav_fpga_active(void) { return W_active; }
int wav_fpga_finished(void) { return W_ended; }
const char *wav_fpga_error(void) { return W_err; }
const char *wav_fpga_title(void) { return ""; }

int wav_fpga_position(uint32_t *cur, uint32_t *total) {
  if (!W_active) return 0;
  if (cur) *cur = W_rate ? (W_pos / W_rate) : 0;
  if (total) *total = W_rate ? (W_frames / W_rate) : 1;
  return 2;
}

void wav_fpga_info(fmt_info_t *o) {
  o->channels = W_chn;
  o->samples = 1;
  o->order = 0;
  o->pattern = 0;
  o->row = 0;
  o->song_len = 0;
  o->speed = W_bits;
  o->bpm = (int)(W_rate / 1000u);
  o->size = W_file_size;
  o->sample_rate = W_rate;
  o->bitrate = 0;
  o->bits = (uint8_t)W_bits;
}

void wav_fpga_audio(fmt_audio_t *o) {
  info_channel_reset();
  info_channel(0, W_vu[0]);
  if (W_chn > 1) info_channel(1, W_vu[1]);
  o->level_l = W_last_l;
  o->level_r = W_last_r;
  o->peak_l = W_peak_l;
  o->peak_r = W_peak_r;
  analysis_bands(o->bands, FMT_BANDS);
  memcpy(o->vu, W_vu, sizeof(o->vu));
  o->volume = W_vol;
  o->paused = W_paused;
  W_peak_l = W_peak_r = 0;
  W_vu[0] = W_vu[1] = 0;
}

int wav_fpga_get_volume(void) { return W_vol; }
int wav_fpga_set_volume(int v) {
  if (v < 0) v = 0;
  if (v > 64) v = 64;
  W_vol = v;
  return W_vol;
}

int wav_fpga_pause(int on) {
  if (on < 0) W_paused = !W_paused;
  else W_paused = on ? 1 : 0;
  return W_paused;
}

int wav_fpga_seek(int32_t delta_s) {
  if (!W_active || !W_rate) return -1;
  int64_t np = (int64_t)W_pos + (int64_t)delta_s * (int64_t)W_rate;
  if (np < 0) np = 0;
  if ((uint64_t)np >= W_frames) np = (int64_t)W_frames - 1;
  W_pos = (uint32_t)np;
  return 0;
}
