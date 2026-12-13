// MP3 through the Helix fixed-point decoder (MPEG-1/2/2.5 Layer III).
// File is staged in SDRAM, streamed into a 4 KB SRAM buffer via aligned 32-bit SDRAM reads
// (so Helix never stalls on uncached SDRAM bytes), decoded 1 frame per service call, and
// resampled straight into the 48 kHz hardware DAC FIFO.
// Parses ID3v2.2 / ID3v2.3 / ID3v2.4 (UTF-8, UTF-16 LE/BE, CP1251) and ID3v1 tags into UTF-8.
#include <string.h>
#include "mp3_fpga.h"
#include "helix/mp3dec.h"
#include "mmio.h"
#include "audio.h"
#include "player_info.h"
#include "resample.h"
#include "sdram_fast.h"
#include "src.h"

#define MP3_IN_FRAMES    1152
#define MP3_INBUF_SIZE   4096u
#define MP3_INBUF_REFILL 2048u

static HMP3Decoder dec;
static const uint8_t *file_mem;
static uint32_t file_size, file_pos, audio_start;
static int active, ended, paused;
static char err[48], title[128];

static uint8_t sram_in[MP3_INBUF_SIZE] __attribute__((aligned(4)));
static uint32_t in_pos, in_len;

static int16_t pcm[MP3_IN_FRAMES * 2] __attribute__((aligned(4)));
static rs_t M_rs;
static uint32_t src_rate, src_chans, src_bitrate;
static uint64_t played_frames;

static int32_t last_l, last_r, peak_l, peak_r;
static uint8_t vu[FMT_CHANNELS];
static int vol = 64;
static MP3FrameInfo fi;

static void set_error(const char *s) {
  int i = 0;
  for (; s && s[i] && i < (int) sizeof(err) - 1; i++) err[i] = s[i];
  err[i] = 0;
}

static int header_ok(const uint8_t *h) {
  uint32_t version = (h[1] >> 3) & 3u;
  uint32_t layer = (h[1] >> 1) & 3u;
  uint32_t bitrate = h[2] >> 4;
  uint32_t samprate = (h[2] >> 2) & 3u;
  return version != 1u && layer == 1u && bitrate != 0u && bitrate != 15u && samprate != 3u;
}

static void mp3_refill(void) {
  uint32_t rem = in_len - in_pos;
  if (rem >= MP3_INBUF_REFILL || file_pos >= file_size) return;
  if (rem > 0u && in_pos > 0u) memmove(sram_in, sram_in + in_pos, rem);
  in_pos = 0u;
  in_len = rem;
  uint32_t space = MP3_INBUF_SIZE - in_len;
  uint32_t avail = file_size - file_pos;
  if (space > avail) space = avail;
  if (space > 0u) {
    sdram_copy_fast(sram_in + in_len, file_mem + file_pos, space);
    in_len += space;
    file_pos += space;
  }
}

// ---- ID3v2 + ID3v1 UTF-8 / UTF-16 / CP1251 tag decoding ----

static void utf8_put_cp(char *dst, int *len, int cap, uint32_t cp) {
  if (cp < 0x20u || cp == 0xFEFFu) return;
  if (cp < 0x80u) {
    if (*len + 1 < cap) dst[(*len)++] = (char)cp;
  } else if (cp < 0x800u) {
    if (*len + 2 < cap) {
      dst[(*len)++] = (char)(0xC0u | (cp >> 6));
      dst[(*len)++] = (char)(0x80u | (cp & 0x3Fu));
    }
  } else if (cp < 0x10000u) {
    if (*len + 3 < cap) {
      dst[(*len)++] = (char)(0xE0u | (cp >> 12));
      dst[(*len)++] = (char)(0x80u | ((cp >> 6) & 0x3Fu));
      dst[(*len)++] = (char)(0x80u | (cp & 0x3Fu));
    }
  }
}

static uint32_t cp1251_to_uni(uint8_t b) {
  if (b < 0x80u) return b;
  if (b >= 0xC0u) return 0x0410u + (uint32_t)(b - 0xC0u); // А..Я, а..я
  switch (b) {
    case 0xA8u: return 0x0401u; // Ё
    case 0xB8u: return 0x0451u; // ё
    case 0xAAu: return 0x0404u; // Є
    case 0xBAu: return 0x0454u; // є
    case 0xAFu: return 0x0407u; // Ї
    case 0xBFu: return 0x0457u; // ї
    case 0xB2u: return 0x0406u; // І
    case 0xB3u: return 0x0456u; // і
    case 0xA1u: return 0x040Eu; // Ў
    case 0xA2u: return 0x045Eu; // ў
    case 0xA5u: return 0x0490u; // Ґ
    case 0xB4u: return 0x0491u; // ґ
    case 0xB9u: return 0x2116u; // №
    case 0xABu: return 0x00ABu; // «
    case 0xBBu: return 0x00BBu; // »
    case 0x96u: case 0x97u: return '-';
    case 0x91u: case 0x92u: return '\'';
    case 0x93u: case 0x94u: return '"';
    case 0x85u: return '.';
    case 0xA0u: return ' ';
    default: return (uint32_t)b;
  }
}

static void trim_tag(char *s) {
  int n = 0;
  while (s[n]) n++;
  while (n > 0 && (s[n - 1] == ' ' || s[n - 1] == '\t')) n--;
  s[n] = 0;
  int lead = 0;
  while (s[lead] == ' ' || s[lead] == '\t') lead++;
  if (lead > 0) memmove(s, s + lead, (size_t)(n - lead + 1));
}

static int is_valid_utf8_with_mb(const uint8_t *raw, uint32_t len) {
  int has_mb = 0;
  uint32_t i = 0;
  while (i < len && raw[i]) {
    uint8_t b = raw[i];
    if (b < 0x80u) { i++; continue; }
    if ((b & 0xE0u) == 0xC0u && i + 1u < len && (raw[i + 1u] & 0xC0u) == 0x80u) {
      uint32_t cp = (((uint32_t)b & 0x1Fu) << 6) | (raw[i + 1u] & 0x3Fu);
      if (cp < 0x80u) return 0;
      has_mb = 1; i += 2u;
    } else if ((b & 0xF0u) == 0xE0u && i + 2u < len &&
               (raw[i + 1u] & 0xC0u) == 0x80u && (raw[i + 2u] & 0xC0u) == 0x80u) {
      has_mb = 1; i += 3u;
    } else if ((b & 0xF8u) == 0xF0u && i + 3u < len &&
               (raw[i + 1u] & 0xC0u) == 0x80u && (raw[i + 2u] & 0xC0u) == 0x80u &&
               (raw[i + 3u] & 0xC0u) == 0x80u) {
      has_mb = 1; i += 4u;
    } else {
      return 0;
    }
  }
  return has_mb;
}

static void decode_8bit_to_utf8(char *dst, int cap, const uint8_t *raw, uint32_t len) {
  int out = 0;
  if (is_valid_utf8_with_mb(raw, len)) {
    for (uint32_t i = 0; i < len && raw[i] && out < cap - 1; i++) {
      if (raw[i] >= 0x20u) dst[out++] = (char)raw[i];
    }
    dst[out] = 0;
    trim_tag(dst);
    return;
  }
  for (uint32_t i = 0; i < len && raw[i]; i++) {
    utf8_put_cp(dst, &out, cap, cp1251_to_uni(raw[i]));
  }
  dst[out] = 0;
  trim_tag(dst);
}

static void decode_id3v2_text(char *dst, int cap, const uint8_t *data, uint32_t len) {
  dst[0] = 0;
  if (!len) return;
  uint8_t enc = data[0];
  const uint8_t *p = data + 1;
  uint32_t n = len - 1u;
  if (!n) return;

  if (enc == 0u) {
    decode_8bit_to_utf8(dst, cap, p, n);
  } else if (enc == 3u) {
    int out = 0;
    for (uint32_t i = 0; i < n && p[i] && out < cap - 1; i++) {
      if (p[i] >= 0x20u) dst[out++] = (char)p[i];
    }
    dst[out] = 0;
    trim_tag(dst);
  } else if (enc == 1u || enc == 2u) {
    int be = (enc == 2u);
    uint32_t i = 0;
    if (enc == 1u && n >= 2u) {
      if (p[0] == 0xFFu && p[1] == 0xFEu) { be = 0; i = 2u; }
      else if (p[0] == 0xFEu && p[1] == 0xFFu) { be = 1; i = 2u; }
    }
    int out = 0;
    while (i + 1u < n) {
      uint16_t u = be ? (uint16_t)(((uint16_t)p[i] << 8) | p[i + 1u])
                      : (uint16_t)(((uint16_t)p[i + 1u] << 8) | p[i]);
      i += 2u;
      if (u == 0u) break;
      if (u >= 0xD800u && u <= 0xDFFFu) continue; // skip surrogate halves
      utf8_put_cp(dst, &out, cap, (uint32_t)u);
    }
    dst[out] = 0;
    trim_tag(dst);
  }
}

static uint32_t be32(const uint8_t *p) {
  return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}
static uint32_t sync32(const uint8_t *p) {
  return (((uint32_t)(p[0] & 0x7Fu)) << 21) | (((uint32_t)(p[1] & 0x7Fu)) << 14) |
         (((uint32_t)(p[2] & 0x7Fu)) << 7)  |  ((uint32_t)(p[3] & 0x7Fu));
}

static void parse_id3v2(uint32_t tag_pos, uint32_t tag_end, uint8_t ver, uint8_t flags,
                        char *artist, int art_cap, char *track, int trk_cap) {
  uint32_t pos = tag_pos + 10u;
  if (pos >= tag_end) return;

  // Skip optional extended header (ID3v2.3 / ID3v2.4)
  if ((flags & 0x40u) && pos + 4u <= tag_end) {
    uint8_t eh[4];
    sdram_copy_fast(eh, file_mem + pos, 4u);
    uint32_t esz = (ver == 4u) ? sync32(eh) : (be32(eh) + 4u);
    if (esz >= 4u && pos + esz <= tag_end) pos += esz;
  }

  uint8_t fbuf[256];
  int max_frames = 256;
  while (pos < tag_end && max_frames-- > 0) {
    if (artist[0] && track[0]) break;
    if (ver == 2u) {
      if (pos + 6u > tag_end) break;
      uint8_t fh[6];
      sdram_copy_fast(fh, file_mem + pos, 6u);
      if (fh[0] == 0u) break;
      uint32_t fsz = ((uint32_t)fh[3] << 16) | ((uint32_t)fh[4] << 8) | (uint32_t)fh[5];
      pos += 6u;
      if (fsz == 0u || pos + fsz > tag_end) break;
      int is_t = (fh[0] == 'T' && fh[1] == 'T' && fh[2] == '2');
      int is_a = (fh[0] == 'T' && fh[1] == 'P' && fh[2] == '1');
      if ((is_t && !track[0]) || (is_a && !artist[0])) {
        uint32_t take = fsz > sizeof(fbuf) ? (uint32_t)sizeof(fbuf) : fsz;
        sdram_copy_fast(fbuf, file_mem + pos, take);
        if (is_t) decode_id3v2_text(track, trk_cap, fbuf, take);
        else decode_id3v2_text(artist, art_cap, fbuf, take);
      }
      pos += fsz;
    } else {
      if (pos + 10u > tag_end) break;
      uint8_t fh[10];
      sdram_copy_fast(fh, file_mem + pos, 10u);
      if (fh[0] == 0u) break;
      uint32_t fsz = (ver == 4u) ? sync32(fh + 4) : be32(fh + 4);
      // Guard against buggy ID3v2.4 taggers that wrote non-synchsafe frame sizes
      if (ver == 4u && ((fh[4] | fh[5] | fh[6] | fh[7]) & 0x80u)) fsz = be32(fh + 4);
      pos += 10u;
      if (fsz == 0u || pos + fsz > tag_end) break;
      int is_t = (fh[0] == 'T' && fh[1] == 'I' && fh[2] == 'T' && fh[3] == '2');
      int is_a = (fh[0] == 'T' && fh[1] == 'P' && fh[2] == 'E' && fh[3] == '1');
      if ((is_t && !track[0]) || (is_a && !artist[0])) {
        uint32_t take = fsz > sizeof(fbuf) ? (uint32_t)sizeof(fbuf) : fsz;
        sdram_copy_fast(fbuf, file_mem + pos, take);
        if (is_t) decode_id3v2_text(track, trk_cap, fbuf, take);
        else decode_id3v2_text(artist, art_cap, fbuf, take);
      }
      pos += fsz;
    }
  }
}

static void parse_tags(char *artist, int art_cap, char *track, int trk_cap) {
  // Fallback to ID3v1 at EOF for any missing Artist / Title fields
  if ((!artist[0] || !track[0]) && file_size >= 128u) {
    uint8_t tag[128];
    sdram_copy_fast(tag, file_mem + file_size - 128u, 128u);
    if (tag[0] == 'T' && tag[1] == 'A' && tag[2] == 'G') {
      if (!track[0]) decode_8bit_to_utf8(track, trk_cap, tag + 3, 30u);
      if (!artist[0]) decode_8bit_to_utf8(artist, art_cap, tag + 33, 30u);
    }
  }

  title[0] = 0;
  if (artist[0] && track[0]) {
    int o = 0;
    for (int i = 0; artist[i] && o < (int)sizeof(title) - 5; i++) title[o++] = artist[i];
    title[o++] = ' '; title[o++] = '-'; title[o++] = ' ';
    for (int i = 0; track[i] && o < (int)sizeof(title) - 1; i++) title[o++] = track[i];
    title[o] = 0;
  } else if (track[0]) {
    int o = 0;
    for (int i = 0; track[i] && o < (int)sizeof(title) - 1; i++) title[o++] = track[i];
    title[o] = 0;
  } else if (artist[0]) {
    int o = 0;
    for (int i = 0; artist[i] && o < (int)sizeof(title) - 1; i++) title[o++] = artist[i];
    title[o] = 0;
  }
}

static void release(void) {
  if (dec) {
    MP3FreeDecoder(dec);
    dec = 0;
  }
  active = ended = paused = 0;
  in_pos = in_len = 0;
  audio_start = 0;
  played_frames = 0;
  memset(&M_rs, 0, sizeof(M_rs));
}

int mp3_start(const play_src_t *src, uint32_t size, play_progress_t progress) {
  release();
  if (!src || !size) { set_error("empty MP3"); return -1; }
  if (size > SDRAM_FILE_MAX) { set_error("MP3 over 32 MB"); return -1; }

  uint8_t *buf;
  if (src->f) {
    uint32_t t0 = R_US;
    while (!(R_SDRAM & 1)) {
      if ((uint32_t) (R_US - t0) > 200000u) { set_error("SDRAM not ready"); return -1; }
    }
    buf = (uint8_t *) SDRAM_BASE;
    uint32_t off = 0;
    while (off < size) {
      uint32_t n = size - off;
      if (n > 8192u) n = 8192u;
      UINT got = 0;
      if (src_read((play_src_t *) src, off, buf + off, n, &got) != 0 || got == 0) {
        set_error("read error"); return -1;
      }
      off += got;
      if (progress && ((off >> 16) != ((off - got) >> 16) || off == size)) progress(off, size);
    }
  } else {
    buf = (uint8_t *) src->mem;
  }

  file_mem = buf;
  file_size = size;
  file_pos = 0;
  in_pos = in_len = 0;

  char artist[64], track[80];
  artist[0] = track[0] = 0;

  // Parse and skip any leading ID3v2 tags so cover art bytes never confuse sync search.
  for (int t = 0; t < 4 && file_pos + 10u <= file_size; t++) {
    uint8_t hdr[10];
    sdram_copy_fast(hdr, file_mem + file_pos, 10u);
    if (hdr[0] != 'I' || hdr[1] != 'D' || hdr[2] != '3') break;
    uint32_t body_sz = sync32(hdr + 6);
    uint32_t tag_end = file_pos + 10u + body_sz;
    if (tag_end > file_size) tag_end = file_size;
    if (hdr[3] >= 2u && hdr[3] <= 4u) {
      parse_id3v2(file_pos, tag_end, hdr[3], hdr[5], artist, sizeof(artist), track, sizeof(track));
    }
    uint32_t total_tag = 10u + body_sz + ((hdr[5] & 0x10u) ? 10u : 0u);
    if (file_pos + total_tag >= file_size) { file_pos = file_size; break; }
    file_pos += total_tag;
  }
  audio_start = file_pos;
  parse_tags(artist, sizeof(artist), track, sizeof(track));

  dec = MP3InitDecoder();
  if (!dec) { set_error("Helix init"); release(); return -1; }
  set_error("");
  src_rate = 0;
  src_chans = 0;
  src_bitrate = 0;
  played_frames = 0;
  last_l = last_r = peak_l = peak_r = 0;
  memset(vu, 0, sizeof(vu));
  memset(&M_rs, 0, sizeof(M_rs));
  info_begin();
  active = 1;
  ended = paused = 0;
  return 0;
}

__attribute__((noinline)) void mp3_service(void) {
  if (!active || paused || ended || !dec) return;

  // Ensure room in the 8192-sample DAC FIFO for one full resampled MP3 frame.
  uint32_t need = (src_rate > 0u && src_rate < 24000u) ? 3600u : 1800u;
  if ((uint32_t) audio_free() < need) return;

  // Find next valid MP3 sync word inside the fast SRAM staging buffer.
  int skips = 0;
  for (;;) {
    mp3_refill();
    uint32_t avail = in_len - in_pos;
    if (avail < 4u) {
      ended = 1;
      active = 0;
      return;
    }
    int off = MP3FindSyncWord(sram_in + in_pos, (int) avail);
    if (off < 0) {
      if (file_pos >= file_size) {
        ended = 1;
        active = 0;
        return;
      }
      in_pos = (avail > 2u) ? (in_len - 2u) : in_len;
      if (++skips >= 32) return;
      continue;
    }
    in_pos += (uint32_t) off;
    mp3_refill();
    avail = in_len - in_pos;
    if (avail < 4u) {
      ended = 1;
      active = 0;
      return;
    }
    if (header_ok(sram_in + in_pos)) break;
    in_pos++;
    if (++skips >= 64) return;
  }

  unsigned char *ptr = sram_in + in_pos;
  int left = (int) (in_len - in_pos);
  int rc = MP3Decode(dec, &ptr, &left, pcm, 0);
  if (rc != 0) {
    if (rc == ERR_MP3_INDATA_UNDERFLOW && file_pos >= file_size) {
      ended = 1;
      active = 0;
      return;
    }
    in_pos++;
    return;
  }

  in_pos = (uint32_t) (ptr - sram_in);
  MP3GetLastFrameInfo(dec, &fi);
  if (fi.outputSamps <= 0 || fi.nChans < 1 || fi.nChans > 2 || fi.samprate < 8000 || fi.samprate > 48000) {
    return;
  }

  uint32_t rate = (uint32_t) fi.samprate;
  if (rate != src_rate) {
    src_rate = rate;
    rs_init(&M_rs, src_rate);
  }
  src_chans = (uint32_t) fi.nChans;
  if (fi.bitrate > 0) src_bitrate = (uint32_t) (fi.bitrate / 1000);
  unsigned frames = (unsigned) fi.outputSamps / src_chans;
  if (frames > MP3_IN_FRAMES) frames = MP3_IN_FRAMES;
  if (!frames) return;

  played_frames += frames;
  pcm_emit_to_fifo(pcm, (int) frames, (int) src_chans, src_rate, vol,
                   &M_rs, &last_l, &last_r, &peak_l, &peak_r);
}

int mp3_active(void) { return active; }
int mp3_finished(void) { return ended; }
void mp3_stop(void) { release(); }
const char *mp3_error(void) { return err; }
const char *mp3_title(void) { return title; }

int mp3_position(uint32_t *cur, uint32_t *total) {
  if (!active) return 0;
  uint32_t buffered = in_len - in_pos;
  uint32_t pos = (file_pos >= buffered) ? (file_pos - buffered) : 0u;
  uint32_t consumed = (pos >= audio_start) ? (pos - audio_start) : 0u;
  uint32_t span = (file_size > audio_start) ? (file_size - audio_start) : 1u;
  if (cur) *cur = consumed;
  if (total) *total = span;
  return 1;
}

void mp3_info(fmt_info_t *o) {
  if (!active) return;
  o->channels = (int) (src_chans ? src_chans : 2);
  o->samples = (int) (src_bitrate > 999u ? 999u : src_bitrate);
  o->order = 0;
  o->pattern = 0;
  o->row = (int) ((played_frames / (src_rate ? src_rate / 8u : 1u)) & 63u);
  o->song_len = 0;
  o->speed = (int) (src_rate / 1000u);
  o->bpm = 120;
  o->size = file_size;
  o->sample_rate = src_rate;
  o->bitrate = (uint16_t) (src_bitrate > 9999u ? 9999u : src_bitrate);
  o->bits = 0;
}

void mp3_audio(fmt_audio_t *o) {
  info_channel_reset();
  uint8_t vl = (uint8_t) (peak_l >> 7); if (peak_l > 32640) vl = 255;
  uint8_t vr = (uint8_t) (peak_r >> 7); if (peak_r > 32640) vr = 255;
  memset(vu, 0, sizeof(vu));
  vu[0] = vl; vu[1] = vr;
  info_channel(0, vl);
  info_channel(1, vr);
  o->level_l = last_l;
  o->level_r = last_r;
  o->peak_l = peak_l;
  o->peak_r = peak_r;
  peak_l = peak_r = 0;
  memcpy(o->vu, vu, sizeof(o->vu));
  o->volume = vol;
  o->paused = paused;
}

int mp3_get_volume(void) { return vol; }
int mp3_set_volume(int v) {
  if (v < 0) v = 0;
  if (v > 64) v = 64;
  vol = v;
  return vol;
}
int mp3_pause(int on) {
  if (on < 0) paused = !paused; else paused = on ? 1 : 0;
  return paused;
}

int mp3_chan_state(fmt_chan_state_t *out, int max_ch) {
  if (!active || max_ch < 2) return 0;
  memset(out, 0, 2 * sizeof(*out));
  out[0].active = 1; out[0].pan = 0;   out[0].vol = (uint8_t) vol; out[0].ins = 1;
  out[1].active = 1; out[1].pan = 255; out[1].vol = (uint8_t) vol; out[1].ins = 2;
  return 2;
}

int mp3_chan_scope(int ch, int16_t *dst, int n) {
  if (!active) return 0;
  return tap_chan_scope(ch, dst, n);
}
