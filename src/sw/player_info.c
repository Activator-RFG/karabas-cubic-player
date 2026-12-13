#include "player_info.h"
#include "analysis.h"
#include "mmio.h"
#include <string.h>

static uint32_t start_us;
static uint32_t elapsed_ms, total_ms;
static uint32_t load_done, load_total;
static int      loading;
static int      pos_seconds;

static uint32_t mem_file_addr, mem_file_size, mem_pcm_addr, mem_pcm_size;

static info_note_t notes[INFO_NOTE_RING];
static int note_wr, note_n;
static uint32_t note_seq;

static int32_t level_l, level_r, peak_l, peak_r;
static uint8_t vu[FMT_CHANNELS];

void info_reset(void)
{
  start_us = R_US;
  elapsed_ms = total_ms = 0;
  load_done = load_total = 0;
  loading = 0;
  pos_seconds = 0;
  mem_file_addr = mem_file_size = mem_pcm_addr = mem_pcm_size = 0;
  info_audio_reset();
  note_wr = note_n = 0;
  note_seq = 0;
}

void info_begin(void)
{
  info_reset();
  start_us = R_US;
}

void info_track_ms(uint32_t elapsed, uint32_t total)
{
  elapsed_ms = elapsed;
  total_ms = total;
  loading = 0;
  pos_seconds = 1;
}

void info_track_s(uint32_t cur, uint32_t total, int seconds)
{
  info_track_ms(cur * 1000u, total * 1000u);
  pos_seconds = seconds ? 1 : 0;
}

uint32_t info_elapsed_ms(void) { return elapsed_ms; }
uint32_t info_total_ms(void) { return total_ms; }

uint32_t info_pos_cur(void)
{
  if (loading) return load_done;
  return elapsed_ms / 1000u;
}

uint32_t info_pos_total(void)
{
  if (loading) return load_total;
  return total_ms / 1000u;
}

int info_has_pos(void) { return loading ? (load_total != 0) : (total_ms != 0); }
int info_pos_seconds(void) { return loading ? 0 : pos_seconds; }
int info_loading(void) { return loading; }

void info_load(uint32_t done, uint32_t total)
{
  load_done = done;
  load_total = total;
  loading = 1;
}

void info_loaded(void) { loading = 0; }

void info_mem(uint32_t file_addr, uint32_t file_size,
              uint32_t pcm_addr, uint32_t pcm_size)
{
  mem_file_addr = file_addr;
  mem_file_size = file_size;
  mem_pcm_addr = pcm_addr;
  mem_pcm_size = pcm_size;
}

void info_mem_get(uint32_t *file_addr, uint32_t *file_size,
                  uint32_t *pcm_addr, uint32_t *pcm_size)
{
  if (file_addr) *file_addr = mem_file_addr;
  if (file_size) *file_size = mem_file_size;
  if (pcm_addr)  *pcm_addr = mem_pcm_addr;
  if (pcm_size)  *pcm_size = mem_pcm_size;
}

uint32_t info_now_ms(void) { return (R_US - start_us) / 1000u; }

uint32_t info_note_seq(void) { return note_seq; }

void info_note(int ch, int note, int ins, int vol)
{
  if (ch < 0 || ch >= FMT_CHANNELS) return;
  if (note < 0) note = 0; else if (note > 127) note = 127;
  if (ins < 0) ins = 0; else if (ins > 255) ins = 255;
  if (vol < 0) vol = 0; else if (vol > 255) vol = 255;
  notes[note_wr].ch = (uint8_t)ch;
  notes[note_wr].note = (uint8_t)note;
  notes[note_wr].ins = (uint8_t)ins;
  notes[note_wr].vol = (uint8_t)vol;
  notes[note_wr].cmd = 0;
  notes[note_wr].par = 0;
  notes[note_wr].ms = info_now_ms();
  note_seq++;
  note_wr = (note_wr + 1) % INFO_NOTE_RING;
  if (note_n < INFO_NOTE_RING) note_n++;
}

int info_notes(info_note_t *out, int max)
{
  int n = note_n < max ? note_n : max;
  int first = (note_wr - n + INFO_NOTE_RING) % INFO_NOTE_RING;
  for (int i = 0; i < n; i++) out[i] = notes[(first + i) % INFO_NOTE_RING];
  return n;
}

void info_audio(int16_t l, int16_t r)
{
  /* the analyzer reads the DAC output tap (audio_tap_drain) for every format */
  level_l = l; level_r = r;
  if (l < 0) l = (int16_t)-l;
  if (r < 0) r = (int16_t)-r;
  if (l > peak_l) peak_l = l;
  if (r > peak_r) peak_r = r;
}

/* The universal level: the hardware tap on the DAC FIFO write (menu_soc.v).
   Every format uses this one source; nothing is estimated per engine. */
void info_output_level(int32_t *l, int32_t *r)
{
  uint32_t v = loading ? 0u : MIX_LEVEL;
  *l = (int32_t) (v & 0xFFFFu);
  *r = (int32_t) (v >> 16);
}

void info_level(int32_t l, int32_t r)
{
  level_l = l; level_r = r;
  if (l < 0) l = -l;
  if (r < 0) r = -r;
  if (l > peak_l) peak_l = l;
  if (r > peak_r) peak_r = r;
}

void info_channel_reset(void) { memset(vu, 0, sizeof(vu)); }
const uint8_t *info_channels(void) { return vu; }

void info_channel(int ch, int level)
{
  if (ch < 0 || ch >= FMT_CHANNELS) return;
  if (level < 0) level = 0;
  if (level > 255) level = 255;
  if (level > vu[ch]) vu[ch] = (uint8_t)level;
}

void info_audio_get(fmt_audio_t *o)
{
  o->level_l = level_l;
  o->level_r = level_r;
  o->peak_l = peak_l;
  o->peak_r = peak_r;
  memcpy(o->vu, vu, sizeof(o->vu));
  analysis_bands(o->bands, FMT_BANDS);
  peak_l = peak_r = 0;
}

void info_audio_reset(void)
{
  level_l = level_r = peak_l = peak_r = 0;
  memset(vu, 0, sizeof(vu));
}
