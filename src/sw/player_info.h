// Player information: track length/position, load progress and memory placement,
// signal levels and the spectrum analyzer feed. Formats and engines only push
// values here; the GUI only reads them.
#pragma once
#include <stdint.h>
#include "fmt.h"

/* session / track */
void info_reset(void);                       // stop: clear everything
void info_begin(void);                       // a new track starts (wall clock, load)
void info_track_ms(uint32_t elapsed_ms, uint32_t total_ms);
void info_track_s(uint32_t cur_s, uint32_t total_s, int total_is_seconds);
uint32_t info_elapsed_ms(void);
uint32_t info_total_ms(void);
uint32_t info_pos_cur(void);                 // seconds (or load percent during load)
uint32_t info_pos_total(void);
int      info_has_pos(void);
int      info_pos_seconds(void);
int      info_loading(void);

/* load progress: bytes of the file mapped into memory, and where */
void info_load(uint32_t done, uint32_t total);
void info_loaded(void);
void info_mem(uint32_t file_addr, uint32_t file_size,
              uint32_t pcm_addr, uint32_t pcm_size);
void info_mem_get(uint32_t *file_addr, uint32_t *file_size,
                  uint32_t *pcm_addr, uint32_t *pcm_size);

/* note events for the tracker view */
#define INFO_NOTE_RING 64
typedef struct {
  uint8_t  ch, note, ins, vol, cmd, par;
  uint32_t ms;
} info_note_t;
void info_note(int ch, int note, int ins, int vol);
uint32_t info_note_seq(void);                 // a monotonic counter of the notes published
int  info_notes(info_note_t *out, int max);   // oldest -> newest
uint32_t info_now_ms(void);

/* signal levels for the GUI */
void info_audio(int16_t l, int16_t r);       // a real mixed frame (also feeds analysis)
void info_output_level(int32_t *l, int32_t *r); // the DAC tap (0x110), 0 while loading
void info_level(int32_t l, int32_t r);       // an estimate (HW path without a tap)
void info_channel(int ch, int level);        // per-channel VU, 0..255
void info_channel_reset(void);               // start a new VU snapshot
const uint8_t *info_channels(void);          // the common per-channel snapshot (FMT_CHANNELS)
void info_audio_get(fmt_audio_t *o);         // snapshot; clears the peaks
void info_audio_reset(void);
