// The player and the format modules. The player (player.c) knows nothing about a format: it asks
// the registry by the file name / the first bytes, and calls the module's play(). A module uses an
// engine (the FPGA mixer or the ESP32-S3).
#pragma once
#include <stdint.h>
#include "src.h"

typedef void (*play_progress_t)(uint32_t done, uint32_t total);

#define FMT_BANDS 32
#define FMT_CHANNELS 64

typedef struct {
  uint8_t note;   // 0=none, 1..120=C-0..B-9, 254=cut(^^^), 255=off(===)
  uint8_t ins;    // 0=none, 1..99
  uint8_t vol;    // 0=none, 1..65 = vol+1 (0..64)
  uint8_t eff;    // 0=none, else ASCII char ('0'..'9','A'..'Z')
  uint8_t par;    // effect param
} fmt_pat_cell_t;

enum {
  FMT_FX_NONE = 0,
  FMT_FX_PORTA_UP,
  FMT_FX_PORTA_DN,
  FMT_FX_PORTA_NOTE,
  FMT_FX_VIBRATO,
  FMT_FX_TREMOLO,
  FMT_FX_ARPEGGIO,
  FMT_FX_VOLSL_UP,
  FMT_FX_VOLSL_DN,
  FMT_FX_FVOLSL_UP,
  FMT_FX_FVOLSL_DN,
  FMT_FX_FPORTA_UP,
  FMT_FX_FPORTA_DN,
  FMT_FX_PANSLIDE,
  FMT_FX_RETRIG,
  FMT_FX_TREMOR,
  FMT_FX_OFFSET,
  FMT_FX_DELAY,
  FMT_FX_CUT,
  FMT_FX_PAN,
  FMT_FX_VIB_VOL,
  FMT_FX_PORTA_VOL,
  FMT_FX_PANBRELLO,
  FMT_FX_SPEED,
  FMT_FX_JUMP,
  FMT_FX_ENVPOS
};

typedef struct {
  uint8_t active;   // 1 if channel/voice active
  uint8_t pan;      // 0 (left) .. 128 (center) .. 255 (right)
  uint8_t vol;      // 0..64 live volume
  uint8_t ins;      // 1-based sample/instrument, 0 if none
  uint8_t fx_kind;  // FMT_FX_*
  uint8_t eff;      // raw effect code
  uint8_t par;      // raw effect param
  uint8_t pad;
} fmt_chan_state_t;

typedef struct {
  int channels;
  int samples;
  int order;
  int pattern;
  int row;
  int song_len;
  int speed;
  int bpm;
  uint32_t size;
  uint32_t sample_rate;   // Hz (e.g. 44100, 48000) for stream formats; 0 for trackers
  uint16_t bitrate;       // kbps for MP3/OGG; 0 otherwise
  uint8_t  bits;          // bit depth (8/16/24) for FLAC/WAV; 0 otherwise
} fmt_info_t;

typedef struct {
  int32_t level_l, level_r;
  int32_t peak_l, peak_r;
  uint8_t bands[FMT_BANDS];
  uint8_t vu[FMT_CHANNELS];
  int volume;
  int paused;
} fmt_audio_t;

typedef struct {
  const char *id;       // "mod"
  const char *ext;      // "mod" (lowercase, no dot)
  int (*detect)(const uint8_t *head, uint32_t len);
  int (*play)(const play_src_t *src, uint32_t size, play_progress_t progress);
  const char *(*error)(void);
} fmt_module_t;

typedef struct {
  const char *name;                 // "FPGA", "ESP32"
  int (*init)(void);
  int (*stop)(void);
  const char *(*version)(void);
  const char *(*error)(void);
  void (*service)(void);
  int (*active)(void);
  const char *(*title)(void);
  int (*position)(uint32_t *cur, uint32_t *total);
  void (*info)(fmt_info_t *o);
  void (*audio)(fmt_audio_t *o);
  int (*get_volume)(void);
  int (*set_volume)(int v);
  int (*pause)(int on);              // -1 toggle; returns the paused state
  const char *(*warning)(void);      // a compatibility note for the player panel, or NULL
  int (*seek)(int32_t delta_s);      // relative seek, 0 ok; -1 unsupported
} play_engine_t;

extern const fmt_module_t fmt_mod;
extern const fmt_module_t fmt_xm;
extern const fmt_module_t fmt_pt3;
extern const fmt_module_t fmt_pt2;
extern const fmt_module_t fmt_stc;
extern const fmt_module_t fmt_s3m;
extern const fmt_module_t fmt_stm;
extern const fmt_module_t fmt_it;
extern const fmt_module_t fmt_sid;

const fmt_module_t *fmt_by_ext(const char *name);
const fmt_module_t *fmt_by_head(const uint8_t *head, uint32_t len);
const char *fmt_warning(void);
int fmt_supported(const char *name);
int fmt_supported_list(char *out, int max);
int fmt_grouped_list(char *out, int max);

void fmt_init(void);
void fmt_service(void);
int fmt_active(void);
int fmt_finished(void);
int fmt_completed(void);   // the current song played through once
void fmt_stop(void);
const char *fmt_error(void);
const char *fmt_engine_name(void);
const char *fmt_engine_version(void);
const char *fmt_title(void);
int fmt_position(uint32_t *cur, uint32_t *total);
void fmt_info(fmt_info_t *o);
void fmt_audio(fmt_audio_t *o);
void fmt_set_analysis(int on);
int fmt_volume(void);
int fmt_set_volume(int v);
int fmt_pause(int on);
int fmt_seek(int32_t delta_s);
int fmt_subsong(int delta, int *cur1, int *total);
