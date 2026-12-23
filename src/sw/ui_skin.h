// The UI skins: the player core owns the state; a skin renders a player_view_t. The view is the
// only exchange: a skin never calls the player or an engine. Add a skin in ui_skin.c + Makefile;
// Tab switches. The graphical skins can load assets with skin_asset_load().
#pragma once
#include <stdint.h>
#include "fs.h"
#include "fmt.h"

typedef struct {
  const char *path;
  const fs_entry_t *ent;
  int nent, sel, top;
  int user_list;                // 1: the list is the user playlist (My Playlist)
  int user_play;                // its entry that plays, -1 none
  uint32_t list_gen;            // bumped when the entries change in place (edit of the playlist)

  int playing;
  int paused;
  int loading;
  int now;

  const char *status;
  const char *mix;              // "MIX <samples/s> U<underruns>", shown on its own footer row
  const char *error;
  const char *engine;
  const char *version;
  const char *build;
  const char *debug;
  int logging;                   // 1 when the session log is being written
  int font_step;                 // file list font size step (0 = default)
  const char *skin;
  const char *format;
  const char *title;
  const char *formats;          // "mod, xm, s3m": the registry, for the startup panel
  const char *warning;          // a compatibility note from the engine, or NULL

  int channels, samples;
  int order, pattern, row, song_len;
  int speed, bpm;
  uint32_t size;
  uint32_t sample_rate;
  uint16_t bitrate;
  uint8_t  bits;

  uint32_t elapsed;
  uint32_t total;
  uint32_t cur, total_pos;
  int has_pos;

  int32_t level_l, level_r;     // the last mixed sample, -32768..32767
  int32_t peak_l, peak_r;       // the peak since the previous audio() call
  uint8_t bands[FMT_BANDS];     // 0..255, low .. high frequency (the analyzer)
  int spectrum;                 // 0: too many channels, the analyzer is off (the skin says so)
  int spectrum_style;           // 0 LED bars, 1 solid, 2 mirrored
  uint8_t vu[FMT_CHANNELS];     // 0..255 per channel
  int volume;                   // 0..64

  uint32_t aud_rate;
  uint32_t frame;               // the update counter (for animations)
  int fb;                       // the shown frame buffer
  void (*idle)(void);           // feed the audio while a long list is being painted

  // Built-in Help, Sound Banks Setup & Online Wi-Fi overlays (F1/H, F2, F4)
  int help_open;
  int setup_open;
  int net_open;
  int setup_sel;                // 0=MIDI Synth, 1=Tracker Mixer, 2=Autoplay, 3=Color theme, 4..N=scanned SF2/ROM entries
  int autoplay;                 // 1: My Playlist resumes at the start of the core
  int theme;                    // the color theme (ui_skin_t theme_*)
  int setup_nslots;             // total selectable items in setup screen
  int setup_nsf2;               // number of discovered .sf2 files
  int setup_nrom;               // number of discovered .rom files
  const char (*setup_sf2_list)[96];
  const char (*setup_rom_list)[96];
  int hw_mixer_mode;            // user preference: 1=HW FPGA, 0=SW CPU
  int hw_mixer_kind;            // active track: 0=N/A, 1=SW CPU, 2=HW FPGA
  int midi_sf2_mode;            // 0=SAM2695, 1=SF2 Bank
  int midi_using_sf2;           // 1 if active MIDI track is playing via SF2
  const char *sf2_path;
  const char *sf2_name;
  uint32_t sf2_size;
  int sf2_loaded, sf2_presets, sf2_samples, sf2_voices;
  const char *opl4_rom_path;
  int opl4_rom_loaded;
} player_view_t;

enum { SKIN_EV_KEY = 1, SKIN_EV_MOUSE = 2 };
typedef struct {
  int type;
  int key;
  int x, y;
  int buttons;
  int wheel;
} skin_event_t;

typedef struct {
  uint32_t w, h;
  uint8_t bpp;
  uint8_t reserved[3];
  const uint8_t *pixels;
  uint32_t size;
  int stride;
  const uint16_t *palette;
} skin_image_t;

typedef struct {
  const char *name;
  int  (*init)(void);
  void (*draw)(const player_view_t *v);
  void (*update)(const player_view_t *v);
  void (*progress)(const player_view_t *v);
  void (*list)(const player_view_t *v);   // the file list only (a key scroll)
  int  (*event)(const skin_event_t *e);   // returns 1 if handled (triggers redraw)
  void (*unload)(void);
  int  (*list_rows)(void);                // rows visible in the file list
  uint32_t (*vis_get)(void);              // the visualization mode packed (saved over power off)
  void (*vis_set)(uint32_t v);            // put back a vis_get() value; out of range is ignored
  int  (*theme_count)(void);              // color themes (0: the skin has none)
  const char *(*theme_name)(int t);
  void (*theme_set)(int t);               // takes effect at once; out of range is ignored
} ui_skin_t;

extern const ui_skin_t skin_cubic;

const ui_skin_t *skin_current(void);
int ui_list_rows(void);   // rows the file list shows (owned by the skin)
const char *skin_name(void);

// the assets of a graphical skin: SD2 /skins/<name> or the SD1 FL buffer; a BMP/raw decoder comes
// with the first graphical skin. The prototypes are the contract.
int skin_asset_load(const char *name, uint8_t *dst, uint32_t cap, uint32_t *len);
int skin_image_bmp(const uint8_t *data, uint32_t len, skin_image_t *img);
