// The player core: the file list, the keys, the playback, the now-playing state. It knows no
// format and no skin: the formats are fmt_module_t (formats/*.c), the screen is a ui_skin_t
// (skin_*.c). The view model is player_view_t (ui_skin.h).
#include <string.h>
#include <stdlib.h>
#include "mmio.h"
#include "ui.h"
#include "ui_skin.h"
#include "fs.h"
#include "browser.h"
#include "playlist.h"
#include "it_fpga.h"
#include "sid_fpga.h"
#ifndef PLAYER_BUILD
#define PLAYER_BUILD "?"
#endif
#include "fmt.h"
#include "fpga.h"
#include "plog.h"
#include "src.h"
#include "resume.h"
#include "esp_net.h"
#include "fur_fpga.h"
#include "audio.h"
#include "player_info.h"
#include "spi.h"
#include "sd.h"
#include "sf2_synth.h"
#include "midi_fpga.h"
#include "vgm_fpga.h"
#include "mp3_fpga.h"
#include "flac_fpga.h"
#include "ogg_fpga.h"
#include "cop_fpga.h"
#include "tfm_fpga.h"
#include "ay_emul_fpga.h"
#include "con_fpga.h"
#include "wav_fpga.h"
#include "settings.h"
#include "userpl.h"

#define ROWS ui_list_rows()
#define HEAVY_CHANNELS 64       // hardware mixer + fast integer FFT handle up to 64 channels

static browser_t br;
static char msg[64] = "ready";
static int playing = 0;
static int playing_sd1 = 0;
static const fmt_module_t *cur_fmt = NULL;
static char cur_path[FS_PATH_MAX + FS_NAME_MAX + 2];   /* the file that is playing */
static char loading_path[FS_PATH_MAX + FS_NAME_MAX + 2]; /* set before m->play() for companion files (.smpl) */
const char *player_cur_path(void) { return loading_path[0] ? loading_path : cur_path; }
/* Set when the selector was moved onto the entry that is playing: Enter then
   restarts it instead of skipping to the next file (see the Enter case). */
static int restart_armed;
enum { PLAY_CTX_DIR = 0, PLAY_CTX_PLAYLIST = 1, PLAY_CTX_USER = 2, PLAY_CTX_ONLINE = 3 };
static int net_play_idx = -1;
static int play_ctx;
/* My Playlist (userpl.c, an .m3u on SD2): the entry that plays in PLAY_CTX_USER, the time of the
   last edit (the .m3u is saved 5 s later, or at once when the list view is left / S), the first
   Shift+Del press (clear). */
static int pl_cur = -1;
static uint32_t pl_edit_t, pl_clear_t;
static uint32_t pl_gen;
static int pl_save_failed;
/* Autoplay (F2 setup, kept in resume.c on SD2): while it is on, the position is stored once a My
 * Playlist track has played 5 s and the visualization 3 s after the last mode key (fast skipping
 * or mode flipping writes nothing) */
static int autoplay;
static int resume_due, vis_due;
static uint32_t resume_t0, vis_t0;
/* The color theme (F2), stored 2 s after the last change, whatever Autoplay is */
static int theme_cur, theme_due;
static uint32_t theme_t0;
static resume_t boot_rs;       /* the stored state, read once at the start */
static int boot_have;
static int volume_setting = 64;
static int vol_saved = 0;
static uint32_t opts_word(void) {
  uint32_t w = (autoplay ? RESUME_OPT_AUTOPLAY : 0) | ((uint32_t) theme_cur << RESUME_OPT_THEME_SHIFT);
  if (vol_saved) w |= RESUME_OPT_VOL_SET | (((uint32_t) volume_setting & 0x7Fu) << RESUME_OPT_VOL_SHIFT);
  return w;
}
static int autoplay_on(void) { return autoplay; }
static int pl_fs_changed;     /* a save wrote SD2: the directory list is re-read on the way back */

static int np_on;
static char np_fmt[8], np_title[128];
static char fmt_list[224];
static uint32_t np_start, np_cur, np_total, np_us;
static int np_pos_sec;
static uint32_t nav_t;
static int spectrum_on = 1;
static int osd_raw = -1;
static int osd_midi_raw = -1;
static int osd_mixer_raw = -1;
static int help_open = 0;
static int setup_open = 0;
static int net_open = 0;
static int setup_sel = 0;
#define SETUP_FIXED 4   /* MIDI Synth, Tracker Mixer, Autoplay, Color theme; then .sf2 / .rom */
#define SETUP_MAX_SF2 12
#define SETUP_MAX_ROM 8
static char setup_sf2_list[SETUP_MAX_SF2][96];
static char setup_rom_list[SETUP_MAX_ROM][96];
static int setup_nsf2 = 0;
static int setup_nrom = 0;
static char mix_msg[40];
static int log_enabled;
static char dbg_all[48];

static uint32_t mix_t0, mix_w0;

static const int osd_vol[16] = { 0, 4, 8, 12, 16, 20, 24, 28, 32, 36, 40, 44, 48, 52, 56, 64 };

static player_view_t V;

static void idle_service(void) {
  if (!playing) return;
  /* Software FIFO codecs have an 8192-sample (171 ms) DAC FIFO cushion.
   * During UI draws, skip decoding while >85 ms remains buffered so menus and
   * analyzers paint atomically without mid-draw decode stalls. */
  if (mp3_active() || flac_fpga_active() || ogg_fpga_active() || wav_fpga_active()
      || fpga_tracker_mixer_kind() == 1) {
    if (audio_free() < 4096) return;
  }
  fmt_service();
}

static void view_fill(int audio) {
  fmt_info_t fi;
  fmt_audio_t fa;
  if (audio) {
    memset(&fi, 0, sizeof(fi));
    fmt_info(&fi);
    spectrum_on = fi.channels <= HEAVY_CHANNELS;
    fmt_set_analysis(0);
    fmt_audio(&fa);
  }

  V.path = br.path;
  V.ent = br.ent;
  V.nent = br.nent;
  V.sel = br.sel;
  V.top = br.top;
  V.user_list = br.user;
  V.user_play = (playing && play_ctx == PLAY_CTX_USER) ? pl_cur : -1;
  V.list_gen = pl_gen;
  V.playing = playing;
  V.now = np_on;
  V.status = msg;
  V.mix = mix_msg;
  V.format = np_fmt;
  V.title = np_title;
  fmt_grouped_list(fmt_list, sizeof(fmt_list));
  V.formats = fmt_list;
  V.spectrum_style = 0;
  V.warning = fmt_warning();
  V.skin = skin_name();
  V.elapsed = np_on ? (uint32_t) ((R_US - np_start) / 1000000u) : 0;
  V.cur = np_cur;
  V.total_pos = np_total;
  V.has_pos = (np_total != 0);
  V.total = np_pos_sec ? np_total
            : (V.has_pos && np_cur) ? (uint32_t) ((uint64_t) V.elapsed * np_total / np_cur) : 0;

  V.engine = fmt_engine_name();
  V.version = fmt_engine_version();
  V.build = PLAYER_BUILD;
  {
    const char *d = it_fpga_debug();
    if (!d || !d[0]) d = fpga_xm_debug();
    if (d && d[0]) {
      char *q = dbg_all;
      while (*d && q < dbg_all + (int) sizeof(dbg_all) - 1) *q++ = *d++;
      *q = 0;
      V.debug = dbg_all;
    } else V.debug = "";
  }
  V.logging = log_enabled;
  V.font_step = 0;
  V.aud_rate = (uint32_t) audio_rate();
  V.size = (br.sel >= 0 && br.sel < br.nent) ? br.ent[br.sel].size : 0;
  V.loading = (np_on && !playing) ? 1 : 0;
  V.error = msg;

  if (!audio) {
    V.frame++;
    V.fb = (int) (R_FB & 1);
    V.idle = playing ? idle_service : NULL;
    return;
  }

  V.channels = fi.channels;
  V.samples = fi.samples;
  V.order = fi.order;
  V.pattern = fi.pattern;
  V.row = fi.row;
  V.song_len = fi.song_len;
  V.speed = fi.speed;
  V.bpm = fi.bpm;
  V.sample_rate = fi.sample_rate;
  V.bitrate = fi.bitrate;
  V.bits = fi.bits;

  V.level_l = fa.level_l; V.level_r = fa.level_r;
  V.peak_l = fa.peak_l; V.peak_r = fa.peak_r;
  if (V.peak_l == 0 && V.peak_r == 0 && playing && !fa.paused && audio_tap_present()) {
    info_output_level(&V.peak_l, &V.peak_r);
  }
  V.spectrum = spectrum_on;
  memcpy(V.bands, fa.bands, sizeof(V.bands));
  memcpy(V.vu, fa.vu, sizeof(V.vu));
  V.volume = playing ? fa.volume : volume_setting;
  V.paused = fa.paused;

  V.frame++;
  V.fb = (int) (R_FB & 1);
  V.idle = playing ? idle_service : NULL;
  V.help_open = help_open;
  V.setup_open = setup_open;
  V.net_open = net_open;
  V.setup_sel = setup_sel;
  V.setup_nsf2 = setup_nsf2;
  V.setup_nrom = setup_nrom;
  V.setup_nslots = SETUP_FIXED + setup_nsf2 + setup_nrom;
  V.autoplay = autoplay;
  V.theme = theme_cur;
  V.setup_sf2_list = setup_sf2_list;
  V.setup_rom_list = setup_rom_list;
  V.hw_mixer_mode = audio_hw_mixer_enabled();
  V.hw_mixer_kind = playing ? fpga_tracker_mixer_kind() : 0;
  V.midi_sf2_mode = midi_fpga_get_synth_mode();
  V.midi_using_sf2 = midi_fpga_using_sf2();
  V.sf2_path = sf2_bank_path();
  V.sf2_name = sf2_bank_name();
  V.sf2_size = sf2_bank_size();
  V.sf2_loaded = sf2_is_loaded();
  V.sf2_presets = sf2_preset_count();
  V.sf2_samples = sf2_sample_count();
  V.sf2_voices = sf2_active_voices();
  V.opl4_rom_path = vgm_fpga_opl4_rom_path();
  V.opl4_rom_loaded = vgm_fpga_opl4_rom_loaded();
}

static void draw_view(void) {
  view_fill(1);
  skin_current()->draw(&V);
}

static void update_view(void) {
  view_fill(1);
  skin_current()->update(&V);
}

// While a list key repeats, only the list changes: no audio analysis, no player panel.
static void update_list_view(void) {
  view_fill(0);
  if (skin_current()->list) skin_current()->list(&V);
  else skin_current()->update(&V);
}

static void status(const char *s) {
  int i = 0;
  for (; s[i] && i < (int) sizeof(msg) - 1; i++) msg[i] = s[i];
  msg[i] = 0;
}

static int has_ext_ci(const char *name, const char *ext) {
  if (!name || !ext) return 0;
  int nl = str_len(name), el = str_len(ext);
  if (nl <= el) return 0;
  return str_ieq(name + nl - el, ext);
}

static int keep(const char *name, int dir) {
  return dir || fmt_supported(name) || playlist_supported(name)
         || has_ext_ci(name, ".sf2") || has_ext_ci(name, ".rom");
}

static void setup_add_unique(char list[][96], int *cnt, int max_n, const char *path) {
  if (!path || !path[0] || *cnt >= max_n) return;
  for (int i = 0; i < *cnt; i++) {
    if (str_eq(list[i], path)) return;
  }
  str_ncpy(list[*cnt], path, 96);
  (*cnt)++;
}

static void setup_scan_dir(const char *dir) {
  static DIR d;
  static FILINFO fi;
  if (!dir || !dir[0]) return;
  if (f_opendir(&d, dir) != FR_OK) return;
  while (f_readdir(&d, &fi) == FR_OK && fi.fname[0]) {
    if (playing) idle_service();
    if (fi.fattrib & AM_DIR) continue;
    int is_sf2 = has_ext_ci(fi.fname, ".sf2");
    int is_rom = has_ext_ci(fi.fname, ".rom");
    if (!is_sf2 && !is_rom) continue;
    char full[96];
    char *q = str_cpy(full, dir);
    if (q > full && q[-1] != '/') *q++ = '/';
    int rem = (int)sizeof(full) - (int)(q - full) - 1;
    if (rem > 0 && str_len(fi.fname) <= rem) {
      str_cpy(q, fi.fname);
      if (is_sf2) setup_add_unique(setup_sf2_list, &setup_nsf2, SETUP_MAX_SF2, full);
      else if (is_rom) setup_add_unique(setup_rom_list, &setup_nrom, SETUP_MAX_ROM, full);
    }
  }
  f_closedir(&d);
}

static void setup_scan_banks(void) {
  setup_nsf2 = 0;
  setup_nrom = 0;
  if (sf2_bank_path()[0]) setup_add_unique(setup_sf2_list, &setup_nsf2, SETUP_MAX_SF2, sf2_bank_path());
  if (vgm_fpga_opl4_rom_path()[0]) setup_add_unique(setup_rom_list, &setup_nrom, SETUP_MAX_ROM, vgm_fpga_opl4_rom_path());
  setup_scan_dir(br.path);
  static const char *const dirs[] = { "/", "/sf2", "/midi", "/soundfonts", "/tsconf", "/roms", "/vgm" };
  for (unsigned i = 0; i < sizeof(dirs) / sizeof(dirs[0]); i++) {
    setup_scan_dir(dirs[i]);
  }
  int total = SETUP_FIXED + setup_nsf2 + setup_nrom;
  if (setup_sel >= total) setup_sel = 0;
}

static void save_banks_cfg(void) {
  settings_save_banks(sf2_bank_path(), vgm_fpga_opl4_rom_path(),
                      midi_fpga_get_synth_mode(), audio_hw_mixer_enabled());
}

static void load_sf2_bank_ui(const char *full) {
  int was_midi = playing && midi_fpga_active();
  if (was_midi) midi_fpga_pause(1);
  status("loading SF2 bank...");
  draw_view();
  int rc = sf2_load_file(full, NULL);
  if (rc == 0) {
    midi_fpga_set_synth_mode(1);
    save_banks_cfg();
    char b[64], *q = str_cpy(b, "SF2: ");
    str_ncpy(q, sf2_bank_name(), (int)sizeof(b) - (int)(q - b));
    status(b);
  } else {
    status(sf2_error()[0] ? sf2_error() : "SF2: load failed");
  }
  if (was_midi) midi_fpga_pause(0);
  draw_view();
}

static void load_opl4_rom_ui(const char *full) {
  status("loading OPL4 ROM...");
  draw_view();
  int rc = vgm_fpga_load_opl4_rom_file(full, NULL);
  if (rc == 0) {
    save_banks_cfg();
    status("OPL4 YRW801 ROM loaded");
  } else {
    status("OPL4 ROM: load failed");
  }
  draw_view();
}

static int sd2_err = 0;

static void list(void) {
  int n = browser_reload(&br, keep, playing ? idle_service : NULL);
  sd2_err = (n < 0);
  { char b[32], *q = str_cpy(b, "SD2: "); q = u2s(q, (uint32_t) (n < 0 ? 0 : n), 0);
    q = str_cpy(q, " entries"); status(b); }
  if (n < 0) {
    if (n == -3) {
      status("SD2: too many files (RAM)");
    } else {
      char b[64], *q = str_cpy(b, "SD2 i=");
      q = u2s(q, (uint32_t) sd_last_init_rc(), 0);
      q = str_cpy(q, " f=");
      q = u2s(q, (uint32_t) fs_last_fr(), 0);
      q = str_cpy(q, " r=");
      q = u2s(q, (uint32_t) sd_last_read_rc(), 0);
      q = str_cpy(q, " d=");
      q = u2s(q, (uint32_t) sd_sck_div(), 0);
      q = str_cpy(q, " x=");
      uint32_t dg = sd_init_diag();
      static const char hx[] = "0123456789ABCDEF";
      for (int k = 20; k >= 0; k -= 4) *q++ = hx[(dg >> k) & 0xF];
      *q = 0;
      status(b);
    }
    return;
  }
  if (br.sel >= br.top + ROWS) br.top = br.sel - ROWS + 1;
}

static void np_copy(const fmt_module_t *m, const char *name) {
  int i = 0;
  for (; m->id[i] && i < (int) sizeof(np_fmt) - 1; i++) np_fmt[i] = m->id[i];
  np_fmt[i] = 0;
  const char *t = fmt_title();
  if (!t || !t[0]) t = name;
  for (i = 0; t && t[i] && i < (int) sizeof(np_title) - 1; i++) np_title[i] = t[i];
  np_title[i] = 0;
}

static void np_begin(const fmt_module_t *m, const char *name) {
  np_on = 1; np_start = R_US; np_cur = np_total = np_us = 0; np_pos_sec = 0;
  np_copy(m, name);
}

static void np_set(const fmt_module_t *m, const char *name) {
  np_on = 1; np_start = R_US; np_cur = np_total = np_us = 0; np_pos_sec = 0;
  np_copy(m, name);
}

static void refresh_playing_status(void) {
  if (!playing || !cur_fmt) return;
  char b[64], *q = b;
  q = str_cpy(b, playing_sd1 ? "playing SD1 " : "playing ");
  q = str_cpy(q, cur_fmt->id);
  int cur1 = 0, tot = 0;
  if (fmt_subsong(0, &cur1, &tot) && tot > 1) {
    q = str_cpy(q, " [Sub ");
    q = u2s(q, (uint32_t)cur1, 0);
    *q++ = '/';
    q = u2s(q, (uint32_t)tot, 0);
    *q++ = ']';
    *q = 0;
  }
  status(b);
}

static void playing_status(const fmt_module_t *m, int sd1, const char *name) {
  cur_fmt = m;
  playing_sd1 = sd1;
  refresh_playing_status();
  np_set(m, name);
}

static void progress(uint32_t done, uint32_t total) {
  np_cur = done; np_total = total;
  if (np_on) {
    view_fill(1);
    skin_current()->progress(&V);
  }
}

// A short press must not be missed while the skip loop is busy starting engines.
static int esc_down(void) {
  uint32_t k0 = R_KBD0, k1 = R_KBD1;
  uint8_t keys[6] = { (uint8_t) (k0 >> 8), (uint8_t) (k0 >> 16), (uint8_t) (k0 >> 24),
                      (uint8_t) k1, (uint8_t) (k1 >> 8), (uint8_t) (k1 >> 16) };
  for (int i = 0; i < 6; i++) if (keys[i] == K_ESC) return 1;
  return 0;
}

static int load_cancelled;   /* the last play_file() was stopped by Esc */

// Start one track by its absolute path (the caller sets play_ctx). 1 when it plays.
static int play_file(const char *full, const char *name, uint32_t size) {
  const fmt_module_t *m = fmt_by_ext(name);
  if (!m) { status("no player for this format"); draw_view(); return 0; }
  load_cancelled = 0;
  FIL f;
  if (fs_open(full, &f) != 0) { status("can't open the file"); draw_view(); return 0; }
  uint32_t file_size = size ? size : (uint32_t) f_size(&f);
  fmt_stop();
  playing = 0;
  status("sending...");
  np_begin(m, name);
  draw_view();
  play_src_t src = { &f, NULL };
  playing_sd1 = 0;
  { char *q = str_cpy(loading_path, full); (void) q; }
  src_cancel_begin(esc_down);          /* Esc aborts the load: the module's reads fail */
  int rc = m->play(&src, file_size, progress);
  load_cancelled = src_cancel_end() || esc_down();
  loading_path[0] = 0;
  f_close(&f);
  if (load_cancelled) {
    /* Esc after the last read (while the module was parsing): drop what it started */
    if (rc == 0) fmt_stop();
    np_on = 0;
    status("loading cancelled");
    update_view();
    return 0;
  }
  if (rc == 0) {
    { char *q = str_cpy(cur_path, full); (void) q; }
    playing = 1;
    fmt_pause(0);                    /* a new track always starts playing */
    fmt_set_volume(volume_setting);
    /* Pre-fill DAC FIFO cushion (>135 ms) BEFORE resetting underrun stats so U starts at 0. */
    if (mp3_active() || flac_fpga_active() || ogg_fpga_active() || wav_fpga_active()
        || cop_fpga_active() || tfm_fpga_active() || fur_fpga_active() || vgm_fpga_active()
        || ay_emul_active() || con_active()
        || fpga_tracker_mixer_kind() == 1) {
      for (int p = 0; p < 32 && audio_free() >= 1800; p++) fmt_service();
    }
    audio_reset_stats();
    mix_t0 = R_US; mix_w0 = audio_written(); mix_msg[0] = 0;
    playing_status(m, 0, name);
    resume_due = play_ctx == PLAY_CTX_USER;
    resume_t0 = R_US;
  } else {
    np_on = 0;
    status(m->error ? m->error() : fmt_error());
  }
  update_view();
  return rc == 0;
}

static int play_memory(const char *name, const uint8_t *buf, uint32_t size) {
  if (!buf || size < 16) { status("online: empty file"); update_view(); return 0; }
  const fmt_module_t *m = fmt_by_ext(name);
  if (!m) m = fmt_by_head(buf, size < 4096u ? size : 4096u);
  if (!m) { status("online: unsupported format"); update_view(); return 0; }
  fmt_stop();
  playing = 0;
  playing_sd1 = 0;
  np_begin(m, name);
  uint32_t t0 = R_US;
  while (!(R_SDRAM & 1) && (uint32_t)(R_US - t0) < 200000u) {}
  memcpy((void *)(uintptr_t)SDRAM_BASE, buf, size);
  play_src_t src = { NULL, (const uint8_t *)(uintptr_t)SDRAM_BASE };
  int rc = m->play(&src, size, NULL);
  if (rc == 0) {
    cur_path[0] = 0;
    play_ctx = PLAY_CTX_ONLINE;
    playing = 1;
    fmt_pause(0);
    fmt_set_volume(volume_setting);
    if (mp3_active() || flac_fpga_active() || ogg_fpga_active() || wav_fpga_active()
        || cop_fpga_active() || tfm_fpga_active() || fur_fpga_active() || vgm_fpga_active()
        || ay_emul_active() || con_active()
        || fpga_tracker_mixer_kind() == 1) {
      for (int p = 0; p < 32 && audio_free() >= 1800; p++) fmt_service();
    }
    audio_reset_stats();
    mix_t0 = R_US; mix_w0 = audio_written(); mix_msg[0] = 0;
    playing_status(m, 0, name);
  } else {
    np_on = 0;
    status(m->error ? m->error() : fmt_error());
  }
  update_view();
  return rc == 0;
}

static void net_redraw(void);
static int net_abort_poll(void);

static void net_idle_service(void) {
  if (playing) fmt_service();
  if (np_on && (uint32_t)(R_US - np_us) >= 50000u) {
    np_us = R_US;
    uint32_t c, t;
    int r = fmt_position(&c, &t);
    if (r) { np_cur = c; np_total = t; np_pos_sec = (r == 2); }
    update_view();
  }
}

static void net_save_last(void) {
  uint32_t sz = 0;
  const char *fn = 0;
  const uint8_t *buf = esp_net_last_buf(&sz, &fn);
  net_browser_view_t *nb = esp_net_view();
  if (!buf || !sz || !fn || !fn[0]) {
    str_ncpy(nb->status, "Nothing downloaded yet to save", sizeof(nb->status));
    update_view();
    return;
  }
  // Sanitize filename for FAT32
  char clean[68];
  int j = 0;
  for (int i = 0; fn[i] && j < 63; i++) {
    char c = fn[i];
    if (c == '/' || c == '\\' || c == ':' || c == '*' || c == '?' || c == '"' || c == '<' || c == '>' || c == '|') c = '_';
    clean[j++] = c;
  }
  clean[j] = 0;
  char dst[96];
  char *p = dst;
  if (fs_dir_exists("/DOWNLOADS")) p = str_cpy(p, "/DOWNLOADS/");
  else p = str_cpy(p, "/");
  str_cpy(p, clean);

  str_ncpy(nb->status, "Saving to SD2...", sizeof(nb->status));
  update_view();
  int rc = fs_save_file(dst, buf, sz, net_idle_service);
  if (rc == FS_SAVE_OK) {
    char okm[96];
    char *q = str_cpy(okm, "Saved to SD2: ");
    str_ncpy(q, dst, (int)(sizeof(okm) - (size_t)(q - okm)));
    str_ncpy(nb->status, okm, sizeof(nb->status));
  } else {
    char erm[96];
    char *q = str_cpy(erm, "SD2 save failed: ");
    str_ncpy(q, fs_save_error(rc), (int)(sizeof(erm) - (size_t)(q - erm)));
    str_ncpy(nb->status, erm, sizeof(nb->status));
  }
  update_view();
}

static int play_selected(void) {
  const fs_entry_t *e = browser_selected(&br);
  if (!e) return 0;
  if (e->dir || playlist_supported(e->name)) {
    int n = browser_enter(&br, keep, playing ? idle_service : NULL);
    if (n < 0) {
      status(n == -3 ? "SD2: too many files (RAM)" : "SD2: can't open the directory/playlist");
      draw_view();
      return 0;
    }
    if (n == BROWSER_ENTER_PLAYLIST) {
      if (br.nent == 0) { status("empty playlist"); draw_view(); return 0; }
      play_ctx = PLAY_CTX_PLAYLIST;
      return play_selected();          // the playlist starts with its first track
    }
    if (n == BROWSER_ENTER_DIR) update_list_view();
    return 1;
  }

  char full[FS_PATH_MAX + FS_NAME_MAX + 2];
  if (browser_selected_path(&br, full, sizeof(full)) != 0) { status("SD2: path too long"); draw_view(); return 0; }
  if (has_ext_ci(e->name, ".sf2")) {
    load_sf2_bank_ui(full);
    return 1;
  }
  if (has_ext_ci(e->name, ".rom")) {
    load_opl4_rom_ui(full);
    return 1;
  }
  if (!fmt_by_ext(e->name)) { status("no player for this format"); draw_view(); return 0; }
  if (br.user) { play_ctx = PLAY_CTX_USER; pl_cur = br.sel; }
  else play_ctx = br.playlist ? PLAY_CTX_PLAYLIST : PLAY_CTX_DIR;
  return play_file(full, e->name, e->size);
}

static void reload_current_track(void) {
  if (!playing || !cur_path[0]) return;
  const char *name = cur_path;
  for (const char *p = cur_path; *p; p++) if (*p == '/') name = p + 1;
  const fmt_module_t *m = fmt_by_ext(name);
  if (!m) return;
  FIL f;
  if (fs_open(cur_path, &f) != 0) return;
  uint32_t file_size = (uint32_t)f_size(&f);
  fmt_stop();
  playing = 0;
  play_src_t src = { &f, NULL };
  { char *q = str_cpy(loading_path, cur_path); (void) q; }
  int rc = m->play(&src, file_size, progress);
  loading_path[0] = 0;
  f_close(&f);
  if (rc == 0) {
    playing = 1;
    fmt_pause(0);
    fmt_set_volume(volume_setting);
    for (int p = 0; p < 16 && audio_free() >= 1800; p++) fmt_service();
    audio_reset_stats();
    mix_t0 = R_US; mix_w0 = audio_written(); mix_msg[0] = 0;
    playing_status(m, 0, name);
  } else {
    np_on = 0;
    status(m->error ? m->error() : fmt_error());
  }
}

static void set_hw_mixer_ui(int new_hw) {
  audio_set_hw_mixer(new_hw);
  save_banks_cfg();
  int was_tracker = playing && (fpga_tracker_mixer_kind() != 0);
  if (was_tracker) reload_current_track();
  status(new_hw ? "Mixer: HW FPGA (32-ch TDM)" : "Mixer: SW CPU (Optimized)");
  draw_view();
}

// The next file of the SD2 list (the current directory) that actually plays. Files that the
// registry does not know and files whose engine refuses to start are skipped, one after another;
// Esc interrupts the search and the end of the list stops it. It does not wrap.
static int next_track(void) {
  if (playing_sd1) return 0;
  if (play_ctx == PLAY_CTX_ONLINE) {
    net_browser_view_t *nb = esp_net_view();
    if (!nb || !nb->items || nb->nitems <= 0) return 0;
    // ModArchive Random item in root menu: keep playing random modules!
    if (nb->mode == NET_SRC_ROOT && net_play_idx >= 0 && net_play_idx < nb->nitems && !nb->items[net_play_idx].is_dir) {
      const uint8_t *buf = 0; uint32_t sz = 0; const char *fn = 0;
      int rc = esp_net_activate(net_play_idx, &buf, &sz, &fn, net_redraw, net_idle_service, net_abort_poll);
      if (rc == 1 && buf && sz > 0 && play_memory(fn, buf, sz)) return 1;
      return -1;
    }
    for (int i = net_play_idx + 1; i < nb->nitems; i++) {
      if (nb->items[i].is_dir) continue;
      if (esc_down()) return -1;
      net_play_idx = i;
      nb->sel = i;
      if (nb->sel < nb->top) nb->top = nb->sel;
      if (nb->sel >= nb->top + 36) nb->top = nb->sel - 36 + 1;
      const uint8_t *buf = 0; uint32_t sz = 0; const char *fn = 0;
      int rc = esp_net_activate(i, &buf, &sz, &fn, net_redraw, net_idle_service, net_abort_poll);
      if (rc == 1 && buf && sz > 0 && play_memory(fn, buf, sz)) return 1;
      if (esc_down()) return -1;
    }
    return 0;
  }
  if (play_ctx == PLAY_CTX_USER) {
    /* My Playlist plays on whatever the panel shows: the entries are not the browser's */
    const fs_entry_t *pe = userpl_entries();
    for (int i = pl_cur + 1; i < userpl_count(); i++) {
      if (!fmt_supported(pe[i].name)) continue;
      if (esc_down()) return -1;
      pl_cur = i;
      if (br.user) {
        br.sel = i;
        if (br.sel < br.top) br.top = br.sel;
        if (br.sel >= br.top + ROWS) br.top = br.sel - ROWS + 1;
      }
      if (play_file(pe[i].path, pe[i].name, pe[i].size)) return 1;
      if (load_cancelled) return -1;
    }
    return 0;
  }
  if (br.user) return 0;   /* the directory of this track is not on the panel now */
  for (int i = br.sel + 1; i < br.nent; i++) {
    if (br.ent[i].dir || !fmt_supported(br.ent[i].name)) continue;
    if (esc_down()) return -1;   /* the user cancelled the search */
    br.sel = i;
    if (br.sel < br.top) br.top = br.sel;
    if (br.sel >= br.top + ROWS) br.top = br.sel - ROWS + 1;
    if (play_selected()) return 1;
    if (load_cancelled) return -1;
  }
  return 0;
}

// ---- My Playlist: Ins/Q add, Del/X remove, Shift+Up/Down/Home/End move, L/F3 show / hide ----

// The header of the list view: the .m3u, " *" while it has changes not saved.
static void pl_title(void) {
  if (!br.user) return;
  char *q = br.path, *end = br.path + sizeof(br.path) - 3;
  for (const char *p = userpl_file(); *p && q < end; p++) *q++ = *p;
  if (userpl_dirty()) { *q++ = ' '; *q++ = '*'; }
  *q = 0;
}

// Open an .m3u for editing; 1 ok. The changes of the list open before are saved first.
static int pl_open(const char *path) {
  if (userpl_loaded() && str_eq(path, userpl_file())) return 1;
  if (userpl_dirty()) {
    int rc = userpl_save(playing ? idle_service : NULL);
    if (rc != FS_SAVE_OK) { status(fs_save_error(rc)); return 0; }
  }
  int rc = userpl_open(path);
  if (rc) { status(userpl_open_error(rc)); return 0; }
  if (play_ctx == PLAY_CTX_USER) play_ctx = PLAY_CTX_DIR;   /* the list that plays is gone */
  pl_cur = -1;
  settings_save_pl_file(path);
  return 1;
}

// 1 when the list can be shown and edited: the first time, the .m3u of the last session
static int pl_load(void) {
  if (userpl_loaded()) return 1;
  char saved[FS_PATH_MAX];
  if (settings_load_pl_file(saved, sizeof(saved)) != 0 || !saved[0]) str_cpy(saved, USERPL_DEFAULT);
  if (userpl_open(saved) == 0) return 1;
  if (!str_eq(saved, USERPL_DEFAULT)) return pl_open(USERPL_DEFAULT);   /* that file is gone */
  int rc = userpl_open(USERPL_DEFAULT);
  if (rc) { status(userpl_open_error(rc)); return 0; }
  return 1;
}

static void pl_save_now(void) {
  if (!userpl_dirty()) return;
  status("saving playlist...");
  update_list_view();
  int rc = userpl_save(playing ? idle_service : NULL);
  pl_save_failed = rc != FS_SAVE_OK;
  if (rc == FS_SAVE_OK) {
    pl_fs_changed = 1;
    char b[64], *q = str_cpy(b, "saved ");
    const char *f = userpl_file(), *nm = f;
    for (const char *p = f; *p; p++) if (*p == '/') nm = p + 1;
    str_ncpy(q, nm, (int) sizeof(b) - (int) (q - b));
    status(b);
  } else {
    status(fs_save_error(rc));
  }
  pl_title();
  pl_gen++;
}

// The entries changed: the panel takes the new list, the save is scheduled.
static void pl_changed(void) {
  browser_user_sync(&br, userpl_entries(), userpl_count());
  pl_title();
  if (br.sel >= br.top + ROWS) br.top = br.sel - ROWS + 1;
  pl_gen++;
  pl_edit_t = R_US;
  pl_save_failed = 0;
}

static int keep_track(const char *name, int dir) { return !dir && fmt_supported(name); }

static void pl_status_count(const char *head, int n) {
  char b[64], *q = str_cpy(b, head);
  q = u2s(q, (uint32_t) n, 0);
  q = str_cpy(q, " (");
  q = u2s(q, (uint32_t) userpl_count(), 0);
  *q++ = '/';
  q = u2s(q, USERPL_MAX, 0);
  str_cpy(q, ")");
  status(b);
}

// Add the selected entry: a track, every track of a directory (not its subdirectories), or every
// track of an .m3u / .ayl. The cursor steps down after a track so Ins can be pressed in a row.
static void pl_add_selected(void) {
  const fs_entry_t *e = browser_selected(&br);
  if (!e) return;
  if (br.user) { status("already in the playlist"); return; }
  if (!pl_load()) return;
  char full[FS_PATH_MAX + FS_NAME_MAX + 2];
  if (browser_selected_path(&br, full, sizeof(full)) != 0) { status("path too long"); return; }
  int added = 0, rc = 0, skipped = 0;
  if (e->dir) {
    fs_entry_t *lst = NULL;
    int n = fs_list_alloc(full, &lst, keep_track, playing ? idle_service : NULL);
    if (n < 0) { status(n == -3 ? "SD2: too many files (RAM)" : "SD2: can't open the directory"); return; }
    for (int i = 0; i < n; i++) {
      char p[USERPL_PATH_MAX + 2];
      int fl = str_len(full), nl = str_len(lst[i].name);
      if (fl + 1 + nl > USERPL_PATH_MAX) { skipped++; continue; }
      char *q = str_cpy(p, full);
      *q++ = '/';
      str_cpy(q, lst[i].name);
      rc = userpl_add(p, lst[i].size);
      if (rc == -2) { skipped++; rc = 0; continue; }
      if (rc) break;
      added++;
    }
    fs_free_list(lst, n);
  } else if (playlist_supported(e->name)) {
    fs_entry_t *lst = NULL;
    int n = playlist_load(full, &lst);
    if (n < 0) { status("can't read the playlist file"); return; }
    for (int i = 0; i < n; i++) {
      rc = userpl_add(lst[i].path, 0);
      if (rc == -2) { skipped++; rc = 0; continue; }
      if (rc) break;
      added++;
    }
    fs_free_list(lst, n);
  } else if (fmt_supported(e->name)) {
    rc = userpl_add(full, e->size);
    if (rc == 0) {
      added = 1;
      if (br.sel + 1 < br.nent) br.sel++;
    }
  } else {
    status("not a music file");
    return;
  }
  if (added) pl_changed();
  if (rc == -1) pl_status_count("playlist full, added ", added);
  else if (rc == -3) pl_status_count("no memory, added ", added);
  else if (rc == -2 || (!added && skipped)) status("path too long for the playlist");
  else pl_status_count("+ playlist: ", added);
}

static void pl_remove_selected(void) {
  if (!br.user || br.sel < 0 || br.sel >= br.nent) return;
  int i = br.sel;
  if (userpl_remove(i) != 0) return;
  if (play_ctx == PLAY_CTX_USER) {
    if (i < pl_cur) pl_cur--;
    else if (i == pl_cur) pl_cur = i - 1;   /* the track plays on; the one after it is next */
  }
  pl_changed();
  pl_status_count("removed, left ", userpl_count());
}

static void pl_move(int dir) {
  int i = br.sel, j = i + dir;
  if (!br.user || j < 0 || j >= br.nent) return;
  if (userpl_swap(i, j) != 0) return;
  if (play_ctx == PLAY_CTX_USER) {
    if (pl_cur == i) pl_cur = j;
    else if (pl_cur == j) pl_cur = i;
  }
  br.sel = j;
  if (br.sel < br.top) br.top = br.sel;
  pl_changed();
}

static void pl_clear(void) {
  if (!br.user) return;
  if (!userpl_count()) { status("the playlist is empty"); return; }
  if (!pl_clear_t || (uint32_t) (R_US - pl_clear_t) > 2000000u) {
    pl_clear_t = R_US;
    status("Shift+Del again: clear the playlist");
    return;
  }
  pl_clear_t = 0;
  userpl_clear();
  if (play_ctx == PLAY_CTX_USER) pl_cur = -1;
  br.sel = br.top = 0;
  pl_changed();
  status("playlist cleared");
}

// L / F3: leave the list view (saving), or open it: on an .m3u of the file selector that file,
// else the .m3u edited last.
// Back from the list view to the directory (saving the list first).
static void pl_leave_view(void) {
  pl_save_now();
  browser_up(&br, keep, playing ? idle_service : NULL);
  if (pl_fs_changed && !br.playlist) {
    /* the .m3u may be new: list the directory again, the cursor stays on the same name */
    char name[FS_NAME_MAX + 1];
    const fs_entry_t *e = browser_selected(&br);
    str_ncpy(name, e ? e->name : "", sizeof(name));
    if (browser_reload(&br, keep, playing ? idle_service : NULL) >= 0) {
      for (int i = 0; i < br.nent; i++) if (str_eq(br.ent[i].name, name)) { br.sel = i; break; }
      if (br.sel < br.top) br.top = br.sel;
      if (br.sel >= br.top + ROWS) br.top = br.sel - ROWS + 1;
    }
  }
  pl_fs_changed = 0;
}

static void pl_show_view(void);
static void pl_toggle_view(void) {
  if (br.user) {
    pl_leave_view();
    return;
  }
  const fs_entry_t *e = browser_selected(&br);
  if (e && !e->dir && !br.playlist && playlist_is_m3u(e->name)) {
    char full[FS_PATH_MAX + FS_NAME_MAX + 2];
    if (browser_selected_path(&br, full, sizeof(full)) != 0 || str_len(full) >= FS_PATH_MAX - 8) {
      status("path too long"); return;
    }
    if (!pl_open(full)) return;
  } else if (!pl_load()) {
    return;
  }
  pl_show_view();
}

// Show the open .m3u in the panel.
static void pl_show_view(void) {
  browser_user_open(&br, userpl_entries(), userpl_count(), userpl_file());
  pl_title();
  if (play_ctx == PLAY_CTX_USER && playing && pl_cur >= 0 && pl_cur < br.nent) br.sel = pl_cur;
  if (br.sel < br.top) br.top = br.sel;
  if (br.sel >= br.top + ROWS) br.top = br.sel - ROWS + 1;
  pl_gen++;
  status(userpl_count() ? "Del:remove Shift+Up/Dn:move S:save"
                        : "empty: Ins/Q in the file list adds");
}

// F12: a soft reset of the core program: stop the engine, reset the list state and jump to the
// reset vector. crt0 clears .bss, main -> player_run re-initializes the SPI/SD/GFX/audio/formats.
static void core_reset(void) __attribute__((noreturn));
static void core_reset(void) {
  esp_net_release();
  pl_save_now();
  if (theme_due) resume_save_opts(opts_word());
  fmt_stop();
  browser_free(&br);
  browser_init(&br);
  msg[0] = 0;
  playing = 0;
  play_ctx = PLAY_CTX_DIR;
  np_on = 0;
  void (*reset_vector)(void) = (void *) 0;
  reset_vector();
  for (;;) ;
}

static void net_redraw(void) {
  update_view();
}

static int net_abort_poll(void) {
  key_ev_t ke;
  while (key_next(&ke)) {
    if (ke.key == K_ESC || ke.key == K_F4) return 1;
  }
  return 0;
}

static void key(key_ev_t *e) {
  int nav = 0;
  if (e->key == K_F1 || e->key == K_H) {
    if (e->repeat) return;
    help_open = !help_open;
    if (help_open) {
      setup_open = 0;
      net_open = 0;
      status("F1/H: Help - Controls & Supported Formats");
    } else {
      if (playing) refresh_playing_status(); else status("ready");
    }
    draw_view();
    return;
  }
  if (e->key == K_F2) {
    if (e->repeat) return;
    setup_open = !setup_open;
    if (setup_open) {
      help_open = 0;
      net_open = 0;
      setup_scan_banks();
      status("F2: Sound Banks & Synth Setup");
    } else {
      if (playing) refresh_playing_status(); else status("ready");
    }
    draw_view();
    return;
  }
  if (e->key == K_F4) {
    if (e->repeat) return;
    net_open = !net_open;
    if (net_open) {
      help_open = 0;
      setup_open = 0;
      net_browser_view_t *nb = esp_net_view();
      if (!nb->items || nb->nitems == 0) esp_net_init_root();
      status("F4: Online Module Archives (ModArchive / Modland / ZXArt)");
      draw_view();
    } else {
      esp_net_release();
      if (playing) refresh_playing_status(); else status("ready");
      draw_view();
    }
    return;
  }
  if (net_open) {
    net_browser_view_t *nb = esp_net_view();
    if (nb->search_active) {
      if (e->key == K_ESC) {
        nb->search_active = 0;
        str_ncpy(nb->status, "Search cancelled", sizeof(nb->status));
        update_view();
        return;
      }
      if (e->key == K_ENTER || e->key == K_KPENTER) {
        nb->search_active = 0;
        if (nb->search_len > 0) {
          esp_net_search(nb->search_buf, net_redraw, net_idle_service, net_abort_poll);
        }
        draw_view();
        return;
      }
      if (e->key == K_BKSP) {
        if (nb->search_len > 0) nb->search_buf[--nb->search_len] = 0;
        update_view();
        return;
      }
      if (e->ch >= 0x20 && e->ch < 0x7F && nb->search_len < (int)sizeof(nb->search_buf) - 1) {
        nb->search_buf[nb->search_len++] = e->ch;
        nb->search_buf[nb->search_len] = 0;
        update_view();
      }
      return;
    }

    if (e->key == K_ESC) {
      net_open = 0;
      esp_net_release();
      if (playing) refresh_playing_status(); else status("ready");
      draw_view();
      return;
    }
    if (e->key == K_BKSP) {
      if (nb->mode != NET_SRC_ROOT) {
        esp_net_back(net_redraw, net_idle_service, net_abort_poll);
        draw_view();
      } else {
        net_open = 0;
        esp_net_release();
        if (playing) refresh_playing_status(); else status("ready");
        draw_view();
      }
      return;
    }
    if (nb->mode == NET_SRC_DIAG) {
      if (e->key == K_R && !e->repeat) {
        esp_net_run_test(net_redraw, playing ? idle_service : NULL, net_abort_poll);
        update_view();
      }
      return;
    }
    if (e->ch == '/') {
      nb->search_active = 1;
      nb->search_buf[0] = 0;
      nb->search_len = 0;
      const char *prompt = (nb->mode == NET_SRC_ZXART)   ? "Search ZXArt.ee (Enter to search, Esc to cancel)" :
                           (nb->mode == NET_SRC_MODLAND) ? "Jump to name in this Modland folder (Enter / Esc)" :
                                                           "Search ModArchive (Enter to search, Esc to cancel)";
      str_ncpy(nb->status, prompt, sizeof(nb->status));
      update_view();
      return;
    }
    if (e->key == K_S && !e->repeat) {
      net_save_last();
      return;
    }
    if ((e->key == K_LBRACKET || e->key == K_RBRACKET) && !e->repeat) {
      esp_net_page(e->key == K_RBRACKET ? +1 : -1, net_redraw, net_idle_service, net_abort_poll);
      draw_view();
      return;
    }
    int vis = 36;
    if (e->key == K_UP && nb->nitems > 0) {
      if (nb->sel > 0) nb->sel--;
      if (nb->sel < nb->top) nb->top = nb->sel;
      update_view();
      return;
    }
    if (e->key == K_DOWN && nb->nitems > 0) {
      if (nb->sel + 1 < nb->nitems) nb->sel++;
      if (nb->sel >= nb->top + vis) nb->top = nb->sel - vis + 1;
      update_view();
      return;
    }
    if (e->key == K_PGUP && nb->nitems > 0) {
      nb->sel -= vis; if (nb->sel < 0) nb->sel = 0;
      if (nb->sel < nb->top) nb->top = nb->sel;
      update_view();
      return;
    }
    if (e->key == K_PGDN && nb->nitems > 0) {
      nb->sel += vis; if (nb->sel >= nb->nitems) nb->sel = nb->nitems - 1;
      if (nb->sel >= nb->top + vis) nb->top = nb->sel - vis + 1;
      update_view();
      return;
    }
    if (e->key == K_HOME && nb->nitems > 0) {
      nb->sel = 0; nb->top = 0;
      update_view();
      return;
    }
    if (e->key == K_END && nb->nitems > 0) {
      nb->sel = nb->nitems - 1;
      if (nb->sel >= nb->top + vis) nb->top = nb->sel - vis + 1;
      update_view();
      return;
    }
    if ((e->key == K_ENTER || e->key == K_KPENTER) && !e->repeat && nb->nitems > 0) {
      const uint8_t *buf = 0;
      uint32_t sz = 0;
      const char *fn = 0;
      int rc = esp_net_activate(nb->sel, &buf, &sz, &fn, net_redraw, net_idle_service, net_abort_poll);
      if (rc == 1 && buf && sz > 0) {
        net_play_idx = nb->sel;
        play_memory(fn, buf, sz);
      }
      draw_view();
      return;
    }
    if (e->key == K_SPACE) {
      int p = fmt_pause(-1);
      status(p ? "paused" : "playing");
      update_view();
      return;
    }
    if (e->key == K_MINUS || e->key == K_EQUAL) {
      int v = volume_setting + (e->key == K_EQUAL ? 4 : -4);
      if (v < 0) v = 0;
      if (v > 64) v = 64;
      volume_setting = v;
      vol_saved = 1;
      theme_due = 1;
      theme_t0 = R_US;
      fmt_set_volume(v);
      update_view();
      return;
    }
    if (e->key == K_F12) core_reset();
    // Allow jumping straight from F4 Online Browser to any OCP visualizer / file browser (F/C/T/I/N/G/O/P/W)
    if (e->key == K_F || e->key == K_C || e->key == K_T || e->key == K_I ||
        e->key == K_N || e->key == K_G || e->key == K_O || e->key == K_P || e->key == K_W) {
      net_open = 0;
      if (playing) refresh_playing_status(); else status("ready");
      skin_event_t se = { SKIN_EV_KEY, e->key, 0, 0, 0, 0 };
      if (skin_current()->event) skin_current()->event(&se);
      draw_view();
      return;
    }
    return;
  }
  if (help_open) {
    if (e->key == K_ESC || e->key == K_ENTER || e->key == K_KPENTER) {
      help_open = 0;
      status(playing ? "playing" : "ready");
      draw_view();
      return;
    }
    if (e->key == K_SPACE) {
      int p = fmt_pause(-1);
      status(p ? "paused" : "playing");
      update_view();
      return;
    }
    if (e->key == K_MINUS || e->key == K_EQUAL) {
      int v = volume_setting + (e->key == K_EQUAL ? 4 : -4);
      if (v < 0) v = 0;
      if (v > 64) v = 64;
      volume_setting = v;
      vol_saved = 1;
      theme_due = 1;
      theme_t0 = R_US;
      fmt_set_volume(v);
      update_view();
      return;
    }
    if (e->key == K_F12) core_reset();
    if (e->key == K_F || e->key == K_C || e->key == K_T || e->key == K_I ||
        e->key == K_N || e->key == K_G || e->key == K_O || e->key == K_P || e->key == K_W) {
      help_open = 0;
      if (playing) refresh_playing_status(); else status("ready");
      skin_event_t se = { SKIN_EV_KEY, e->key, 0, 0, 0, 0 };
      if (skin_current()->event) skin_current()->event(&se);
      draw_view();
      return;
    }
    return;
  }
  if (setup_open) {
    int total = SETUP_FIXED + setup_nsf2 + setup_nrom;
    if (e->key == K_ESC) {
      setup_open = 0;
      draw_view();
      return;
    } else if (e->key == K_UP) {
      if (setup_sel > 0) setup_sel--;
      draw_view();
      return;
    } else if (e->key == K_DOWN) {
      if (setup_sel + 1 < total) setup_sel++;
      draw_view();
      return;
    } else if (e->key == K_LEFT || e->key == K_RIGHT || e->key == K_ENTER || e->key == K_KPENTER) {
      if (setup_sel == 0) {
        int nm = !midi_fpga_get_synth_mode();
        if (nm && !sf2_has_path() && setup_nsf2 > 0) {
          load_sf2_bank_ui(setup_sf2_list[0]);
          return;
        }
        midi_fpga_set_synth_mode(nm);
        save_banks_cfg();
        status(nm ? (sf2_has_path() ? "MIDI: SF2 Bank (HW Mixer)" : "MIDI: SF2 (pick .sf2 below)") : "MIDI: SAM2695 Hardware");
        draw_view();
        return;
      } else if (setup_sel == 1) {
        set_hw_mixer_ui(!audio_hw_mixer_enabled());
        return;
      } else if (setup_sel == 2) {
        int on = !autoplay;
        int was = autoplay;
        autoplay = on;
        if (resume_save_opts(opts_word()) == 0) {
          if (on && playing && play_ctx == PLAY_CTX_USER) { resume_due = 1; resume_t0 = R_US; }
          status(on ? "Autoplay: on (My Playlist resumes at start)" : "Autoplay: off");
        } else { autoplay = was; status("Autoplay: can't save on SD2"); }
        draw_view();
        return;
      } else if (setup_sel == 3) {
        const ui_skin_t *sk = skin_current();
        int n = sk->theme_count ? sk->theme_count() : 0;
        if (n <= 0) return;
        theme_cur = (theme_cur + (e->key == K_LEFT ? n - 1 : 1)) % n;
        sk->theme_set(theme_cur);
        theme_due = 1;
        theme_t0 = R_US;
        status(sk->theme_name(theme_cur));
        draw_view();
        return;
      } else if (e->key == K_ENTER || e->key == K_KPENTER) {
        int idx = setup_sel - SETUP_FIXED;
        if (idx < setup_nsf2) {
          load_sf2_bank_ui(setup_sf2_list[idx]);
          return;
        }
        idx -= setup_nsf2;
        if (idx < setup_nrom) {
          load_opl4_rom_ui(setup_rom_list[idx]);
          return;
        }
      }
    }
    return;
  }
  {
    skin_event_t se;
    se.type = SKIN_EV_KEY;
    se.key = e->key;
    se.x = se.y = se.buttons = se.wheel = 0;
    if (skin_current()->event && skin_current()->event(&se)) {
      if (skin_current()->vis_get) { vis_due = 1; vis_t0 = R_US; }
      update_view();
      return;
    }
  }
  /* My Playlist */
  if (e->key == K_L || e->key == K_F3) {
    if (e->repeat) return;
    pl_toggle_view();
    update_list_view();
    return;
  }
  if (e->key == K_INS || e->key == K_Q) {
    if (e->repeat) return;
    pl_add_selected();
    update_list_view();
    return;
  }
  if (e->key == K_S && br.user) {
    if (e->repeat) return;
    if (userpl_dirty()) pl_save_now(); else status("no changes to save");
    update_list_view();
    return;
  }
  if (e->key == K_DEL || e->key == K_X) {
    if (e->repeat) return;
    if (!br.user) status("L: open My Playlist to edit it");
    else if (e->shift) pl_clear();
    else pl_remove_selected();
    update_list_view();
    return;
  }
  if (e->shift && br.user &&
      (e->key == K_UP || e->key == K_DOWN || e->key == K_HOME || e->key == K_END)) {
    if (e->key == K_UP) pl_move(-1);
    else if (e->key == K_DOWN) pl_move(1);
    else if (e->key == K_HOME) while (br.sel > 0) pl_move(-1);
    else while (br.sel + 1 < br.nent) pl_move(1);
    update_list_view();
    return;
  }
  switch (e->key) {
    case K_UP: if (br.sel > 0) br.sel--; nav = 1; break;
    case K_DOWN: if (br.sel + 1 < br.nent) br.sel++; nav = 1; break;
    case K_LEFT:
    case K_PGUP: br.sel -= ROWS; if (br.sel < 0) br.sel = 0; nav = 1; break;
    case K_RIGHT:
    case K_PGDN: br.sel += ROWS; if (br.sel >= br.nent) br.sel = br.nent ? br.nent - 1 : 0; nav = 1; break;
    case K_HOME: br.sel = 0; nav = 1; break;
    case K_END: br.sel = br.nent ? br.nent - 1 : 0; nav = 1; break;
    case K_SPACE: {
      int p = fmt_pause(-1);
      status(p ? "paused" : "playing");
      update_view();
      return;
    }
    case K_MINUS: case K_EQUAL: {
      int v = volume_setting + (e->key == K_EQUAL ? 4 : -4);
      if (v < 0) v = 0;
      if (v > 64) v = 64;
      volume_setting = v;
      vol_saved = 1;
      theme_due = 1;
      theme_t0 = R_US;
      fmt_set_volume(v);
      char b[20], *q = str_cpy(b, "volume ");
      u2s(q, (uint32_t) v, 0);
      status(b);
      update_view();
      return;
    }
    case K_LBRACKET: case K_RBRACKET: case K_COMMA: case K_PERIOD: {
      int delta = (e->key == K_RBRACKET || e->key == K_PERIOD) ? 1 : -1;
      int cur1 = 0, tot = 0;
      if (playing && fmt_subsong(delta, &cur1, &tot)) {
        const char *t = fmt_title();
        if (t && t[0]) str_ncpy(np_title, t, sizeof(np_title));
        refresh_playing_status();
        draw_view();
      }
      return;
    }
    case K_M:
      set_hw_mixer_ui(!audio_hw_mixer_enabled());
      return;
    case K_F12: core_reset();
    case K_ENTER: case K_KPENTER:
      /* There is no dedicated "next track" key: pressing Enter again on the
         entry that is already playing advances to the next playable file.  On
         any other entry Enter plays that entry. */
      if (playing && cur_path[0]) {
        char sel[FS_PATH_MAX + FS_NAME_MAX + 2];
        if (browser_selected_path(&br, sel, sizeof(sel)) == 0 && str_eq(sel, cur_path)) {
          if (restart_armed) {
            /* the selector was moved away and back onto this track: Enter
               starts it over instead of skipping it */
            restart_armed = 0;
            if (!play_selected()) status("can't play");
            return;
          }
          int r = next_track();
          if (r < 0) status("stopped");
          else if (!r) status("end of list");
          draw_view();
          return;
        }
      }
      if (!play_selected()) {
        draw_view();
      }
      return;
    case K_ESC:
      if (playing) { fmt_stop(); playing = 0; playing_sd1 = 0; np_on = 0; status("stopped"); draw_view(); }
      return;
    case K_BKSP: {
      if (br.user) { pl_leave_view(); update_list_view(); return; }
      int n = browser_up(&br, keep, playing ? idle_service : NULL);
      if (n < 0) status(n == -3 ? "SD2: too many files (RAM)" : "SD2: can't open the directory");
      else if (n > 0) update_list_view();
      return;
    }
    default: return;
  }
  if (br.sel < br.top) br.top = br.sel;
  if (br.sel >= br.top + ROWS) br.top = br.sel - ROWS + 1;
  if (nav) {
    /* Moving the selector onto the playing entry arms "Enter = restart"; any
       other position disarms it. */
    char sel[FS_PATH_MAX + FS_NAME_MAX + 2];
    restart_armed = playing && cur_path[0] &&
                    browser_selected_path(&br, sel, sizeof(sel)) == 0 &&
                    str_eq(sel, cur_path);
    nav_t = R_US;
    update_list_view();
  } else draw_view();
}

/* The session log is opt-in at boot: hold L while the core starts. */
static void detect_log_key(void) {
#ifdef HOST
  log_enabled = 0;              /* the host build has no clock to wait on */
  return;
#endif
  uint32_t t0 = R_US;
  int seen = 0;
  while ((uint32_t) (R_US - t0) < 700000u) {
    uint32_t k0 = R_KBD0, k1 = R_KBD1;
    uint8_t keys[6] = { (uint8_t) (k0 >> 8), (uint8_t) (k0 >> 16), (uint8_t) (k0 >> 24),
                        (uint8_t) k1, (uint8_t) (k1 >> 8), (uint8_t) (k1 >> 16) };
    for (int i = 0; i < 6; i++) if (keys[i] == K_L) seen = 1;
    if (seen) break;
  }
  log_enabled = seen;
}

// Autoplay at the start of the core: My Playlist from the track where it stopped, with the
// visualization it had. Esc held at the start skips it (a track that hangs the core can't lock
// you out), Esc during the load cancels it.
static void autoplay_boot(void) {
  resume_t rs = boot_rs;
  if (!boot_have || !autoplay || esc_down()) return;
  if (!pl_load() || userpl_count() == 0) return;
  const fs_entry_t *pe = userpl_entries();
  int n = userpl_count(), start = 0;
  uint32_t idx = rs.idx, th = rs.track_hash, vis = rs.vis;
  if (rs.pl_hash && rs.pl_hash == resume_hash(userpl_file())) {
    /* the index, unless the list was edited since: then the track by its path */
    if (idx < (uint32_t) n && resume_hash(pe[idx].path) == th) start = (int) idx;
    else {
      start = idx < (uint32_t) n ? (int) idx : n - 1;
      for (int i = 0; i < n; i++) if (resume_hash(pe[i].path) == th) { start = i; break; }
    }
  }
  pl_show_view();
  play_ctx = PLAY_CTX_USER;
  pl_cur = start - 1;
  int r = next_track();
  if (r > 0) {
    if (vis && skin_current()->vis_set) skin_current()->vis_set(vis);
  } else {
    play_ctx = PLAY_CTX_DIR;
    status(r < 0 ? "autoplay cancelled" : "autoplay: nothing to play");
  }
  draw_view();
}

void player_run(void) {
  spi_div(2);
  spi_cs(0xF);
  gfx_init();
  if (skin_current()->init) skin_current()->init();
  browser_init(&br);
  fs_mount();
  detect_log_key();
  list();
  /* the stored state before the first paint: the color theme must not flash */
  boot_have = !sd2_err && resume_get(&boot_rs);
  if (boot_have) {
    autoplay = (boot_rs.opts & RESUME_OPT_AUTOPLAY) != 0;
    int t = (int) ((boot_rs.opts & RESUME_OPT_THEME_MASK) >> RESUME_OPT_THEME_SHIFT);
    const ui_skin_t *sk = skin_current();
    if (sk->theme_count && t < sk->theme_count()) { theme_cur = t; sk->theme_set(t); }
  }
  draw_view();
  fmt_init();
  {
    char saved_sf2[192], saved_rom[192];
    int saved_msf2 = -1, saved_hwmix = -1;
    if (settings_load_banks(saved_sf2, sizeof(saved_sf2), saved_rom, sizeof(saved_rom), &saved_msf2, &saved_hwmix) == 0) {
      if (saved_sf2[0]) sf2_set_saved_path(saved_sf2);
      if (saved_rom[0]) vgm_fpga_set_opl4_rom_path(saved_rom);
      if (saved_msf2 >= 0) midi_fpga_set_synth_mode(saved_msf2);
      if (saved_hwmix >= 0) audio_set_hw_mixer(saved_hwmix);
    }
  }
  uint32_t sw_all = R_SW;
  int raw = (int) (sw_all & 0xFF);
  if (raw < 16) { osd_raw = raw; volume_setting = osd_vol[raw]; }
  if (boot_have && (boot_rs.opts & RESUME_OPT_VOL_SET)) {
    int sv = (int) ((boot_rs.opts & RESUME_OPT_VOL_MASK) >> RESUME_OPT_VOL_SHIFT);
    if (sv >= 0 && sv <= 64) { volume_setting = sv; vol_saved = 1; }
  }
  int raw_m = (int) ((sw_all >> 8) & 0xFF);
  if (raw_m <= 1) { osd_midi_raw = raw_m; if (raw_m == 1) midi_fpga_set_synth_mode(1); }
  int raw_x = (int) ((sw_all >> 16) & 0xFF);
  if (raw_x <= 1) { osd_mixer_raw = raw_x; if (raw_x == 1) audio_set_hw_mixer(0); }
  const char *ver = fmt_engine_version();
  if (!sd2_err) {
    if (ver && ver[0] && strcmp(ver, "0.0.0")) {
      char b[64], *q = str_cpy(b, fmt_engine_name());
      *q++ = ' ';
      q = str_cpy(q, ver);
      int ar = audio_rate_test();
      q = str_cpy(q, "  AUD ");
      if (ar > 0) u2s(q, (uint32_t) ar, 0); else str_cpy(q, "?");
      status(b);
    } else status("FPGA: not ready");
  }
  draw_view();
#ifdef HOST
  // a demo of the now-playing panel for the host screenshot (never in the firmware)
  np_on = 1;
  str_cpy(np_fmt, "mod");
  str_cpy(np_title, "BrillSmurf");
  np_start = R_US - 84000000u;
  np_cur = 40; np_total = 100; np_pos_sec = 0;
  draw_view();
  update_view();          // the live 200 ms refresh must keep the list
  return;
#endif
  autoplay_boot();
  uint32_t list_t = 0;
  for (;;) {
    // F12 is a recovery key. Check the raw keyboard report too, so a short press is not lost
    // while an audio engine is busy filling the FIFO.
    {
      uint32_t k0 = R_KBD0, k1 = R_KBD1;
      uint8_t keys[6] = { (uint8_t) (k0 >> 8), (uint8_t) (k0 >> 16), (uint8_t) (k0 >> 24),
                          (uint8_t) k1, (uint8_t) (k1 >> 8), (uint8_t) (k1 >> 16) };
      for (int i = 0; i < 6; i++) if (keys[i] == K_F12) core_reset();
    }
    fmt_service();
    if (playing && fmt_volume() != volume_setting) fmt_set_volume(volume_setting);
    uint32_t sw_now = R_SW;
    raw = (int) (sw_now & 0xFF);
    if (raw != osd_raw && raw < 16) {
      osd_raw = raw;
      volume_setting = osd_vol[raw];
      if (playing) fmt_set_volume(volume_setting);
    }
    int raw_m_now = (int) ((sw_now >> 8) & 0xFF);
    if (raw_m_now != osd_midi_raw && raw_m_now <= 1) {
      osd_midi_raw = raw_m_now;
      if (raw_m_now == 1 && !sf2_has_path()) {
        setup_scan_banks();
        if (setup_nsf2 > 0) sf2_set_saved_path(setup_sf2_list[0]);
      }
      midi_fpga_set_synth_mode(raw_m_now == 1);
      save_banks_cfg();
      status(raw_m_now ? (sf2_has_path() ? "MIDI: SF2 Bank (HW Mixer)" : "MIDI: SF2 (select .sf2 via F2)") : "MIDI: SAM2695");
      draw_view();
    }
    int raw_x_now = (int) ((sw_now >> 16) & 0xFF);
    if (raw_x_now != osd_mixer_raw && raw_x_now <= 1) {
      osd_mixer_raw = raw_x_now;
      set_hw_mixer_ui(raw_x_now == 0);
    }
    if ((uint32_t) (R_US - mix_t0) >= 1000000u) {
      uint32_t dt = (uint32_t) (R_US - mix_t0);
      mix_t0 = R_US;
      uint32_t wr = audio_written() - mix_w0;
      mix_w0 = audio_written();
      /* samples per second over the REAL window: the check fires at >=1 s, and after an
       * underrun the FIFO is refilled in one burst, which otherwise showed 51k */
      if (!dt) dt = 1;
      wr = (uint32_t) ((uint64_t) wr * 1000000u / dt);
      if (log_enabled && plog_is_open()) {
        plog_num((uint32_t) ((R_US - np_start) / 1000000u));
        plog_str("s ");
        { const char *d = it_fpga_debug(); if (!d || !d[0]) d = fpga_xm_debug(); if (d && d[0]) { plog_str(d); plog_str(" "); } }
        plog_str("mix="); plog_num(wr);
        plog_str(" u=");   plog_num(audio_under());
        plog_str(" pos="); plog_num(np_cur);
        plog_str("\r\n");
        plog_flush();
      }
      char b[40], *q = str_cpy(b, "MIX ");
      q = u2s(q, wr, 0);
      q = str_cpy(q, " U");
      u2s(q, audio_under(), 0);
      str_ncpy(mix_msg, b, sizeof(mix_msg));
    }
    // Keep analyzers & player panel running smoothly; give heavy SW codecs/mixers ample headroom
    uint32_t panel_us = ogg_fpga_active() ? 60000u :
                        (mp3_active() || fur_fpga_active() || ay_emul_active() || con_active() || fpga_tracker_mixer_kind() == 1) ? 50000u : 33000u;
    if (np_on && (uint32_t) (R_US - np_us) >= panel_us) {
      if ((fur_fpga_active() || ay_emul_active() || con_active() || mp3_active() || flac_fpga_active() || ogg_fpga_active() || fpga_tracker_mixer_kind() == 1)
          && audio_free() >= 1536) {
        int max_p = (fur_fpga_active() || ay_emul_active() || con_active()) ? 2 : 4;
        for (int p = 0; p < max_p && audio_free() >= 1536; p++) fmt_service();
      }
      np_us = R_US;
      uint32_t c, t;
      int r = fmt_position(&c, &t);
      if (r) { np_cur = c; np_total = t; np_pos_sec = (r == 2); }
      update_view();
    } else if (!np_on && !setup_open && !help_open && !net_open && br.nent && (uint32_t) (R_US - list_t) >= 50000u) {
      // Keep the long selected name moving while the player is idle.
      list_t = R_US;
      update_list_view();
    }
    if (playing && !fmt_active()) {
      int ended = fmt_finished();
      int stop_after_playlist = play_ctx == PLAY_CTX_PLAYLIST && !br.playlist;
      playing = 0;
      int nx = (ended && !stop_after_playlist) ? next_track() : 0;
      if (nx > 0) {
        // play_selected() started the next file and drew the new state
      } else {
        playing_sd1 = 0;
        np_on = 0;
        status(nx < 0 ? "stopped" :
               ended ? (play_ctx != PLAY_CTX_DIR ? "end of playlist" : "end of list") : "stopped");
        draw_view();
      }
    }
    // My Playlist: write the .m3u once the keys have been quiet for 5 s (a failed save waits for
    // the next edit or S)
    if (userpl_dirty() && !pl_save_failed && (uint32_t) (R_US - pl_edit_t) >= 5000000u) {
      pl_save_now();
      update_list_view();
    }
    if (!autoplay_on()) resume_due = vis_due = 0;
    if (resume_due && (uint32_t) (R_US - resume_t0) >= 5000000u) {
      resume_due = 0;
      if (playing && play_ctx == PLAY_CTX_USER && pl_cur >= 0 && pl_cur < userpl_count())
        resume_save_pos(userpl_file(), (uint32_t) pl_cur, cur_path);
    }
    if (theme_due && (uint32_t) (R_US - theme_t0) >= 2000000u) {
      theme_due = 0;
      if (resume_save_opts(opts_word()) != 0) status("Theme: can't save on SD2");
    }
    if (vis_due && (uint32_t) (R_US - vis_t0) >= 3000000u) {
      vis_due = 0;
      resume_save_vis(skin_current()->vis_get());
    }
    key_ev_t e;
    if (key_next(&e)) key(&e);
  }
}
