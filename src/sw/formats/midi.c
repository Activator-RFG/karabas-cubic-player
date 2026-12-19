// General MIDI (.mid, .midi, .rmi, .mus, .xmi) format modules via SAM2695 / SF2 HW_MIXER
#include <stddef.h>
#include <string.h>
#include "../fmt.h"
#include "../midi_fpga.h"

static int detect_mid(const uint8_t *p, uint32_t n) {
  return p && n >= 14 && memcmp(p, "MThd", 4) == 0;
}
static int detect_rmi(const uint8_t *p, uint32_t n) {
  return p && n >= 12 && memcmp(p, "RIFF", 4) == 0 && memcmp(p + 8, "RMID", 4) == 0;
}
static int detect_mus(const uint8_t *p, uint32_t n) {
  return p && n >= 16 && memcmp(p, "MUS\x1a", 4) == 0;
}
static int detect_xmi(const uint8_t *p, uint32_t n) {
  return p && n >= 12 &&
         (memcmp(p, "FORM", 4) == 0 || memcmp(p, "CAT ", 4) == 0) &&
         (memcmp(p + 8, "XDIR", 4) == 0 || memcmp(p + 8, "XMID", 4) == 0);
}
static int play(const play_src_t *src, uint32_t size, play_progress_t progress) {
  return midi_fpga_start(src, size, progress);
}
static const char *error(void) { return midi_fpga_error(); }

const fmt_module_t fmt_mid  = { "mid", "mid",  detect_mid, play, error };
const fmt_module_t fmt_midi = { "mid", "midi", detect_mid, play, error };
const fmt_module_t fmt_rmi  = { "rmi", "rmi",  detect_rmi, play, error };
const fmt_module_t fmt_mus  = { "mus", "mus",  detect_mus, play, error };
const fmt_module_t fmt_xmi  = { "xmi", "xmi",  detect_xmi, play, error };
