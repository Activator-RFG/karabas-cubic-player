// Ogg Vorbis audio format module (.ogg)
#include <string.h>
#include "../fmt.h"
#include "../ogg_fpga.h"

static int detect(const uint8_t *p, uint32_t n) {
  return p && n >= 4 && memcmp(p, "OggS", 4) == 0;
}

static int play(const play_src_t *src, uint32_t size, play_progress_t progress) {
  return ogg_fpga_start(src, size, progress);
}

static const char *error(void) { return ogg_fpga_error(); }

const fmt_module_t fmt_ogg = { "ogg", "ogg", detect, play, error };
