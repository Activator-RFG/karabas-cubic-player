// Atari ST / Amstrad CPC / ZX Spectrum YM2149 (.ym) format module
#include <string.h>
#include "../fmt.h"
#include "../ym_fpga.h"

static int detect(const uint8_t *p, uint32_t n) {
  if (!p || n < 18) return 0;
  if (memcmp(p, "YM2!", 4) == 0 || memcmp(p, "YM3!", 4) == 0 || memcmp(p, "YM3b", 4) == 0 ||
      memcmp(p, "YM4!", 4) == 0 || memcmp(p, "YM5!", 4) == 0 || memcmp(p, "YM6!", 4) == 0)
    return 1;
  // LHA-compressed YM archive (-lh0-, -lh4-, -lh5-, -lh6-)
  if (n >= 24 && p[2] == '-' && p[3] == 'l' && p[4] == 'h' && p[6] == '-') return 1;
  return 0;
}

static int play(const play_src_t *src, uint32_t size, play_progress_t progress) {
  return ym_fpga_start(src, size, progress);
}

static const char *error(void) { return ym_fpga_error(); }

const fmt_module_t fmt_ym = { "ym", "ym", detect, play, error };
