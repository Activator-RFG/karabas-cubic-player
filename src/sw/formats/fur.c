// Furnace (.fur) multi-chip tracker format wrapper.
#include <string.h>
#include <stdint.h>
#include "../fmt.h"
#include "../fur_fpga.h"

static int detect_fur(const uint8_t *p, uint32_t n) {
  if (!p || n < 16u) return 0;
  // Uncompressed Furnace module magic
  if (memcmp(p, "-Furnace module-", 16) == 0) return 1;
  // Zlib-compressed .fur (verified against "-Furnace module-" after inflate in fur_fpga_start)
  if ((p[0] & 0x0Fu) == 8u && (p[0] >> 4) <= 7u && !(p[1] & 0x20u)) {
    uint16_t hdr = (uint16_t)(((uint16_t)p[0] << 8) | p[1]);
    if ((hdr % 31u) == 0) return 1;
  }
  return 0;
}

static int play_fur(const play_src_t *src, uint32_t size, play_progress_t progress) {
  return fur_fpga_start(src, size, progress);
}

static const char *err_fur(void) {
  return fur_fpga_error();
}

static int detect_dmf(const uint8_t *p, uint32_t n) {
  if (!p || n < 16u) return 0;
  if (memcmp(p, ".DelekDefleMask.", 16) == 0) return 1;
  // Zlib-compressed .dmf (verified against ".DelekDefleMask." after inflate)
  if ((p[0] & 0x0Fu) == 8u && (p[0] >> 4) <= 7u && !(p[1] & 0x20u)) {
    uint16_t hdr = (uint16_t)(((uint16_t)p[0] << 8) | p[1]);
    if ((hdr % 31u) == 0) return 1;
  }
  return 0;
}

const fmt_module_t fmt_fur = { "fur", "fur", detect_fur, play_fur, err_fur };
const fmt_module_t fmt_dmf = { "dmf", "dmf", detect_dmf, play_fur, err_fur };
