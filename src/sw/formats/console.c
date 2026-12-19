// Format modules for Stage 5-7 Console & Computer Chiptunes:
//   .gym, .kss, .nsf, .nsfe, .sap, .gbs, .hes, .spc, .s98, .ahx, .hvl, .mdx, .sndh
#include <string.h>
#include "../fmt.h"
#include "../con_fpga.h"

static int det_gym(const uint8_t *h, uint32_t n)  { return n >= 4 && memcmp(h, "GYMX", 4) == 0; }
static int det_kss(const uint8_t *h, uint32_t n)  { return n >= 4 && (memcmp(h, "KSCC", 4) == 0 || memcmp(h, "KSSX", 4) == 0); }
static int det_nsf(const uint8_t *h, uint32_t n)  { return n >= 5 && memcmp(h, "NESM\x1a", 5) == 0; }
static int det_nsfe(const uint8_t *h, uint32_t n) { return n >= 4 && memcmp(h, "NSFE", 4) == 0; }
static int det_sap(const uint8_t *h, uint32_t n)  { return n >= 4 && memcmp(h, "SAP", 3) == 0 && (h[3] == '\r' || h[3] == '\n'); }
static int det_gbs(const uint8_t *h, uint32_t n)  { return n >= 4 && memcmp(h, "GBS", 3) == 0 && h[3] == 1; }
static int det_hes(const uint8_t *h, uint32_t n)  { return n >= 4 && memcmp(h, "HESM", 4) == 0; }
static int det_spc(const uint8_t *h, uint32_t n)  { return n >= 27 && memcmp(h, "SNES-SPC700 Sound File Data", 27) == 0; }
static int det_s98(const uint8_t *h, uint32_t n)  { return n >= 4 && memcmp(h, "S98", 3) == 0 && (h[3] == '1' || h[3] == '2' || h[3] == '3'); }
static int det_ahx(const uint8_t *h, uint32_t n)  { return n >= 4 && memcmp(h, "THX", 3) == 0 && h[3] < 3u; }
static int det_hvl(const uint8_t *h, uint32_t n)  { return n >= 4 && memcmp(h, "HVL", 3) == 0 && (h[3] == 0 || h[3] == 1); }
static int det_mdx(const uint8_t *h, uint32_t n) {
  uint32_t lim = n < 256 ? n : 256;
  if (lim < 6) return 0;
  for (uint32_t i = 0; i + 3 < lim; i++) {
    if (h[i] == 0x0Du && h[i + 1] == 0x0Au && h[i + 2] == 0x1Au) {
      for (uint32_t j = i + 3; j < lim && j < i + 68; j++)
        if (h[j] == 0) return 1;
      return 0;
    }
  }
  return 0;
}
static int det_sndh(const uint8_t *h, uint32_t n) {
  if (n >= 16 && memcmp(h + 12, "SNDH", 4) == 0) return 1;
  if (n >= 12 && (memcmp(h, "ICE!", 4) == 0 || memcmp(h, "Ice!", 4) == 0)) return 1;
  return 0;
}
static int det_fc(const uint8_t *h, uint32_t n) {
  return n >= 4 && (memcmp(h, "SMOD", 4) == 0 || memcmp(h, "FC14", 4) == 0);
}
static int det_bp(const uint8_t *h, uint32_t n) {
  return n >= 30 && (memcmp(h + 26, "V.2", 3) == 0 || memcmp(h + 26, "V.3", 3) == 0 || memcmp(h + 26, "BPSM", 4) == 0);
}
static int det_tfmx(const uint8_t *h, uint32_t n) {
  return n >= 10 && (memcmp(h, "TFMX-SONG", 9) == 0 || memcmp(h, "TFMX_SONG", 9) == 0 ||
                     memcmp(h, "TFMX ", 5) == 0 || memcmp(h, "tfmxsong", 8) == 0 ||
                     memcmp(h, "TFHD", 4) == 0 || memcmp(h, "TFMXPAK", 7) == 0 || memcmp(h, "TFMX-MOD", 8) == 0);
}
static int det_sc68(const uint8_t *h, uint32_t n) {
  return n >= 16 && memcmp(h, "SC68 Music-file ", 16) == 0;
}
static int det_daw(const uint8_t *h, uint32_t n) {
  return n >= 14 && memcmp(h, "NextDAW ", 8) == 0 && memcmp(h + 10, "PATC", 4) == 0;
}

static int play_gym(const play_src_t *s, uint32_t sz, play_progress_t p)  { return con_start(CON_GYM, s, sz, p); }
static int play_kss(const play_src_t *s, uint32_t sz, play_progress_t p)  { return con_start(CON_KSS, s, sz, p); }
static int play_nsf(const play_src_t *s, uint32_t sz, play_progress_t p)  { return con_start(CON_NSF, s, sz, p); }
static int play_sap(const play_src_t *s, uint32_t sz, play_progress_t p)  { return con_start(CON_SAP, s, sz, p); }
static int play_gbs(const play_src_t *s, uint32_t sz, play_progress_t p)  { return con_start(CON_GBS, s, sz, p); }
static int play_hes(const play_src_t *s, uint32_t sz, play_progress_t p)  { return con_start(CON_HES, s, sz, p); }
static int play_spc(const play_src_t *s, uint32_t sz, play_progress_t p)  { return con_start(CON_SPC, s, sz, p); }
static int play_s98(const play_src_t *s, uint32_t sz, play_progress_t p)  { return con_start(CON_S98, s, sz, p); }
static int play_ahx(const play_src_t *s, uint32_t sz, play_progress_t p)  { return con_start(CON_AHX, s, sz, p); }
static int play_mdx(const play_src_t *s, uint32_t sz, play_progress_t p)  { return con_start(CON_MDX, s, sz, p); }
static int play_sndh(const play_src_t *s, uint32_t sz, play_progress_t p) { return con_start(CON_SNDH, s, sz, p); }
static int play_fc(const play_src_t *s, uint32_t sz, play_progress_t p)   { return con_start(CON_FC, s, sz, p); }
static int play_bp(const play_src_t *s, uint32_t sz, play_progress_t p)   { return con_start(CON_BP, s, sz, p); }
static int play_tfmx(const play_src_t *s, uint32_t sz, play_progress_t p) { return con_start(CON_TFMX, s, sz, p); }
static int play_sc68(const play_src_t *s, uint32_t sz, play_progress_t p) { return con_start(CON_SC68, s, sz, p); }
static int play_daw(const play_src_t *s, uint32_t sz, play_progress_t p)  { return con_start(CON_DAW, s, sz, p); }

const fmt_module_t fmt_gym  = { "Sega Genesis GYM",   "gym",  det_gym,  play_gym,  con_error };
const fmt_module_t fmt_kss  = { "MSX / SMS KSS",      "kss",  det_kss,  play_kss,  con_error };
const fmt_module_t fmt_nsf  = { "Nintendo NES NSF",   "nsf",  det_nsf,  play_nsf,  con_error };
const fmt_module_t fmt_nsfe = { "Nintendo NES NSFE",  "nsfe", det_nsfe, play_nsf,  con_error };
const fmt_module_t fmt_sap  = { "Atari 8-bit SAP",    "sap",  det_sap,  play_sap,  con_error };
const fmt_module_t fmt_gbs  = { "Game Boy GBS",       "gbs",  det_gbs,  play_gbs,  con_error };
const fmt_module_t fmt_hes  = { "PC Engine HES",      "hes",  det_hes,  play_hes,  con_error };
const fmt_module_t fmt_spc  = { "Super Nintendo SPC", "spc",  det_spc,  play_spc,  con_error };
const fmt_module_t fmt_s98  = { "PC-88/98 S98 Log",   "s98",  det_s98,  play_s98,  con_error };
const fmt_module_t fmt_ahx  = { "Amiga AHX Synth",    "ahx",  det_ahx,  play_ahx,  con_error };
const fmt_module_t fmt_hvl  = { "HivelyTracker HVL",  "hvl",  det_hvl,  play_ahx,  con_error };
const fmt_module_t fmt_mdx  = { "Sharp X68000 MDX",   "mdx",  det_mdx,  play_mdx,  con_error };
const fmt_module_t fmt_sndh = { "Atari ST SNDH",      "sndh", det_sndh, play_sndh, con_error };
const fmt_module_t fmt_fc   = { "Future Composer",    "fc",   det_fc,   play_fc,   con_error };
const fmt_module_t fmt_fc13 = { "Future Composer 1.3","fc13", det_fc,   play_fc,   con_error };
const fmt_module_t fmt_fc14 = { "Future Composer 1.4","fc14", det_fc,   play_fc,   con_error };
const fmt_module_t fmt_smod = { "Future Composer 1.3","smod", det_fc,   play_fc,   con_error };
const fmt_module_t fmt_bp   = { "SoundMon 2.0",       "bp",   det_bp,   play_bp,   con_error };
const fmt_module_t fmt_bp3  = { "SoundMon 2.2",       "bp3",  det_bp,   play_bp,   con_error };
const fmt_module_t fmt_tfmx = { "Amiga TFMX",         "tfmx", det_tfmx, play_tfmx, con_error };
const fmt_module_t fmt_mdat = { "Amiga TFMX MDAT",    "mdat", det_tfmx, play_tfmx, con_error };
const fmt_module_t fmt_sc68 = { "Atari ST SC68",      "sc68", det_sc68, play_sc68, con_error };
const fmt_module_t fmt_daw  = { "ZX Next NextDAW",    "daw",  det_daw,  play_daw,  con_error };
