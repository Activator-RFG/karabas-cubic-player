// The state kept over power off: where My Playlist stopped (the playlist, the track's index and a
// hash of its path), the visualization mode of the skin and the options (Autoplay). On SD2 in
// /CUBICPL.POS: two 512-byte slots rewritten in place by turns (fs_slot_write). The file is made
// once, when something is first stored; after that the FAT and the directory are never written,
// and a power cut can tear only the slot being written: the other one keeps the previous record.
#pragma once
#include <stdint.h>

#define RESUME_OPT_AUTOPLAY 1u
#define RESUME_OPT_THEME_SHIFT 4                       // bits 4-7: the color theme
#define RESUME_OPT_THEME_MASK  (15u << RESUME_OPT_THEME_SHIFT)
#define RESUME_OPT_VOL_SET     (1u << 8)               // bit 8: saved volume is valid
#define RESUME_OPT_VOL_SHIFT   9                       // bits 9-15: volume 0..64
#define RESUME_OPT_VOL_MASK    (0x7Fu << RESUME_OPT_VOL_SHIFT)

typedef struct {
  uint32_t pl_hash, idx, track_hash;   // the position (pl_hash 0: none)
  uint32_t vis;                        // ui_skin_t vis_get() (0: none)
  uint32_t opts;                       // RESUME_OPT_*
} resume_t;

uint32_t resume_hash(const char *s);           // CRC-32 of a path
int resume_get(resume_t *r);                   // the newest whole record: 1 found (else zeros)
// store a part (the rest is kept; nothing is written when the record would not change); 0 ok
int resume_save_pos(const char *pl_path, uint32_t idx, const char *track_path);
int resume_save_vis(uint32_t vis);
int resume_save_opts(uint32_t opts);
