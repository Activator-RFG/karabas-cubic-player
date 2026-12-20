// The write guard of SD2 (diskio.c): writes pass only inside an open window of sector ranges.
// Used by fs_save_file() only.
#pragma once
#include "ff.h"

#define DISK_GUARD_RANGES 4

// Allow writes to the sectors [lo[i], hi[i]) and turn the card's CRC check on.
// 0 ok, -1 no card, -2 bad ranges, -3 the card refused CRC mode, -4 a write failed before
// (the guard stays shut until a reset).
int disk_guard_open(const LBA_t *lo, const LBA_t *hi, int n);
void disk_guard_close(void);
int disk_guard_fault(void);     // 1 after a failed or refused write
