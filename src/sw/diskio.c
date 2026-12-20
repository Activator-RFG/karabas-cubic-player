// FatFs disk I/O of the player: the SD2 card (the FPGA slot) on the core's SPI master (sw/sd.c).
// The card is the second microSD of the board, the one wired to the FPGA — the same one the TS-Conf
// core reads on its own. SD1 belongs to the RP2040; a core cannot see it.
#include <stdint.h>
#include <string.h>
#include "ff.h"
#include "diskio.h"
#include "sd.h"
#include "diskio_guard.h"

static int sd2_ok = 0;

/* ---- the write guard ----
 * SD2 was read-only after a corruption incident (the SPI block-write path was not trusted), so a
 * write passes only when ALL of these hold:
 *  - a save is in progress: fs_save_file() opened a window (disk_guard_open) and closes it after;
 *  - every sector lies inside the FAT / root directory / data areas of the mounted FAT volume
 *    (the MBR, the boot sectors, FSInfo and anything past the volume are refused);
 *  - no write has failed since power on: one failure latches the guard shut until a reset;
 *  - the card took the block with its CRC check on and reported no error (sd_write), and the
 *    block read back from the card is byte for byte the one sent (up to 3 attempts). */
static int guard_open;
static int guard_fault;
static int guard_n;
static LBA_t guard_lo[DISK_GUARD_RANGES], guard_hi[DISK_GUARD_RANGES];   // [lo, hi)
static uint8_t verify_buf[512];

int disk_guard_open(const LBA_t *lo, const LBA_t *hi, int n) {
  if (guard_fault) return -4;
  if (!sd2_ok) return -1;
  if (n <= 0 || n > DISK_GUARD_RANGES) return -2;
  for (int i = 0; i < n; i++) {
    if (hi[i] <= lo[i]) return -2;
    guard_lo[i] = lo[i];
    guard_hi[i] = hi[i];
  }
  if (sd_crc_mode(1) != 0) { guard_fault = 1; return -3; }
  guard_n = n;
  guard_open = 1;
  return 0;
}

void disk_guard_close(void) {
  if (guard_open) sd_crc_mode(0);
  guard_open = 0;
  guard_n = 0;
}

int disk_guard_fault(void) { return guard_fault; }

static int in_window(LBA_t sector, UINT count) {
  for (int i = 0; i < guard_n; i++)
    if (sector >= guard_lo[i] && sector < guard_hi[i] && count <= guard_hi[i] - sector) return 1;
  return 0;
}

static int write_verified(const BYTE *buf, uint32_t lba) {
  for (int t = 0; t < 3; t++) {
    if (sd_write(lba, buf, 1) != 0) continue;
    if (sd_read(lba, verify_buf, 1) != 0) continue;
    if (memcmp(verify_buf, buf, 512) == 0) return 0;
  }
  return -1;
}

DSTATUS disk_status(BYTE pdrv) {
  if (pdrv != 0) return STA_NOINIT;
  return sd2_ok ? 0 : STA_NOINIT;
}

DSTATUS disk_initialize(BYTE pdrv) {
  if (pdrv != 0) return STA_NOINIT;
  if (!sd2_ok) sd2_ok = sd_init() == 0;
  return sd2_ok ? 0 : STA_NOINIT;
}

DRESULT disk_read(BYTE pdrv, BYTE *buff, LBA_t sector, UINT count) {
  if (pdrv != 0) return RES_PARERR;
#if FF_LBA64
  if (sector > 0xFFFFFFFFu) return RES_PARERR;   // the card is addressed by 32 bits here
#endif
  return sd2_ok && sd_read((uint32_t) sector, buff, count) == 0 ? RES_OK : RES_ERROR;
}

DRESULT disk_write(BYTE pdrv, const BYTE *buff, LBA_t sector, UINT count) {
  if (pdrv != 0) return RES_PARERR;
  if (!sd2_ok) return RES_NOTRDY;
  if (!guard_open || guard_fault) return RES_WRPRT;
#if FF_LBA64
  if (sector > 0xFFFFFFFFu) return RES_PARERR;
#endif
  if (!in_window(sector, count)) {
    guard_fault = 1;               // FatFs asked for a sector it must never write: stop for good
    return RES_WRPRT;
  }
  for (UINT i = 0; i < count; i++) {
    if (write_verified(buff + i * 512, (uint32_t) (sector + i)) != 0) {
      guard_fault = 1;
      return RES_ERROR;
    }
  }
  return RES_OK;
}

DRESULT disk_ioctl(BYTE pdrv, BYTE cmd, void *buff) {
  (void) pdrv;
  switch (cmd) {
    case CTRL_SYNC: return RES_OK;
    case GET_SECTOR_SIZE: *(WORD *) buff = 512; return RES_OK;
    case GET_BLOCK_SIZE: *(DWORD *) buff = 1; return RES_OK;
    case GET_SECTOR_COUNT: {
      uint32_t n = sd_sectors();
      if (!n) return RES_ERROR;
      *(LBA_t *) buff = n;
      return RES_OK;
    }
    default: return RES_PARERR;
  }
}
