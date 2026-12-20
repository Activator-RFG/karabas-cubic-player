// SD (SPI mode) on the SPI master of the core: rtl/spi/spi_master.v, CS bit SPI_CS_SD2.
// The init is at 399 kHz, the transfers at 12.5 MHz. Only the reads the file system needs.
#include <stdint.h>
#include "spi.h"
#include "sd.h"

#ifdef HOST
// the time of the host card model (host/sd_test.c): advanced by its spi_xfer()
extern uint32_t sd_test_us;
#define SD_US() sd_test_us
#else
#include "mmio.h"
#define SD_US() (R_US)
#endif

#define SD_CS spi_cs(0xF & ~(1 << SPI_CS_SD2))
#define SD_RELEASE() do { spi_cs(0xF); spi_xfer(0xFF); } while (0)
#define TRIES 3                  // read retries of one block before the clock steps down

static int hc = 0;               // block addressing (SDHC / SDXC)
static uint32_t nsec = 0;
static int sck_div = 2;          // 12.5 MHz; read_slower() steps it down to 9.4 -> 6.25 -> 3.75 MHz
static int last_init_rc = 0;
static int last_read_rc = 0;
static uint32_t init_diag = 0;   // (r8 << 16) | (r55 << 8) | r41
#define DIV_MAX 9                // 75 MHz / (2 * (9 + 1)) = 3.75 MHz

/* CRC16-CCITT (x^16 + x^12 + x^5 + 1, initial 0) of the 512-byte data blocks */
static uint16_t crc16_tab[256];
static void crc16_init(void) {
  for (int i = 0; i < 256; i++) {
    uint16_t c = (uint16_t) (i << 8);
    for (int b = 0; b < 8; b++) c = (c & 0x8000u) ? (uint16_t) ((c << 1) ^ 0x1021u) : (uint16_t) (c << 1);
    crc16_tab[i] = c;
  }
}
static uint16_t crc16(const uint8_t *d, int n) {
  uint16_t c = 0;
  for (int i = 0; i < n; i++) c = (uint16_t) ((c << 8) ^ crc16_tab[(c >> 8) ^ d[i]]);
  return c;
}

static uint8_t crc7(const uint8_t *d, int n) {
  uint8_t crc = 0;
  for (int i = 0; i < n; i++)
    for (int b = 7; b >= 0; b--) {
      crc <<= 1;
      if (((d[i] >> b) & 1) ^ ((crc >> 7) & 1)) crc ^= 0x09;
    }
  return (uint8_t) ((crc << 1) | 1);
}

// the next response byte: the card holds DO high until it answers
static uint8_t r1(void) {
  for (int i = 0; i < 16; i++) {
    uint8_t v = spi_xfer(0xFF);
    if (!(v & 0x80)) return v;
  }
  return 0xFF;
}

static uint8_t cmd(uint8_t c, uint32_t arg) {
  uint8_t b[6];
  b[0] = 0x40 | c;
  b[1] = arg >> 24; b[2] = arg >> 16; b[3] = arg >> 8; b[4] = arg;
  b[5] = crc7(b, 5);
  spi_xfer(0xFF);                // N_RC: at least 8 clocks before every command (SD spec 7.5)
  spi_send(b, 6);
  return r1();
}

// a data token, then 512 bytes and their CRC16: 0 good, 2 error token, 3 no token (100 ms), 4 CRC mismatch
static int block_read(uint8_t *buf) {
  uint32_t t0 = SD_US();
  for (;;) {
    uint8_t v = spi_xfer(0xFF);
    if (v == 0xFE) {
      spi_recv(buf, 512);
      uint16_t got = (uint16_t) ((uint16_t) spi_xfer(0xFF) << 8);
      got |= (uint16_t) spi_xfer(0xFF);
      return got == crc16(buf, 512) ? 0 : 4;
    }
    if (v != 0xFF) return 2;
    if (SD_US() - t0 > 100000u) return 3;
  }
}

int sd_is_hc(void) { return hc; }
uint32_t sd_sectors(void) { return nsec; }
int sd_last_init_rc(void) { return last_init_rc; }
int sd_last_read_rc(void) { return last_read_rc; }
int sd_sck_div(void) { return sck_div; }
uint32_t sd_init_diag(void) { return init_diag; }

// The start made tolerant after a report of 2026-12-07 (Lexar SDXC 64 GB, MBR, FAT32: the player
// listed nothing; the firmware's kg_sd.c of karabas-go-core-ft2 got the same change): CMD0 up to
// 10 times, each after more clocks with CS high (a card still sending a block of a previous core
// ends it); ACMD41 up to 2 s; a block that keeps failing is read at a lower clock.
static int sd_init_once(void) {
  hc = 0;
  nsec = 0;
  sck_div = 2;
  init_diag = 0;
  if (!crc16_tab[1]) crc16_init();
  spi_div(187);                   // ~200 kHz (safely inside 100..400 kHz SD init spec)
  spi_cs(0xF);
  spi_fill(0xFF, 16);

  uint8_t r = 0xFF;
  for (int i = 0; i < 10 && r != 0x01; i++) {
    if (i) spi_fill(0xFF, 64);    // CS high: clocks to finish what the card may still be sending
    SD_CS;
    r = cmd(0, 0);                // GO_IDLE_STATE, CRC 0x95
    SD_RELEASE();
  }
  if (r != 0x01) { init_diag = r; return 1; }

  SD_CS;
  uint8_t r8 = cmd(8, 0x1AA);     // SEND_IF_COND: v2 and the voltage
  uint8_t v2 = 0;
  if (r8 == 0x01) {
    uint8_t e[4];
    spi_recv(e, 4);
    v2 = (e[2] == 0x01 && e[3] == 0xAA);
  }
  SD_RELEASE();

  // ACMD41 until the card is out of idle (up to 2 s: a slow card is given the time of the spec)
  uint32_t t0 = SD_US();
  uint8_t r55 = 0xFF, r41 = 0xFF;
  int bad = 0;
  for (;;) {
    SD_CS;
    r55 = cmd(55, 0);
    SD_RELEASE();
    if (r55 <= 0x01) {
      SD_CS;
      r41 = cmd(41, v2 ? 0x40000000UL : 0);
      SD_RELEASE();
      if (r41 == 0x00) break;
      if (r41 > 0x01) {
        if (++bad > 20) { init_diag = ((uint32_t) r8 << 16) | ((uint32_t) r55 << 8) | r41; return 2; }
      }
    } else {
      r41 = 0xFF;
      if (++bad > 20) { init_diag = ((uint32_t) r8 << 16) | ((uint32_t) r55 << 8) | r41; return 2; }
    }
    if (SD_US() - t0 > 2000000u) { init_diag = ((uint32_t) r8 << 16) | ((uint32_t) r55 << 8) | r41; return 3; }
  }
  init_diag = ((uint32_t) r8 << 16) | ((uint32_t) r55 << 8) | r41;

  SD_CS;
  r = cmd(58, 0);                 // READ_OCR: CCS bit 30 = block addressing
  if (r == 0x00) {
    uint8_t o[4];
    spi_recv(o, 4);
    hc = (o[0] >> 6) & 1;
  }
  SD_RELEASE();
  if (r != 0x00) return 4;

  if (!hc) {
    SD_CS;
    r = cmd(16, 512);             // SET_BLOCKLEN for the byte addressed cards
    SD_RELEASE();
    if (r != 0x00) return 5;
  }

  spi_div(sck_div);               // 12.5 MHz
  spi_cs(0xF);
  spi_fill(0xFF, 2);
  return 0;
}

int sd_init(void) {
  int rc = sd_init_once();
  if (rc != 0) {
    uint32_t t0 = SD_US();
    while (SD_US() - t0 < 150000u) ;
    rc = sd_init_once();
  }
  last_init_rc = rc;
  return rc;
}

/* ---- writes (used only inside fs_save_file(), see diskio.c for the guards) ----
 * Every block is written alone (CMD24), with the card's CRC check on (CMD59) so a block damaged
 * on the wires is refused by the card instead of stored, at no more than 6.25 MHz, and the card
 * status (CMD13) is checked after it. The caller reads the block back and compares it. */
#define WR_DIV_MIN 5                 // 75 MHz / (2 * (5 + 1)) = 6.25 MHz
static int last_write_rc = 0;
int sd_last_write_rc(void) { return last_write_rc; }

// wait until the card releases DO (busy = 0x00); 0 ready, else stuck
static int wait_ready(uint32_t us) {
  uint32_t t0 = SD_US();
  while (spi_xfer(0xFF) != 0xFF) if (SD_US() - t0 > us) return 1;
  return 0;
}

int sd_crc_mode(int on) {
  spi_div(sck_div < WR_DIV_MIN ? WR_DIV_MIN : sck_div);
  SD_CS;
  int rc = wait_ready(500000u) ? 40 : (cmd(59, on ? 1u : 0u) == 0x00 ? 0 : 41);   // CRC_ON_OFF
  SD_RELEASE();
  spi_div(sck_div);
  return rc;
}

// start token, data, CRC16, data response, busy: 0 ok
static int block_write(const uint8_t *buf) {
  if (wait_ready(500000u)) return 20;                              /* card not ready */
  uint16_t crc = crc16(buf, 512);
  spi_xfer(0xFE);                                                  /* start token */
  spi_send((uint8_t *) buf, 512);
  spi_xfer((uint8_t) (crc >> 8));
  spi_xfer((uint8_t) crc);
  uint8_t r = 0xFF;
  for (int i = 0; i < 8 && r == 0xFF; i++) r = spi_xfer(0xFF);     /* data response token */
  if ((r & 0x1Fu) == 0x0B) return 23;                              /* CRC error: refused */
  if ((r & 0x1Fu) != 0x05) return 21;                              /* write error / garbage */
  if (wait_ready(1000000u)) return 22;                             /* stuck busy (spec: 250 ms) */
  return 0;
}

// SEND_STATUS (R2): both bytes 0 when the last write had no error (WP, ECC, CC, out of range)
static int write_status(void) {
  SD_CS;
  uint8_t a = cmd(13, 0);
  uint8_t b = spi_xfer(0xFF);
  SD_RELEASE();
  return (a == 0x00 && b == 0x00) ? 0 : 24;
}

int sd_write(uint32_t lba, const uint8_t *buf, uint32_t count) {
  if (nsec && (lba >= nsec || count > nsec - lba)) { last_write_rc = 31; return 31; }
  spi_div(sck_div < WR_DIV_MIN ? WR_DIV_MIN : sck_div);
  uint32_t addr = hc ? lba : lba * 512;
  int rc = 0;
  for (uint32_t b = 0; b < count && !rc; b++) {
    SD_CS;
    uint8_t r = cmd(24, addr + (hc ? b : b * 512));                /* WRITE_BLOCK */
    rc = r != 0x00 ? 30 : block_write(buf + b * 512);
    SD_RELEASE();
    if (!rc) rc = write_status();
  }
  spi_div(sck_div);
  if (rc) last_write_rc = rc;
  return rc;
}

// CMD12 (CS low): ends a CMD18; the stuff byte is still data, not the response
static void stop_tran(void) {
  uint8_t b[6] = { 0x40 | 12, 0, 0, 0, 0, 0 };
  b[5] = crc7(b, 5);
  spi_send(b, 6);
  spi_xfer(0xFF);                 // the stuff byte
  r1();
  uint32_t t0 = SD_US();
  while (spi_xfer(0xFF) != 0xFF && SD_US() - t0 < 500000u) ;
}

// count blocks from addr by CMD18 (one block: CMD17): 0 done, else the failure;
// *done = the blocks read good
static int read_run(uint32_t addr, uint8_t *buf, uint32_t count, uint32_t *done) {
  *done = 0;
  SD_CS;
  if (count == 1) {
    uint8_t r = cmd(17, addr);
    int rc = r ? 10 : block_read(buf);
    SD_RELEASE();
    if (!rc) *done = 1;
    return rc;
  }
  uint8_t r = cmd(18, addr);      // READ_MULTIPLE_BLOCK
  if (r) { SD_RELEASE(); return 11; }
  int rc = 0;
  for (uint32_t i = 0; i < count; i++) {
    rc = block_read(buf + i * 512);
    if (rc) break;
    *done = i + 1;
  }
  stop_tran();
  SD_RELEASE();
  return rc;
}

// a block that fails TRIES times is read at a lower clock (12.5 -> 9.4 -> 6.25 -> 3.75 MHz)
static int read_slower(void) {
  if (sck_div >= DIV_MAX) return 0;
  if (sck_div < 3) sck_div = 3;
  else if (sck_div < 5) sck_div = 5;
  else sck_div = DIV_MAX;
  spi_div(sck_div);
  return 1;
}

int sd_read(uint32_t lba, uint8_t *buf, uint32_t count) {
  if (!count) return 0;
  spi_div(sck_div);
  uint32_t addr = hc ? lba : lba * 512;
  int tries = 0;
  while (count) {
    uint32_t done;
    int rc = read_run(addr, buf, count, &done);
    addr += hc ? done : done * 512;
    buf += done * 512;
    count -= done;
    if (!rc) continue;
    last_read_rc = rc;
    if (done) tries = 0;            // progress: the retries count for the block that failed
    if (++tries > TRIES) {
      if (!read_slower()) return rc;
      tries = 0;
    }
  }
  return 0;
}
