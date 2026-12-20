// The SD2 card on the SPI master (mode 0): init, single and multi block reads, guarded single
// block writes (only through diskio.c / fs_save_file()).
#pragma once
#include <stdint.h>

int sd_init(void);                                  // 0 ok, else an error code (1 no card, ...)
int sd_read(uint32_t lba, uint8_t *buf, uint32_t count);   // 0 ok
int sd_write(uint32_t lba, const uint8_t *buf, uint32_t count); // 0 ok (CRC16, CMD13 checked)
int sd_crc_mode(int on);                            // CMD59: the card checks the CRCs; 0 ok
int sd_last_write_rc(void);
int sd_is_hc(void);
uint32_t sd_sectors(void);                          // 0 if unknown
int sd_last_init_rc(void);
int sd_last_read_rc(void);
int sd_sck_div(void);
uint32_t sd_init_diag(void);                        // (r8<<16) | (r55<<8) | r41
