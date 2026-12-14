// The registers of menu_soc (rtl/soc/menu_soc.v): word registers at 0x80000000.
#pragma once
#include <stdint.h>

#ifdef HOST
// the host build of the drawing (host/): the registers and the frame buffers are arrays there
volatile uint32_t *host_reg(uint32_t off);
extern uint8_t host_fb[2][0x80000];
#define MMIO(off) (*host_reg(off))
#else
#define MMIO(off) (*(volatile uint32_t *) (0x80000000u + (off)))
#endif
#define R_DBG    MMIO(0x00) // W: a byte of the debug console
#define R_FB     MMIO(0x04) // W: bit 0 the buffer to show from the next frame; R: the one shown
#define R_FRAMES MMIO(0x08) // R: frames begun
#define R_CYCLES MMIO(0x0c) // R: clocks since the start
#define R_SHOW   MMIO(0x10) // W: bit 0 the frame buffer on the screen
#define R_GRAD_TOP MMIO(0x18) // W: the top colour of the background gradient
#define R_GRAD_BOT MMIO(0x20) // W: its bottom colour (3/4 of the height and below)
#define R_MIDI   MMIO(0xa0) // W: a MIDI byte to the SAM2695; R: bit 0 its fifo is full
#define R_ESP    MMIO(0xa4) // W: a byte to the ESP8266; R: bit 8 a byte is there, 7..0 the byte (taken)
#define R_ESP_OWN MMIO(0xa8) // W/R: bit 0 the CPU has the uart of the ESP (else the MCU, PORT 1)
#define R_LAUNCH MMIO(0x14) // W: the SRAM is cleared, then the RPC call written is made (CORES LAUNCH)
#define R_MS     MMIO(0x1c) // R: milliseconds since the start
#define R_SDRAM  MMIO(0xbc) // R: bit 0 = the 32 MB SDRAM controller finished init
// The hardware voice mixer (menu_soc HW_MIXER=1, M3b-1): the stage-1 state window of
// docs/HW_MIXER_TDM_TZ.md 5. It is muted after reset: write MIX_CTRL bit 0 and commit the
// voice state first. The IT driver that uses it is M3b-1b.
#define MIX_IDX    MMIO(0xe0) // W { voice, word[2:0] } index; R the index
#define MIX_DATA   MMIO(0xe4) // W the shadow word; R the shadow
#define MIX_STATUS MMIO(0xe8) // R bit 0 busy, 1 pending, 2 done, 3 commit_lost, 4 fill timeout,
                              //   5 audio timeout, 6 cpu timeout (4..6 sticky), 23..8 dropped
#define MIX_COMMIT MMIO(0xec) // W 1: commit the shadow on the idle engine; R bit 0 pending
#define MIX_CTRL   MMIO(0xf0) // W bit 0 enable, bit 1 soft reset, bit 2 freeze (atomic commit)
#define MIX_ENGINE MMIO(0xf4) // W bit 0: clear frames/dropped/commit_lost/timeouts
#define MIX_POS    MMIO(0xf8) // R live pos of the selected voice
#define MIX_FRAMES MMIO(0xfc)
#define MIX_LEVEL  MMIO(0x110) // R { peak_r[15:0], peak_l[15:0] } of the mixer output (HW tap, ~85 ms decay)
#define MIX_LD_DATA MMIO(0x100) // W a 32-bit word of a cache line
#define MIX_LD_ADDR MMIO(0x104) // W { go 31, tag 30..12, valid 10, tag_we 9, word 8..6, slot 5, voice 4..0 }
#define MIX_LD_STAT MMIO(0x108) // R bit 0 ready, bit 1 a load is in flight
#define MIX_BATCH   MMIO(0x10c) // W { exit_batch(16), frames[15:0] }; R { cap(31), mode(17), busy(16), rem[15:0] }
#define R_IRQ_CTRL MMIO(0xb4) // W/R bit 0 enable, bit 1 source (0: 48 kHz tick / bits 23..8,
                              //   1: FIFO free under 1024)
#define R_IRQ_STAT MMIO(0xb8) // R bit 0 pending (the CPU's external interrupt); W 1 clears
#define R_KBD0   MMIO(0x28) // R: { key 3, key 2, key 1, modifiers }
#define R_KBD1   MMIO(0x2c) // R: { 0, key 6, key 5, key 4 }
#define R_KBDN   MMIO(0x30) // R: keyboard reports seen
#define R_MOUSE  MMIO(0x34) // R: buttons 31..24, dy 23..12, dx 11..0 (reading clears)
#define R_WHEEL  MMIO(0x3c) // R: the wheel sum 11..0, + away from the user (reading clears)
#define R_JOY    MMIO(0x38) // R: { joy_r, joy_l }
#define R_US     MMIO(0x40) // R: microseconds since the start
#define R_SW     MMIO(0xb0) // R: the bytes of the OSD switches S0..S3 (one byte per S item)
#define R_AY     MMIO(0xc0) // W: { reset, 3'b0, chip, reg[3:0], data[7:0] } to the TS YM2149 pair
#define R_AY_CTL MMIO(0xc4) // W: bit 0 active, bits 15..8 volume 0..64
#define R_AY_TAP MMIO(0xd0) // R: real mixed AY samples, one per 48 kHz tick
#define R_AY_TAP_STAT MMIO(0xd4) // R: bit 0 = a sample is waiting
// Hardware OPL3 (YMF262, 18-ch 2-op/4-op FM + rhythm, opl3_soc.v)
#define R_OPL_REG    MMIO(0x120) // W: { reset(31), bank(16), addr(15:8), data(7:0) }
#define R_OPL_RUN    MMIO(0x124) // W: { no_fifo(16), count[15:0] } render N 48kHz samples
#define R_OPL_CTL    MMIO(0x128) // W: gain[7:0] (0..64)
#define R_OPL_SAMPLE MMIO(0x128) // R: { out_l[15:0], out_r[15:0] }
#define R_OPL_STAT   MMIO(0x12c) // R: bit 17 ready, bit 16 busy, bits 15:0 rem
#define R_OPL_MAGIC  MMIO(0x130) // R: 0x4F504C33 ("OPL3") when HW OPL3 is present
#define OPL3_HW_MAGIC 0x4F504C33u
#define R_LDF    MMIO(0x60) // R: LOAD (file loader / FL item): bit 0 ready, 1 too big, 3..2 kind
#define R_LDLEN  MMIO(0x64) // R: the size of the loaded file
#define R_LDACK  MMIO(0x68) // W: acknowledge (clear ready / too big)
#define R_LDEXT  MMIO(0x6c) // R: the extension of an FL item ("mod", "xm", "s3m"; 0 for the fileloader)
#define LD_FILE_BASE SDRAM_BASE  // music files and player sample data live in the 32 MB SDRAM
#define LD_FILE_MAX  SDRAM_FILE_MAX // the whole SDRAM file window
#define SDRAM_BASE     0x10000000u // the 32 MB SDRAM (the SD2 file buffer; see menu_soc)
#define SDRAM_FILE_MAX 0x02000000u // the whole SDRAM window
#define R_PAL(b, i) MMIO(0x400 + 0x400 * (b) + 4 * (i)) // W: entry i of the palette of frame buffer b:
                                                     // 0xARRGGBB, alpha 0..15 (0 transparent, 15 opaque)

// the mailbox of kg_l2_rpc: byte k at 0x80002000 + 4 k (low byte of a word)
#define RPC(k)   MMIO(0x2000 + 4 * (k))
#define RPC_REQ   0x000 // the payload of the request
#define RPC_RESP  0x200 // the payload of the response
#define RPC_EVT   0x400 // the payload of an event
#define RPC_ID    0x600
#define RPC_SVC   0x601
#define RPC_FN    0x602
#define RPC_LEN   0x603 // 2 bytes
#define RPC_CALL  0x605
#define RPC_FLAGS 0x608 // bit 0 busy, 1 response in, 2 event in, 3 enabled
#define RPC_RST   0x609
#define RPC_RLEN  0x60A // 2 bytes
#define RPC_EDONE 0x614
#define RPC_FWVER 0x618

#define FB_W 800
#define FB_H 600
#ifdef HOST
#define FB0 ((volatile uint8_t *) host_fb[0])
#define FB1 ((volatile uint8_t *) host_fb[1])
#else
#define FB0 ((volatile uint8_t *) 0x300000)
#define FB1 ((volatile uint8_t *) 0x380000)
#endif
