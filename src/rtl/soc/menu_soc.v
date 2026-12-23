`timescale 1ns / 1ps
`default_nettype none
/*
 menu_soc.v

 The computer of the boot menu (docs/PLAN.md): VexRiscv (rv32im, I$ 16K, D$ 8K, FPU, wishbone), the SRAM
 (menu_sram: the program, the data and the two frame buffers), the MMIO registers, the loader. One
 clock (clk, 75 MHz). After doom_soc.v of karabas-go-core-doom (no SDRAM: the Mini G rev G2 has it off,
 the menu must run on every board).

 Memory map of the CPU (sw/mmio.h):
   0x00000000 SRAM 4 MB: the program from 0 (the ROMs of boot.kg), the frame buffers FB0 0x300000 and
              FB1 0x380000 (800 x 600 bytes each, a colour index per pixel)
   0x80000000 MMIO (uncached: the VexRiscv IO range = bit 31), word registers:
     00 W  DBG: a byte of the debug console (dbg_uart, the testbench prints it)
     04 W  FB: bit 0 the frame buffer to show from the next frame; R: bit 0 the one shown now
     08 R  FRAMES: frames begun (the start of the vertical sync)
     0c R  CYCLES: clocks since the CPU started (low 32)
     10 W  SHOW: bit 0 the frame buffer on the screen (0: the background of the old menu)
     18 W  GRAD_TOP: 0x00RRGGBB, the top colour of the background gradient (menu_compose)
     20 W  GRAD_BOT: 0x00RRGGBB, its bottom colour (3/4 of the height and below)
     14 W  LAUNCH: the RPC call written (CORES LAUNCH) is made after the clear of the SRAM: the CPU
           stops for good, the SRAM is cleared (the next core starts with clean memory), then the call
           goes to the firmware, which replaces the core
     1c R  MS: milliseconds since the CPU started
     28 R  KBD0: kg_mcu2 KBD[31:0] = { key 3, key 2, key 1, modifiers } (the USB boot report)
     2c R  KBD1: { 0, key 6, key 5, key 4 }            30 R  KBDN: reports seen (a counter)
     34 R  MOUSE: bits 31..24 buttons (held now, or pressed since the last read: a click of press and
           release between two reads is not lost), 23..12 dy sum, 11..0 dx sum (signed, saturated;
           reading clears)
     3c R  WHEEL: bits 11..0 the wheel sum (signed, saturated; + = away from the user; reading clears)
     38 R  JOY: { joy_r, joy_l }
     40 R  US: microseconds since the CPU started
     80..9c      SOUND: the two channels of menu_sound (+0 address, +4 length, +8 step, +c control /
                 R playing), channel 1 at 0x90
     70 W  AUDIO: the next stereo sample { L[15:0], R[15:0] } of the FPGA mixer
     74 R  AUDIO: the free entries of the 8192-sample FIFO (48 kHz)
     78 W  AUDIO: bit 0 clears the drop/under counters and, with HW_MIXER=1, the mixer's
           miss_count and sticky timeouts (0x7c R: the underruns)
     b4 W/R IRQ: bit 0 enable, bit 1 source (0: the 48 kHz tick divided by bits 23..8,
           1: the FIFO has less than 1024 free entries), R the same
     b8 W/R IRQ status: bit 0 pending (write 1 clears; it is the CPU's external interrupt)
     e0..fc      the hardware voice mixer (mixer_with_cache, M3b-1; HW_MIXER=1 only): the
                 stage-1 voice state/commit/status window (docs/HW_MIXER_TDM_TZ.md 5)
     100..10c    the sample load port of the mixer's line cache (M3b-1b): 100 W data,
                 104 W { go 31, tag[18:0] 30..12, valid 10, tag_we 9, word 8..6, slot 5,
                 voice 4..0 }, 108 R { busy, ready }
     c0 W  AY: { reset, 3'b0, chip, reg[3:0], data[7:0] } to the two YM2149s
     c4 W  AY: bit 0 on (the RTL pair drives the audio), bits 15..8 volume 0..64
     a0 W  MIDI: a byte to the SAM2695 (menu_midi_mux, whole messages with their status); R bit 0
           its fifo is full
     a4 W  ESP: a byte to the ESP8266 (the 256 byte fifo of esp8266.vhd: at most that much before an
           answer); R bit 8 a byte of the ESP is there, bits 7..0 the byte (reading takes it)
     a8 W/R  ESP_OWN: bit 0 the CPU has the uart of the ESP (else it goes to the MCU, PORT 1)
     50 W     SPI: the byte to send (starts a transfer); R: bit 8 busy, 7..0 the answer
     54 W/R  SPI: the chip selects, active low: bit 0 SD2, 1 FT812, 2 spare, 3 ESP32
     58 W/R  SPI: the half period of SCK in clocks (2 = 12.5 MHz, 93 = 399 kHz for the SD init)
     60 R    LOAD: bit 0 a file of the file loader / FL item is in (kind 1 / 2), 1 too big, 3..2 the kind
     64 R    LOAD: its size in bytes; the bytes are at 0x080000 + the offset of the DATA packets
     6c R    LOAD: the extension of an FL item (ASCII, lowercase, no dot: "mod", "xm", "s3m")
     68 W    LOAD: acknowledge (clear the ready / too big)
     400..bfc W  PAL: bank (a - 400) / 1024 (the palette of frame buffer 0 / 1), entry ((a - 400) / 4) % 256 = 0xARRGGBB: alpha 0..15 in bits 31..28 over the
                 background (0 transparent, 15 opaque)
     2000..3ffc  RPC: byte (a - 2000) / 4 of the mailbox of kg_l2_rpc (kg_mcu2 RPC_*), in the low byte
                 of a word (map in kg_l2_rpc.v: request 000.., response 200.., event 400.., registers 600..)
 Instruction fetch and data share the SRAM (the data first); an owner keeps it to the last ack of its
 transaction (CTI 010 = more beats).

 Loader (kg_mcu2 LD_*): kind 0 (the ROMs of boot.kg) to the SRAM from 0, a byte per write; ld_ready
 low while one is pending or the SRAM is being cleared (caps bit 4: the firmware asks LOAD STATUS before
 each packet). The CPU is held in reset while anything loads, while the SRAM is cleared, and until the
 first load has ended (no program before it).
*/
module menu_soc #(
	parameter MS_DIV = 17'd75000,         // clocks per millisecond
	parameter US_DIV = 7'd75,             // clocks per microsecond
	parameter [31:0] RESET_VECTOR = 32'h00000000,
	parameter [20:0] CLR_LAST = 21'h1FFFFF,
	parameter HW_MIXER = 0,               // build flag: 1 = the TDM mixer + its SDRAM arbiter
	parameter MIXER_VOICES = 32           // voices of the mixer (VOICE_AW = $clog2)
) (
	input wire clk,
	input wire reset,                     // the PLL

	// loader (kg_mcu2)
	input wire [1:0] ld_kind,
	input wire ld_start,
	input wire [31:0] ld_size,
	input wire [31:0] ld_ext,
	input wire ld_active,
	input wire ld_end,
	input wire [31:0] ld_addr,
	input wire [7:0] ld_data,
	input wire ld_wr,
	output wire ld_ready,

	// HID (kg_mcu2)
	input wire [23:0] sw,                    // the OSD switches S0..S2 (kg_mcu2 SW)
	input wire [55:0] kbd,
	input wire kbd_wr,
	input wire [7:0] ms_x,
	input wire [7:0] ms_y,
	input wire [7:0] ms_z,
	input wire [7:0] ms_b,
	input wire ms_wr,
	input wire [15:0] joy_l,
	input wire [15:0] joy_r,

	// video (menu_video): the SRAM read port, the palette, the buffers
	input wire vid_req,
	input wire [20:0] vid_adr,
	input wire [8:0] vid_len,
	output wire vid_we,
	output wire [8:0] vid_wa,
	output wire [15:0] vid_wd,
	output reg pal_we = 1'b0,
	output reg [8:0] pal_wa = 9'd0,     // { bank, entry }
	output reg [27:0] pal_wd = 28'd0,
	output reg [23:0] grad_top = 24'h000000,  // black until the CPU writes the colours of karabas.ini
	output reg [23:0] grad_bot = 24'h000000,
	output reg fb_sel = 1'b0,             // the buffer to show
	input wire fb_shown,                  // the one shown (synchronised to clk)
	input wire frame_t,                   // toggles at each frame (synchronised to clk)
	output reg show = 1'b0,

	// sound: the PCM mix (48 kHz, snd_t toggles with each value) and the MIDI bytes of the CPU
	output wire signed [15:0] snd_out,
	output wire snd_t,
	// the stereo audio FIFO of the player (the FPGA mixer): 48 kHz, L/R
	output wire signed [15:0] aud_l,
	output wire signed [15:0] aud_r,
	output wire aud_t,
	output reg [7:0] midi_data = 8'd0,
	output reg midi_wr = 1'b0,
	input wire midi_full,

	// the ESP8266 (esp8266.vhd): its uart while esp_own, else the MCU has it (the top)
	input wire [7:0] esp_rx_data,
	input wire esp_rx_valid,
	output reg esp_rx_ack = 1'b0,
	output reg [7:0] esp_tx_data = 8'd0,
	output reg esp_tx_wr = 1'b0,
	output reg esp_own = 1'b0,
	output reg [11:0] esp_div = 12'd651,

	// RPC (kg_mcu2 RPC_*)
	output reg [10:0] rpc_a = 11'd0,
	output reg rpc_we = 1'b0,
	output reg [7:0] rpc_wd = 8'd0,
	input wire [7:0] rpc_rd,

	// SPI (the SD2 card, the ESP32-S3 of the VDAC32 shield; see rtl/spi/spi_master.v)
	output wire spi_sck,
	output wire spi_mosi,
	input wire spi_miso,
	output wire [3:0] spi_cs_n,

	// SDRAM: the 32 MB file buffer of the player at 0x10000000
	output wire [12:0] sdr_a,
	output wire [1:0] sdr_ba,
	input wire [15:0] sdr_dq_i,
	output wire [15:0] sdr_dq_o,
	output wire [15:0] sdr_dq_oe_n,
	output wire [1:0] sdr_dqm,
	output wire sdr_ras_n,
	output wire sdr_cas_n,
	output wire sdr_we_n,

	// debug
	output reg [7:0] dbg_uart = 8'd0,
	output reg dbg_uart_wr = 1'b0,
	output wire cpu_run,

	// SRAM pins
	output wire [20:0] MA,
	input wire [15:0] MD_I,
	output wire [15:0] MD_O,
	output wire [15:0] MD_OE_N,
	output wire [1:0] MWR_N,
	output wire [1:0] MRD_N
);

// ------------------------------------------------------------------ reset / clear / loader

// the clear of the SRAM after the PLL lock: every core starts with clean memory
reg reset_d = 1'b1;
reg clr_req = 1'b0;
wire clr_busy;
always @(posedge clk) begin
	reset_d <= reset;
	clr_req <= (reset_d & ~reset) | launch_clr;
end

wire sdram_ready;                     // the SDRAM controller finished its init
reg loaded = 1'b0;                    // a program came (the end of a kind 0 load)
reg halted = 1'b0;                    // LAUNCH: the CPU stops for good (its program is cleared)
reg cpu_reset = 1'b1;
assign cpu_run = ~cpu_reset;
always @(posedge clk) begin
	if (reset) loaded <= 1'b0;
	else if (ld_end && ld_kind == 2'd0) loaded <= 1'b1;
	// only a ROM (kind 0) holds the CPU: an FL file (kind 1 / 2) is loaded while the CPU runs, the
	// SRAM arbiter keeps the loader's bytes and the CPU apart
	cpu_reset <= reset | (ld_active && ld_kind == 2'd0) | clr_busy | clr_req | ~loaded | halted | ~sdram_ready;
end

// LAUNCH: the clear, then the call (the write of 605 to kg_l2_rpc)
reg launch_clr = 1'b0;                // the clear is asked
reg launch_wait = 1'b0;               // waiting for its end
reg launch_call = 1'b0;               // one clock: the call

reg ld_pend = 1'b0;
reg [21:0] ld_a = 22'd0;
reg [7:0] ld_d = 8'd0;
assign ld_ready = ~ld_pend & ~clr_busy & ~clr_req;

// ------------------------------------------------------------------ CPU

wire i_cyc, i_stb, d_cyc, d_stb, d_we;
wire [29:0] i_adr, d_adr;
wire [31:0] d_dat_o;
wire [3:0] d_sel;
wire [2:0] i_cti, d_cti;
reg [31:0] i_dat_i, d_dat_i;
reg i_ack, d_ack;

VexRiscv cpu (
	.timerInterrupt(1'b0),
	.softwareInterrupt(1'b0),
	.externalInterrupt(irq_pend),
	.iBusWishbone_CYC(i_cyc),
	.iBusWishbone_STB(i_stb),
	.iBusWishbone_ACK(i_ack),
	.iBusWishbone_WE(),
	.iBusWishbone_ADR(i_adr),
	.iBusWishbone_DAT_MISO(i_dat_i),
	.iBusWishbone_DAT_MOSI(),
	.iBusWishbone_SEL(),
	.iBusWishbone_ERR(1'b0),
	.iBusWishbone_CTI(i_cti),
	.iBusWishbone_BTE(),
	.dBusWishbone_CYC(d_cyc),
	.dBusWishbone_STB(d_stb),
	.dBusWishbone_ACK(d_ack),
	.dBusWishbone_WE(d_we),
	.dBusWishbone_ADR(d_adr),
	.dBusWishbone_DAT_MISO(d_dat_i),
	.dBusWishbone_DAT_MOSI(d_dat_o),
	.dBusWishbone_SEL(d_sel),
	.dBusWishbone_ERR(1'b0),
	.dBusWishbone_CTI(d_cti),
	.dBusWishbone_BTE(),
	.clk(clk),
	.reset(cpu_reset)
);

wire d_req = d_cyc & d_stb;
wire i_req = i_cyc & i_stb;
wire d_io = d_adr[29];                      // 0x80000000
wire d_sd = ~d_io & d_adr[26];              // 0x10000000 (d_adr is a word address): the SDRAM file buffer
wire d_sr = ~d_io & ~d_sd;
wire [11:0] io_off = { d_adr[9:0], 2'b00 };
wire io_rpc = d_adr[11:11] == 1'b1;          // 0x2000..0x3ffc (word address bit 11)
reg io_ack = 1'b0;                           // the MMIO answer (declared early: the mixer reads it)

// ------------------------------------------------------------------ the hardware voice mixer
// HW_MIXER = 0 keeps the player of today untouched: no mixer, no arbiter, no extra MMIO, the
// CPU is the only master of player_sdram. HW_MIXER = 1 puts mixer_with_cache in front of the
// SDRAM and routes the CPU through its arbiter (audio first, the CPU bounded by CPU_MAX_STALL).
// Even then the mixer is MUTED after reset (ctrl_en = 0): the voice state is in BRAM, which the
// reset does not clear, so the CPU must commit the state and write 0xF0 bit 0 before a sound is
// made, and until then the mixer takes no ticks and writes nothing to the shared FIFO.
wire        mix_en, mix_freeze, mix_busy_w;  // ctrl_en, ctrl_freeze, core busy
wire        mix_out_valid, mix_out_ready;
wire signed [15:0] mix_l, mix_r;
wire        mix_cpu_to_now;                  // the arbiter aborted a CPU transaction
wire [31:0] mix_rdat;
reg         mix_batch_wr = 1'b0;
reg  [16:0] mix_batch_cmd = 17'd0;
wire [17:0] mix_batch_stat;
/* the mixer's own diagnostics (miss_count, sticky timeouts, frames) are read through its
   window 0xE8/0xFC, so the SoC does not need them */
wire        mix_ld_ready_w;                  // ld_ready of the cache (0 with HW_MIXER=0)

/* the mixer's window 0xE0..0xFC (bits 7..5 = 111, addr[4:2] selects the register) and
   its cache load port 0x100..0x10c */
wire io_mix = (io_off[11:8] == 4'h0) && (io_off[7:5] == 3'b111);
wire io_ld  = (io_off[11:8] == 4'h1) && (io_off[7:4] == 4'h0);

/* cache load port: one command in flight, held until the cache's ld_ready.
   The voice field and the tag follow MIXER_VOICES / the 24-bit sample address
   (tag = addr[23:5], 19 bits), so the loader does not need a 32-voice constant. */
function integer mix_clog2;
	input integer v;
	integer i;
	begin
		mix_clog2 = 0;
		for (i = v - 1; i > 0; i = i >> 1) mix_clog2 = mix_clog2 + 1;
	end
endfunction

localparam MIX_VOICE_AW = (MIXER_VOICES <= 1) ? 1 : mix_clog2(MIXER_VOICES);
localparam MIX_TAG_W    = 24 - 5;                 // addr[23:5] of the AW=24 mixer
localparam MIX_WORD_W   = 3;
reg        ld_cmd_wr = 1'b0;                 // one clock: a command was written
reg        ld_go = 1'b0;                     // a transfer is driving the cache's ld_* port
reg        ld_is_tag = 1'b0;
reg        ld_sl = 1'b0;
reg [MIX_VOICE_AW-1:0] ld_v = 0;
reg [MIX_WORD_W-1:0]  ld_w = 3'd0;
reg [MIX_TAG_W-1:0]   ld_tg = 0;
reg        ld_val = 1'b0;
reg [31:0] ld_dt = 32'd0;                    // the word of the pending transfer
reg [31:0] ld_data_sh = 32'd0;               // 0x100: the data shadow
reg [31:0] ld_addr_sh = 32'd0;               // 0x104: the last command
wire       mix_ld_rdy = (HW_MIXER != 0) ? mix_ld_ready_w : 1'b1;
wire       mix_ld_we = ld_go && ~ld_is_tag && mix_ld_rdy;
wire       mix_ld_tag_we = ld_go && ld_is_tag && mix_ld_rdy;
wire [MIX_TAG_W-1:0] mix_ld_tag = ld_tg;

/* the SDRAM path: the CPU alone (HW_MIXER=0) or the arbiter's memory port */
wire        sd_cyc, sd_stb, sd_we;
wire [3:0]  sd_sel;
wire [22:0] sd_adr;
wire [2:0]  sd_cti;
wire [31:0] sd_wdat;
wire        sd_accept;
wire        sd_wb_ack;
wire [31:0] sd_wb_dat;
wire        sd_ack_m;                        // the ack the CPU sees
wire [31:0] sd_dat_m;

// ------------------------------------------------------------------ interrupt
// A 48 kHz tick (optionally divided: 960 gives the 50 Hz tracker tick) or the FIFO low mark.
reg        irq_en = 1'b0;
reg        irq_src = 1'b0;
reg [15:0] irq_div = 16'd0;
reg [15:0] irq_cnt = 16'd0;
reg        irq_pend = 1'b0;
reg        irq_clr = 1'b0;
localparam [15:0] IRQ_FIFO_LOW = 16'd1024;   // the free entries that raise the FIFO interrupt
localparam MIX_BURST = 8;                    // words of one cache line = one CTI 010 burst

// ------------------------------------------------------------------ SRAM and its owner

localparam [1:0] O_NONE = 2'd0, O_D = 2'd1, O_I = 2'd2, O_LD = 2'd3;
reg [1:0] own = O_NONE;
wire sr_ack;
wire [31:0] sr_dat;
reg sr_cyc, sr_we;
reg [3:0] sr_sel;
reg [21:2] sr_adr;
reg [2:0] sr_cti;
reg [31:0] sr_wdat;

always @(*) begin
	sr_cyc = 1'b0; sr_we = 1'b0; sr_sel = 4'hF; sr_adr = 20'd0; sr_cti = 3'd0; sr_wdat = 32'd0;
	case (own)
	O_D: begin sr_cyc = d_req; sr_we = d_we; sr_sel = d_sel; sr_adr = d_adr[19:0]; sr_cti = d_cti; sr_wdat = d_dat_o; end
	O_I: begin sr_cyc = i_req; sr_we = 1'b0; sr_sel = 4'hF; sr_adr = i_adr[19:0]; sr_cti = i_cti; end
	O_LD: begin sr_cyc = ld_pend; sr_we = 1'b1; sr_sel = 4'b0001 << ld_a[1:0]; sr_adr = ld_a[21:2]; sr_cti = 3'd0; sr_wdat = {4{ld_d}}; end
	default: ;
	endcase
end

// the owner: kept to the last ack of a transaction (an ack with CTI not 010)
always @(posedge clk) begin
	if (cpu_reset) begin
		if (own == O_NONE && ld_pend) own <= O_LD;
		else if (own != O_LD || sr_ack) own <= O_NONE;
	end else if (own == O_NONE) begin
		if (d_req && d_sr) own <= O_D;
		else if (i_req) own <= O_I;
	end else if (sr_ack && sr_cti != 3'b010)
		own <= O_NONE;
end

// ------------------------------------------------------------------ SDRAM
// One wishbone master port of player_sdram, driven by the CPU (HW_MIXER=0) or by the
// arbiter of the mixer (HW_MIXER=1, further below); sd_accept is the accept/grant of
// the controller, so a master never loses a request to a refresh.

player_sdram sdram (
	.clk(clk),
	.reset(reset),
	.ready(sdram_ready),
	.wb_cyc(sd_cyc), .wb_stb(sd_stb), .wb_we(sd_we), .wb_sel(sd_sel),
	.wb_adr(sd_adr), .wb_cti(sd_cti), .wb_dat_i(sd_wdat), .wb_dat_o(sd_wb_dat), .wb_ack(sd_wb_ack),
	.wb_accept(sd_accept),
	.sdr_a(sdr_a), .sdr_ba(sdr_ba), .sdr_dq_i(sdr_dq_i), .sdr_dq_o(sdr_dq_o), .sdr_dq_oe_n(sdr_dq_oe_n),
	.sdr_dqm(sdr_dqm), .sdr_ras_n(sdr_ras_n), .sdr_cas_n(sdr_cas_n), .sdr_we_n(sdr_we_n)
);

wire aud_req, aud_ack;
wire [20:0] aud_adr;
wire [15:0] aud_dat;
menu_sram #(.CLR_LAST(CLR_LAST)) sram (
	.clk(clk),
	.clr_req(clr_req), .clr_busy(clr_busy),
	.aud_req(aud_req), .aud_adr(aud_adr), .aud_ack(aud_ack), .aud_dat(aud_dat),
	.wb_cyc(sr_cyc), .wb_stb(sr_cyc), .wb_we(sr_we), .wb_sel(sr_sel), .wb_adr(sr_adr), .wb_cti(sr_cti),
	.wb_dat_i(sr_wdat), .wb_dat_o(sr_dat), .wb_ack(sr_ack),
	// no fetches while the frame buffer is off (a loader byte must not wait behind a video chunk)
	.vid_req(vid_req & show & ~cpu_reset), .vid_adr(vid_adr), .vid_len(vid_len), .vid_we(vid_we), .vid_wa(vid_wa),
	.vid_wd(vid_wd), .vid_busy(),
	.MA(MA), .MD_I(MD_I), .MD_O(MD_O), .MD_OE_N(MD_OE_N), .MWR_N(MWR_N), .MRD_N(MRD_N)
);

// ------------------------------------------------------------------ sound (disabled in player to save LUTs/DSPs for HW OPL3)
reg snd_wr = 1'b0;
reg [1:0] snd_ch = 2'd0, snd_reg = 2'd0;
reg [31:0] snd_dat = 32'd0;
wire [1:0] snd_playing = 2'b00;
assign aud_req = 1'b0;
assign aud_adr = 21'd0;
assign snd_out = 16'sd0;
assign snd_t   = 1'b0;

// ------------------------------------------------------------------ Turbo Sound
// Two YM2149s from the tsconf core (rtl/sound/ym2149.v, the same chip model that tsconf
// uses for its Turbosound). The tracker players only write the AY registers at 50 Hz; the
// chips generate the tones continuously here, so no software AY sampler is in the audio path.
//
// 0xc0 W: bits 7..0 data, 11..8 register, 12 chip, 31 reset both chips
// 0xc4 W: bit 0 active, bits 15..8 volume (0..64); the other bits are ignored
reg [3:0] ay_addr = 4'd0;
reg [7:0] ay_data = 8'd0;
reg       ay_chip = 1'b0;
reg       ay_cmd = 1'b0;
reg       ay_rst_req = 1'b0;
reg [3:0] ay_rst_cnt = 4'd0;
reg       ay_active = 1'b0;
reg [7:0] ay_gain = 8'd64;

reg [1:0] ay_state = 2'd0;
reg [3:0] ay_addr_l = 4'd0;
reg [7:0] ay_data_l = 8'd0;
reg       ay_chip_l = 1'b0;
reg       ay_bdir = 1'b0;
reg       ay_bc = 1'b0;
reg [7:0] ay_di = 8'd0;
wire      ay_reset = (ay_rst_cnt != 4'd0);

// 75 MHz / 3.5 MHz: the same CE rate that tsconf gives its YM2149 pair (the PSG clock
// is the chip's own /2 divider). The fractional accumulator keeps the average exact.
reg [31:0] ay_ce_acc = 32'd0;
wire ay_ce = (ay_ce_acc + 32'd3500000 >= 32'd75000000);
always @(posedge clk) begin
	if (cpu_reset) ay_ce_acc <= 32'd0;
	else if (ay_ce) ay_ce_acc <= ay_ce_acc + 32'd3500000 - 32'd75000000;
	else ay_ce_acc <= ay_ce_acc + 32'd3500000;
end

wire [7:0] ay0_a, ay0_b, ay0_c, ay1_a, ay1_b, ay1_c;
ym2149 ay0 (
	.CLK(clk), .CE(ay_ce), .RESET(ay_reset | cpu_reset),
	.BDIR(ay_bdir & ~ay_chip_l), .BC(ay_bc), .DI(ay_di), .DO(),
	.CHANNEL_A(ay0_a), .CHANNEL_B(ay0_b), .CHANNEL_C(ay0_c),
	.SEL(1'b1), .MODE(1'b0), .ACTIVE(),
	.IOA_in(8'hFF), .IOA_out(), .IOB_in(8'hFF), .IOB_out()
);
ym2149 ay1 (
	.CLK(clk), .CE(ay_ce), .RESET(ay_reset | cpu_reset),
	.BDIR(ay_bdir & ay_chip_l), .BC(ay_bc), .DI(ay_di), .DO(),
	.CHANNEL_A(ay1_a), .CHANNEL_B(ay1_b), .CHANNEL_C(ay1_c),
	.SEL(1'b1), .MODE(1'b0), .ACTIVE(),
	.IOA_in(8'hFF), .IOA_out(), .IOB_in(8'hFF), .IOB_out()
);

// A / C are placed left / right and B in the centre, as the tsconf mixer does for TS.
wire [10:0] ay_lvl_l = ({1'b0, ay0_a} << 1) + ay0_b + ({1'b0, ay1_a} << 1) + ay1_b;
wire [10:0] ay_lvl_r = ({1'b0, ay0_c} << 1) + ay0_b + ({1'b0, ay1_c} << 1) + ay1_b;
wire signed [17:0] ay_raw_l = $signed({7'b0, ay_lvl_l});
wire signed [17:0] ay_raw_r = $signed({7'b0, ay_lvl_r});

// The AY output is a stepped/square signal. tsconf filters the OPL4 and GS with a two-stage
// one-pole low-pass (audio_lpf.v) before its mixer; MegaBuzz uses a 64-tap FIR. The AY here is
// filtered at its own 3.5 MHz CE, before the 48 kHz sample, so the edges do not fold back into
// the audio band. Two 1/16 stages: about 22 kHz at -3 dB.
reg signed [17:0] ay_lp1_l = 18'sd0, ay_lp2_l = 18'sd0;
reg signed [17:0] ay_lp1_r = 18'sd0, ay_lp2_r = 18'sd0;
always @(posedge clk) begin
	if (cpu_reset) begin
		ay_lp1_l <= 18'sd0; ay_lp2_l <= 18'sd0;
		ay_lp1_r <= 18'sd0; ay_lp2_r <= 18'sd0;
	end else if (ay_ce) begin
		ay_lp1_l <= ay_lp1_l + ((ay_raw_l - ay_lp1_l) >>> 4);
		ay_lp2_l <= ay_lp2_l + ((ay_lp1_l - ay_lp2_l) >>> 4);
		ay_lp1_r <= ay_lp1_r + ((ay_raw_r - ay_lp1_r) >>> 4);
		ay_lp2_r <= ay_lp2_r + ((ay_lp1_r - ay_lp2_r) >>> 4);
	end
end

wire [7:0] ay_gain_c = (ay_gain > 8'd64) ? 8'd64 : ay_gain;
wire signed [26:0] ay_scaled_l = (ay_lp2_l * $signed({1'b0, ay_gain_c})) >>> 2;
wire signed [26:0] ay_scaled_r = (ay_lp2_r * $signed({1'b0, ay_gain_c})) >>> 2;
function signed [15:0] ay_sat16(input signed [26:0] v);
	begin
		ay_sat16 = (v > 27'sd32767) ? 16'sh7FFF : (v < -27'sd32768) ? 16'sh8000 : v[15:0];
	end
endfunction
wire signed [15:0] ay_l = ay_sat16(ay_scaled_l);
wire signed [15:0] ay_r = ay_sat16(ay_scaled_r);

// The register write: address (BC=1), then data (BC=0), exactly as the YM2149 bus needs.
always @(posedge clk) begin
	if (cpu_reset) begin
		ay_state <= 2'd0; ay_bdir <= 1'b0; ay_bc <= 1'b0; ay_di <= 8'd0;
		ay_rst_cnt <= 4'd0;
	end else begin
		ay_bdir <= 1'b0;
		ay_bc <= 1'b0;
		if (ay_rst_req) begin
			ay_rst_cnt <= 4'hF;
			ay_state <= 2'd0;
		end else begin
			if (ay_rst_cnt != 4'd0) ay_rst_cnt <= ay_rst_cnt - 1'b1;
			if (ay_cmd) begin
				ay_addr_l <= ay_addr; ay_data_l <= ay_data; ay_chip_l <= ay_chip;
				ay_state <= 2'd1;
			end else case (ay_state)
				2'd0: ;
				2'd1: begin ay_di <= {4'd0, ay_addr_l}; ay_bdir <= 1'b1; ay_bc <= 1'b1; ay_state <= 2'd2; end
				2'd2: begin ay_di <= ay_data_l; ay_bdir <= 1'b1; ay_bc <= 1'b0; ay_state <= 2'd3; end
				2'd3: begin ay_bdir <= 1'b0; ay_bc <= 1'b0; ay_state <= 2'd0; end
			endcase
		end
	end
end


// ------------------------------------------------------------------ SID 8580
// One hardware SID (MiSTer 8580 model). The CPU writes its registers through 0xc8; the
// three voices run continuously at the 1 MHz enable, are low-passed at that rate and sampled
// by the 48 kHz audio tick, like the AY pair above.
//   0xc8 W: { addr[4:0], data[7:0] }   one SID register write
//   0xcc W: bit 0 active, bits 15..8 volume (0..64)
//   0xd8 R: the next mixed SID sample { L[15:0], R[15:0] }
//   0xdc R: 1 while the SID tap ring has samples
reg [4:0] sid_addr = 5'd0;
reg [7:0] sid_data = 8'd0;
reg       sid_cmd = 1'b0;
reg       sid_active = 1'b0;
reg [7:0] sid_gain = 8'd192;
wire signed [17:0] sid_raw_l, sid_raw_r;
wire [7:0] sid_do;

// 75 MHz / 1 MHz with a fractional accumulator
reg [31:0] sid_ce_acc = 32'd0;
wire sid_ce = (sid_ce_acc + 32'd1000000 >= 32'd75000000);
always @(posedge clk) begin
	if (cpu_reset) sid_ce_acc <= 32'd0;
	else if (sid_ce) sid_ce_acc <= sid_ce_acc + 32'd1000000 - 32'd75000000;
	else sid_ce_acc <= sid_ce_acc + 32'd1000000;
end

sid_top sid (
	.reset(cpu_reset), .clk(clk), .ce_1m(sid_ce),
	.cs(2'b11), .we(sid_cmd), .addr(sid_addr), .data_in(sid_data), .data_out(sid_do),
	.pot_x_l(8'hFF), .pot_y_l(8'hFF), .pot_x_r(8'hFF), .pot_y_r(8'hFF),
	.audio_l(sid_raw_l), .audio_r(sid_raw_r),
	.ext_in_l(18'sd0), .ext_in_r(18'sd0),
	.fc_offset_l(13'sd0), .fc_offset_r(13'sd0),
	.filter_en(2'b00), .mode(2'b00), .cfg(4'b0000),
	.ld_clk(1'b0), .ld_addr(12'd0), .ld_data(16'd0), .ld_wr(1'b0)
);

reg signed [17:0] sid_lp1_l = 18'sd0, sid_lp2_l = 18'sd0;
reg signed [17:0] sid_lp1_r = 18'sd0, sid_lp2_r = 18'sd0;
always @(posedge clk) begin
	if (cpu_reset) begin
		sid_lp1_l <= 18'sd0; sid_lp2_l <= 18'sd0;
		sid_lp1_r <= 18'sd0; sid_lp2_r <= 18'sd0;
	end else if (sid_ce) begin
		sid_lp1_l <= sid_lp1_l + ((sid_raw_l - sid_lp1_l) >>> 3);
		sid_lp2_l <= sid_lp2_l + ((sid_lp1_l - sid_lp2_l) >>> 3);
		sid_lp1_r <= sid_lp1_r + ((sid_raw_r - sid_lp1_r) >>> 3);
		sid_lp2_r <= sid_lp2_r + ((sid_lp1_r - sid_lp2_r) >>> 3);
	end
end

wire signed [26:0] sid_scaled_l = (sid_lp2_l * $signed({1'b0, sid_gain})) >>> 8;
wire signed [26:0] sid_scaled_r = (sid_lp2_r * $signed({1'b0, sid_gain})) >>> 8;
function signed [15:0] sid_sat16(input signed [26:0] v);
	begin
		sid_sat16 = (v > 27'sd32767) ? 16'sh7FFF : (v < -27'sd32768) ? 16'sh8000 : v[15:0];
	end
endfunction
wire signed [15:0] sid_l = sid_sat16(sid_scaled_l);
wire signed [15:0] sid_r = sid_sat16(sid_scaled_r);

reg [8:0] sid_tap_wr = 9'd0, sid_tap_rd = 9'd0;
reg [31:0] sid_tap [0:511];

// ------------------------------------------------------------------ Hardware OPL3 (YMF262)
// Full 18-ch 2-op/4-op FM + rhythm synthesizer (Greg Taylor / Nuked-OPL3 RTL from tsconf).
//   0x120 W: { reset(31), bank(16), addr[7:0](15:8), data[7:0](7:0) }
//   0x124 W: { no_fifo(16), count[15:0] }  render N 48 kHz samples into DAC FIFO
//   0x128 W: gain[7:0] (0..64)
//   0x128 R: { opl_l[15:0], opl_r[15:0] }  latest stereo sample
//   0x12c R: { 14'd0, ready(17), busy(16), rem[15:0] }
//   0x130 R: 32'h4F50_4C33 ("OPL3" presence magic)
reg        opl_reg_wr = 1'b0;
reg        opl_reg_rst = 1'b0;
reg [16:0] opl_reg_word = 17'd0;
reg        opl_run_wr = 1'b0;
reg [15:0] opl_run_cnt = 16'd0;
reg        opl_run_nofifo = 1'b0;
reg [7:0]  opl_gain = 8'd64;
wire       aud_opl_we;
wire signed [15:0] opl_l, opl_r;
wire       opl_busy, opl_ready;
wire [15:0] opl_rem;

opl3_soc opl3 (
	.clk         (clk),
	.reset       (cpu_reset),
	.reg_wr      (opl_reg_wr),
	.reg_rst     (opl_reg_rst),
	.reg_word    (opl_reg_word),
	.run_wr      (opl_run_wr),
	.run_cnt     (opl_run_cnt),
	.run_no_fifo (opl_run_nofifo),
	.gain        (opl_gain),
	.fifo_full   (aud_full),
	.fifo_we     (aud_opl_we),
	.out_l       (opl_l),
	.out_r       (opl_r),
	.busy        (opl_busy),
	.ready       (opl_ready),
	.rem_out     (opl_rem)
);

// Output tap: every frame written into the DAC FIFO (the hardware mixer, SID,
// AY or the CPU), in a small ring the CPU drains for the one spectrum analyzer.
// 256 frames = 5.3 ms at 48 kHz.
reg [7:0] out_tap_wr = 8'd0, out_tap_rd = 8'd0;
reg [31:0] out_tap [0:255];
reg [31:0] out_tap_q = 32'd0;
// Simple dual port: the write and the registered read sit in their own block,
// so the synthesiser maps the ring to a block RAM instead of 8k LUTs.  The
// read port prefetches the word at out_tap_rd, so a CPU read of 0x114 returns
// it immediately and only then advances the pointer.
always @(posedge clk) begin
	if (aud_any_we && !aud_full) out_tap[out_tap_wr] <= aud_wdat_m;
	out_tap_q <= out_tap[out_tap_rd];
end

// ------------------------------------------------------------------ SPI

// 0x50 W the byte to send (a transfer starts), R { busy, the byte received }
// 0x54 W/R the chip selects, active low: bit 0 SD2, 1 FT812, 2 spare, 3 ESP32
// 0x58 W/R the half period of SCK in clocks (2 = 12.5 MHz, 93 = 399 kHz for the SD init)
reg spi_wr = 1'b0, spi_cs_wr = 1'b0, spi_div_wr = 1'b0;
reg [7:0] spi_dat = 8'd0;
reg [3:0] spi_cs = 4'hF;
reg [15:0] spi_div = 16'd2;
wire spi_busy;
wire [7:0] spi_rx;

spi_master spi (
	.clk(clk), .reset(cpu_reset),
	.wr_dat(spi_wr), .dat(spi_dat),
	.wr_cs(spi_cs_wr), .cs_in(spi_cs),
	.wr_div(spi_div_wr), .div_in(spi_div),
	.miso(spi_miso), .rdat(spi_rx), .busy(spi_busy),
	.sck(spi_sck), .mosi(spi_mosi), .cs_n(spi_cs_n)
);

// ------------------------------------------------------------------ the FPGA audio FIFO

// The player's mixer writes stereo samples here; the audio tick pops one at the configured rate;
// the top takes L / R to the DAC and HDMI. 8192 samples (~170 ms at 48 kHz) hide the SD reads.
localparam AUD_W = 13;                       // 8192 entries (~170 ms at 48 kHz)
localparam [26:0] AUD_RATE = 27'd48000;     // default rate
localparam [31:0] AUD_CLK = MS_DIV * 1000;
reg [26:0] aud_rate = 27'd48000;

// The FIFO is an explicit block RAM (kg_sdpram), not an array that XST may turn into
// distributed LUTRAM when the AY output is muxed into the same always block.
wire [31:0] aud_dout;
reg aud_valid = 1'b0;
reg [AUD_W-1:0] aud_wr = 0, aud_rd = 0;
reg [15:0] aud_drop = 16'd0, aud_under = 16'd0;
reg [31:0] aud_wdat = 32'd0;
reg aud_we = 1'b0;
reg aud_stats_clr = 1'b0;
reg signed [15:0] aud_l_r = 16'sd0, aud_r_r = 16'sd0;
reg aud_t_r = 1'b0;

// Hardware AY tap: the CPU reads the real mixed YM2149 samples for the common
// output mixer/analyzer. The ring is written at the 48 kHz audio tick.
reg [8:0] ay_tap_wr = 9'd0, ay_tap_rd = 9'd0;
reg [31:0] ay_tap [0:511];

wire aud_read = aud_tick && !ay_active && !aud_empty;
// The SID feeds the output FIFO straight from hardware: the CPU only runs the tune, so a
// slow redraw can no longer starve or drop the sound.
wire aud_sid_we = aud_tick && sid_active;
// The hardware voice mixer is a third writer, in the same style: it writes a frame when the
// engine produces one and the FIFO has room. It is muted (mix_en = 0) after reset, and the
// CPU must not write 0x70 while it plays: one source at a time in the shared FIFO.
wire aud_mix_we = mix_out_valid && mix_out_ready;
wire aud_any_we = aud_we || aud_sid_we || aud_mix_we || aud_opl_we;

wire [31:0] aud_wdat_m = sid_active ? {sid_l, sid_r} :
                         aud_mix_we ? {mix_l, mix_r} :
                         aud_opl_we ? {opl_l, opl_r} : aud_wdat;

/* Universal output level: a one-pole average of |frame| (a VU, not a peak)
   taken from everything that goes into the DAC FIFO - HW mixer, SID, AY or the
   CPU. ~85 ms time constant at 48 kHz. Read 0x110 -> {avg_r, avg_l}.
   Two register stages keep it off every source's critical path; it also decays
   on the audio tick, so a track change does not leave the meter hanging. */
wire        tap_we = aud_any_we && !aud_full;
reg  [15:0] tap_l, tap_r;
reg  [15:0] mix_avg_l, mix_avg_r;
wire [15:0] tap_abs_l = tap_l[15] ? (~tap_l + 16'd1) : tap_l;
wire [15:0] tap_abs_r = tap_r[15] ? (~tap_r + 16'd1) : tap_r;
wire signed [16:0] mix_dl = $signed({1'b0, tap_abs_l}) - $signed({1'b0, mix_avg_l});
wire signed [16:0] mix_dr = $signed({1'b0, tap_abs_r}) - $signed({1'b0, mix_avg_r});
always @(posedge clk) begin
	if (reset) begin
		tap_l <= 16'd0;
		tap_r <= 16'd0;
		mix_avg_l <= 16'd0;
		mix_avg_r <= 16'd0;
	end else if (tap_we) begin
		tap_l <= aud_wdat_m[31:16];
		tap_r <= aud_wdat_m[15:0];
		mix_avg_l <= mix_avg_l + (mix_dl >>> 12);
		mix_avg_r <= mix_avg_r + (mix_dr >>> 12);
	end else if (aud_tick) begin
		mix_avg_l <= mix_avg_l - (mix_avg_l >> 12);
		mix_avg_r <= mix_avg_r - (mix_avg_r >> 12);
	end
end

kg_sdpram #(.DW(32), .AW(AUD_W)) aud_ram (
	.clka(clk), .wea(aud_any_we && !aud_full), .addra(aud_wr), .dina(aud_wdat_m),
	.clkb(clk), .enb(aud_read), .addrb(aud_rd), .doutb(aud_dout)
);
reg [26:0] aud_acc = 27'd0;
reg aud_tick = 1'b0;

// The subtraction must stay 11 bit: 12 bit would count modulo 4096 and break when wr<rd
wire [AUD_W-1:0] aud_cnt = aud_wr - aud_rd;
// 13-bit pointers: 8192 and 0 look the same, so the FIFO holds 8191 samples (one slot empty).
wire aud_full = (aud_cnt == { AUD_W{1'b1} });
wire aud_empty = (aud_wr == aud_rd);

always @(posedge clk) begin
	aud_tick <= 1'b0;
	if (aud_acc + aud_rate >= AUD_CLK) begin
		aud_acc <= aud_acc + aud_rate - AUD_CLK;
		aud_tick <= 1'b1;
	end else
		aud_acc <= aud_acc + aud_rate;
end

always @(posedge clk) begin
	if (cpu_reset) begin
		aud_wr <= 0;
		aud_rd <= 0;
		aud_valid <= 1'b0;
		aud_l_r <= 16'sd0;
		aud_r_r <= 16'sd0;
		aud_t_r <= 1'b0;
		aud_drop <= 16'd0;
		aud_under <= 16'd0;
		ay_tap_wr <= 9'd0;
		sid_tap_wr <= 9'd0;
		out_tap_wr <= 8'd0;
	end else begin
		if (aud_stats_clr) begin
			aud_drop <= 16'd0;
			aud_under <= 16'd0;
		end else begin
			if (aud_any_we && aud_full) aud_drop <= aud_drop + 1'b1;
			if (aud_tick && aud_empty && !ay_active) aud_under <= aud_under + 1'b1;
		end
		if (aud_any_we && !aud_full) aud_wr <= aud_wr + 1'b1;
		// One analyzer for every format: the tap takes whatever goes into the
		// DAC FIFO - the hardware voice mixer, SID, AY or the CPU.
		if (aud_any_we && !aud_full) out_tap_wr <= out_tap_wr + 8'd1;
		if (aud_tick) begin
			ay_tap[ay_tap_wr] <= {ay_l, ay_r};
			ay_tap_wr <= ay_tap_wr + 9'd1;
			if (sid_active && (sid_tap_wr - sid_tap_rd) != 9'd511) begin
				// The tap is for the meters only; it saturates instead of wrapping, so a
				// slow redraw cannot make an almost full ring look empty.
				sid_tap[sid_tap_wr] <= {sid_l, sid_r};
				sid_tap_wr <= sid_tap_wr + 9'd1;
			end
			if (ay_active) begin
				aud_l_r <= ay_l;
				aud_r_r <= ay_r;
				aud_valid <= 1'b0;
				aud_rd <= aud_wr;          // discard the software samples while the chips play
			end else begin
				// kg_sdpram has one clock of read latency: aud_dout holds the sample requested
				// on the previous tick. The next sample is fetched now.
				if (aud_valid) begin
					aud_l_r <= aud_dout[31:16];
					aud_r_r <= aud_dout[15:0];
				end else begin
					aud_l_r <= 16'sd0;
					aud_r_r <= 16'sd0;
				end
				if (!aud_empty) begin
					aud_rd <= aud_rd + 1'b1;
					aud_valid <= 1'b1;
				end else aud_valid <= 1'b0;
			end
			aud_t_r <= ~aud_t_r;
		end
	end
end

assign aud_l = aud_l_r;
assign aud_r = aud_r_r;
assign aud_t = aud_t_r;

// ------------------------------------------------------------------ the hardware voice mixer
// mixer_with_cache (docs/HW_MIXER_RESEARCH.md 5e/5f) with its own SDRAM arbiter in front of
// player_sdram: the audio line cache fills 32-byte lines with 8-word CTI 010 bursts, the CPU
// keeps its single-word reads/writes (with the byte select) through the same arbiter.
//
// It is a build-time option (HW_MIXER): when 0 nothing of it exists and the CPU drives
// player_sdram exactly as before. When 1 it is still MUTED until the CPU writes 0xF0 (ctrl_en
// is 0 after reset): mix_en gates the 48 kHz tick (no engine, no SDRAM traffic) and the FIFO
// write, so the player of today and this mixer can share one bitstream for A/B testing.
//
// The mixer's frames go into the common audio FIFO the way the SID's do; aud_mix_we above
// gives them the same 48 kHz slot. The CPU must not write 0x70 while the mixer plays.
generate
if (HW_MIXER == 0) begin : g_no_mixer
	assign mix_en = 1'b0;
	assign mix_freeze = 1'b0;
	assign mix_busy_w = 1'b0;
	assign mix_batch_stat = 18'd0;
	assign mix_out_valid = 1'b0;
	assign mix_l = 16'sd0;
	assign mix_r = 16'sd0;
	assign mix_cpu_to_now = 1'b0;
	assign mix_rdat = 32'd0;
	assign mix_ld_ready_w = 1'b0;
	assign mix_out_ready = 1'b0;

	/* the CPU is the only master of the SDRAM, as before the mixer */
	assign sd_cyc  = d_req & d_sd;
	assign sd_stb  = d_req & d_sd;
	assign sd_we   = d_we;
	assign sd_sel  = d_sel;
	assign sd_adr  = d_adr[22:0];
	assign sd_cti  = d_cti;
	assign sd_wdat = d_dat_o;
	assign sd_ack_m = sd_wb_ack;
	assign sd_dat_m = sd_wb_dat;
end else begin : g_mixer

	/* ---- CPU master of the arbiter: one beat per wishbone beat ---- */
	wire        cpu_req, cpu_grant, cpu_rvalid, cpu_reject;
	wire [31:0] cpu_rdata;
	wire        cpu_burst = (d_cti == 3'b010) & ~d_we;   // a write is always one word
	reg         sd_go = 1'b0;                // a CPU transaction is on the arbiter
	reg  [3:0]  sd_left = 4'd0;              // words still to come in a burst
	wire        sd_start = d_req & d_sd & ~sd_go;
	/* one write per access: the acknowledged cycle must not repeat it */
	wire        mix_cs = io_mix & d_req & d_io & ~io_rpc & ~cpu_reset & ~io_ack;
	/* MIX_CTRL bit 1: reset the whole mixer (core, cache, arbiter). A mute
	   alone can leave the FSM in S_OUT waiting for out_ready; a new song then
	   can neither commit state nor run the wipe scan. */
	reg  [4:0]  mix_rst_cnt = 5'd0;
	wire        mix_rst_we = mix_cs & d_we & (io_off[4:2] == 3'd4) & d_dat_o[1];
	wire        mix_soft_reset = (mix_rst_cnt != 5'd0);
	always @(posedge clk) begin
		if (cpu_reset) mix_rst_cnt <= 5'd0;
		else if (mix_rst_we) mix_rst_cnt <= 5'd16;
		else if (mix_rst_cnt != 5'd0) mix_rst_cnt <= mix_rst_cnt - 1'b1;
	end

	assign cpu_req = sd_start & ~cpu_grant;

	always @(posedge clk) begin
		if (cpu_reset) begin
			sd_go <= 1'b0;
			sd_left <= 4'd0;
		end else if (sd_start && cpu_grant) begin
			sd_go <= 1'b1;
			sd_left <= cpu_burst ? (MIX_BURST - 1) : 4'd0;
		end else if (sd_go && (cpu_rvalid || cpu_reject || mix_cpu_to_now)) begin
			/* the watchdog aborted the transaction: ack it so the CPU does not hang */
			if (sd_left == 4'd0 || cpu_reject || mix_cpu_to_now)
				sd_go <= 1'b0;
			else
				sd_left <= sd_left - 1'b1;
		end
	end

	assign sd_ack_m = sd_go && (cpu_rvalid || cpu_reject || mix_cpu_to_now);
	assign sd_dat_m = cpu_rdata;

	/* the SDRAM port of the arbiter */
	wire        mix_mem_req, mix_mem_we, mix_mem_burst;
	wire [22:0] mix_mem_addr;
	wire [31:0] mix_mem_wdata;
	wire [3:0]  mix_mem_sel;
	wire [2:0]  mix_mem_cti;

	assign sd_cyc  = mix_mem_req;
	assign sd_stb  = mix_mem_req;
	assign sd_we   = mix_mem_we;
	assign sd_sel  = mix_mem_sel;
	assign sd_adr  = mix_mem_addr;
	assign sd_cti  = mix_mem_cti;
	assign sd_wdat = mix_mem_wdata;

	/* ---- hardware batch-to-FIFO engine (MIX_BATCH 0x10C): renders exactly N
	   frames per tracker tick into the 8192-sample DAC FIFO at max FPGA speed
	   (stalling automatically when aud_full), eliminating UI-induced rhythm jitter.
	   When mix_batch_mode == 0, legacy 48 kHz real-time mode stays active. ---- */
	reg        mix_batch_mode = 1'b0;
	reg [15:0] mix_batch_rem  = 16'd0;
	reg        mix_batch_tick = 1'b0;
	reg        mix_batch_arm  = 1'b0;
	assign mix_batch_stat = { mix_batch_mode, mix_busy_w, mix_batch_rem };

	always @(posedge clk) begin
		mix_batch_tick <= 1'b0;
		if (cpu_reset || halted || mix_soft_reset || !mix_en) begin
			mix_batch_mode <= 1'b0;
			mix_batch_rem  <= 16'd0;
			mix_batch_arm  <= 1'b0;
		end else begin
			if (aud_mix_we) begin
				mix_batch_arm <= 1'b0;
				if (mix_batch_mode && mix_batch_rem != 16'd0)
					mix_batch_rem <= mix_batch_rem - 16'd1;
			end
			if (mix_batch_wr) begin
				if (mix_batch_cmd[16]) begin
					mix_batch_mode <= 1'b0;
					mix_batch_rem  <= 16'd0;
				end else begin
					mix_batch_mode <= 1'b1;
					mix_batch_rem  <= mix_batch_cmd[15:0];
				end
			end else if (mix_batch_mode && !mix_freeze && mix_batch_rem != 16'd0 &&
			             !mix_busy_w && !mix_batch_tick && !mix_batch_arm &&
			             mix_out_ready) begin
				mix_batch_tick <= 1'b1;
				mix_batch_arm  <= 1'b1;
			end
		end
	end
	wire mix_tick_in = mix_batch_mode ? mix_batch_tick : (aud_tick & mix_en & ~mix_freeze);

	/* ---- the mixer ---- */
	mixer_with_cache #(
		.VOICES(MIXER_VOICES), .STATE_AW(9), .AW(24), .CACHE_LAT(2),
		.PREFETCH_AHEAD(8), .FILL_TIMEOUT(1024),
		.BURST(MIX_BURST), .BURST_CLOCKS(28), .CPU_MAX_STALL(256),
		.WATCHDOG_CLOCKS(2048)
	) mixer (
		.clk(clk), .reset(cpu_reset | halted | mix_soft_reset), .tick(mix_tick_in),
		.sel(mix_cs),
		.we(d_we), .addr(io_off[4:2]), .wdat(d_dat_o), .rdat(mix_rdat),
		.ld_we(mix_ld_we), .ld_voice(ld_v), .ld_slot(ld_sl),
		.ld_word(ld_w), .ld_wdata(ld_dt), .ld_tag_we(mix_ld_tag_we),
		.ld_tag(mix_ld_tag), .ld_valid(ld_val), .ld_ready(mix_ld_ready_w),
		.clr_stats(aud_stats_clr), .miss_count(),
		.fill_timeout(), .aud_timeout(), .cpu_timeout(),
		.cpu_timeout_pulse(mix_cpu_to_now),
		.enabled(mix_en), .freeze(mix_freeze),
		.cpu_req(cpu_req), .cpu_we(d_we), .cpu_burst(cpu_burst),
		.cpu_addr(d_adr[22:0]), .cpu_wdata(d_dat_o), .cpu_sel(d_sel),
		.cpu_grant(cpu_grant), .cpu_rdata(cpu_rdata), .cpu_rvalid(cpu_rvalid),
		.cpu_reject(cpu_reject),
		.mem_req(mix_mem_req), .mem_we(mix_mem_we), .mem_addr(mix_mem_addr),
		.mem_wdata(mix_mem_wdata), .mem_sel(mix_mem_sel),
		.mem_burst(mix_mem_burst), .mem_cti(mix_mem_cti),
		.mem_grant(sd_accept), .mem_valid(sd_wb_ack), .mem_rdata(sd_wb_dat),
		.out_l(mix_l), .out_r(mix_r), .out_valid(mix_out_valid),
		.out_ready(mix_out_ready), .busy(mix_busy_w), .frames(), .dropped()
	);

	/* One frame per 48 kHz tick, into the shared FIFO, one writer at a time:
	   the mixer writes only while neither the SID nor the AY owns the output.
	   It does not lose the frame on a conflict, it stalls in its S_OUT state
	   (out_ready=0) and the core counts every tick it could not deliver in
	   `dropped` (mixer status 0xE8 bits 23:8), so a conflict is visible and the
	   SID/AY paths are untouched. */
	assign mix_out_ready = mix_en && !aud_full && !halted && !aud_we &&
	                       !sid_active && !ay_active;

	/* ---- the cache load port (M3b-1b): one command, held until ld_ready ---- */
	always @(posedge clk) begin
		if (cpu_reset) begin
			ld_go <= 1'b0;
			ld_is_tag <= 1'b0;
			ld_sl <= 1'b0;
			ld_v <= {MIX_VOICE_AW{1'b0}};
			ld_w <= 3'd0;
			ld_tg <= {MIX_TAG_W{1'b0}};
			ld_val <= 1'b0;
			ld_dt <= 32'd0;
		end else if (ld_cmd_wr) begin
			ld_go <= 1'b1;
			ld_is_tag <= ld_addr_sh[9];
			ld_sl <= ld_addr_sh[5];
			ld_v <= ld_addr_sh[MIX_VOICE_AW-1:0];
			ld_w <= ld_addr_sh[8:6];
			ld_tg <= ld_addr_sh[30:12];      /* addr[23:5] of the 24-bit sample address */
			ld_val <= ld_addr_sh[10];
			ld_dt <= ld_data_sh;
		end else if (ld_go && mix_ld_rdy) begin
			ld_go <= 1'b0;
		end
	end
end
endgenerate

// ------------------------------------------------------------------ MMIO

reg [31:0] cycles = 32'd0;
reg [31:0] ms = 32'd0;
reg [16:0] ms_cnt = 17'd0;
reg [31:0] us = 32'd0;
reg [6:0] us_div = 7'd0;
reg [31:0] kbd_n = 32'd0;
reg [31:0] frames = 32'd0;
reg frame_p = 1'b0;
reg signed [11:0] ms_dx = 12'sd0, ms_dy = 12'sd0, ms_dz = 12'sd0;
reg [7:0] ms_btn = 8'd0;
reg [7:0] ms_press = 8'd0;   // the buttons pressed since the last read
reg [31:0] io_dat = 32'd0;
// an RPC read: kg_l2_rpc registers the address, then its RAM / register output: rpc_rd is valid two
// clocks after rpc_a
reg rpc_rd_wait = 1'b0, rpc_rd_wait2 = 1'b0;

function signed [11:0] sat_add(input signed [11:0] a, input [7:0] d);
	reg signed [12:0] s;
	begin
		s = { a[11], a } + { {5{d[7]}}, d };
		sat_add = (s > 13'sd2047) ? 12'sd2047 : (s < -13'sd2048) ? -12'sd2048 : s[11:0];
	end
endfunction

always @(posedge clk) begin
	if (cpu_reset) begin
		ay_tap_rd <= 9'd0;
		esp_own <= 1'b0;
		esp_div <= 12'd651;
		sid_tap_rd <= 9'd0;
		sid_active <= 1'b0;
		sid_gain <= 8'd192;
		opl_gain <= 8'd64;
		// a state register: reset it only here, never in the per-cycle strobe defaults
		aud_rate <= AUD_RATE;
	end
	io_ack <= 1'b0;
	pal_we <= 1'b0;
	dbg_uart_wr <= 1'b0;
	rpc_we <= 1'b0;
	snd_wr <= 1'b0;
	midi_wr <= 1'b0;
	esp_rx_ack <= 1'b0;
	esp_tx_wr <= 1'b0;
	spi_wr <= 1'b0;
	spi_cs_wr <= 1'b0;
	spi_div_wr <= 1'b0;
	file_ack <= 1'b0;
	aud_we <= 1'b0;
	aud_stats_clr <= 1'b0;
	ld_cmd_wr <= 1'b0;
	mix_batch_wr <= 1'b0;
	irq_clr <= 1'b0;
	ay_cmd <= 1'b0;
	ay_rst_req <= 1'b0;
	sid_cmd <= 1'b0;
	opl_reg_wr <= 1'b0;
	opl_reg_rst <= 1'b0;
	opl_run_wr <= 1'b0;
	launch_clr <= 1'b0;
	launch_call <= 1'b0;
	if (launch_wait && !clr_req && !clr_busy && !launch_clr) begin
		launch_wait <= 1'b0;
		rpc_a <= 11'h605;
		rpc_wd <= 8'h01;
		rpc_we <= 1'b1;
	end
	if (reset) begin
		halted <= 1'b0;
		launch_wait <= 1'b0;
	end
	// an RPC read: the byte a clock after its address
	rpc_rd_wait2 <= rpc_rd_wait;
	rpc_rd_wait <= 1'b0;
	if (rpc_rd_wait2) begin
		io_ack <= 1'b1;
		io_dat <= { 24'd0, rpc_rd };
	end
	if (cpu_reset) begin
		ay_active <= 1'b0;
		ay_gain <= 8'd64;
		cycles <= 32'd0;
		ms <= 32'd0;
		ms_cnt <= 17'd0;
		us <= 32'd0;
		us_div <= 7'd0;
		/* the IRQ configuration is part of the CPU-visible state: reset it with
		   the CPU so a restarted program cannot inherit an enabled interrupt */
		irq_en <= 1'b0;
		irq_src <= 1'b0;
		irq_div <= 16'd0;
	end else begin
		cycles <= cycles + 32'd1;
		if (ms_cnt == MS_DIV - 17'd1) begin ms_cnt <= 17'd0; ms <= ms + 32'd1; end
		else ms_cnt <= ms_cnt + 17'd1;
		if (us_div == US_DIV - 7'd1) begin us_div <= 7'd0; us <= us + 32'd1; end
		else us_div <= us_div + 7'd1;
	end
	frame_p <= frame_t;
	if (frame_t != frame_p) frames <= frames + 32'd1;
	if (kbd_wr) kbd_n <= kbd_n + 32'd1;
	if (ms_wr) begin
		ms_dx <= sat_add(ms_dx, ms_x);
		ms_dy <= sat_add(ms_dy, ms_y);
		ms_dz <= sat_add(ms_dz, ms_z);
		ms_btn <= ms_b;
		ms_press <= ms_press | ms_b;
	end
	if (reset) begin
		show <= 1'b0;
		fb_sel <= 1'b0;
	end

	if (d_req && d_io && !io_ack && !rpc_rd_wait && !rpc_rd_wait2 && !cpu_reset && io_rpc) begin
		rpc_a <= d_adr[10:0];
		if (d_we) begin
			rpc_wd <= d_dat_o[7:0];
			rpc_we <= 1'b1;
			io_ack <= 1'b1;
		end else
			rpc_rd_wait <= 1'b1;
	end else if (d_req && d_io && !io_ack && !rpc_rd_wait && !rpc_rd_wait2 && !cpu_reset && !io_rpc) begin
		io_ack <= 1'b1;
		if (d_we) begin
			if (HW_MIXER != 0 && io_mix) begin   // 0xE0..0xFC: the mixer's own window (mixer_mmio)
				;                                // mix_cs above writes it on this same edge
			end else if (io_off[11:6] == 6'b000100) begin  // 0x100..0x13c: cache load + HW OPL3
				case (io_off[5:2])
					4'h0: if (HW_MIXER != 0) ld_data_sh <= d_dat_o;
					4'h1: if (HW_MIXER != 0) begin ld_addr_sh <= d_dat_o; ld_cmd_wr <= 1'b1; end
					4'h3: if (HW_MIXER != 0) begin mix_batch_cmd <= d_dat_o[16:0]; mix_batch_wr <= 1'b1; end
					4'h8: begin
						if (d_dat_o[31]) opl_reg_rst <= 1'b1;
						else begin opl_reg_word <= d_dat_o[16:0]; opl_reg_wr <= 1'b1; end
					end
					4'h9: begin
						opl_run_cnt <= d_dat_o[15:0];
						opl_run_nofifo <= d_dat_o[16];
						opl_run_wr <= 1'b1;
					end
					4'ha: opl_gain <= d_dat_o[7:0];
					default: ;
				endcase
			end else if (io_off[11:10] == 2'b01 || io_off[11:10] == 2'b10) begin   // 0x400..0xbfc
				pal_we <= 1'b1;
				pal_wa <= { io_off[11], io_off[9:2] };
				pal_wd <= { d_dat_o[31:28], d_dat_o[23:0] };
			end else if (io_off[7:5] == 3'b100) begin   // 0x80..0x9c: the sound
				snd_wr <= 1'b1;
				snd_ch <= { 1'b0, io_off[4] };
				snd_reg <= io_off[3:2];
				snd_dat <= d_dat_o;
			end else case (io_off[7:0])
				8'h00: begin dbg_uart <= d_dat_o[7:0]; dbg_uart_wr <= 1'b1; end
				8'ha0: begin midi_data <= d_dat_o[7:0]; midi_wr <= 1'b1; end
				8'ha4: begin esp_tx_data <= d_dat_o[7:0]; esp_tx_wr <= 1'b1; end
				8'ha8: begin
					esp_own <= d_dat_o[0];
					if (d_dat_o[15:4] != 12'd0) esp_div <= d_dat_o[15:4];
				end
				8'h04: fb_sel <= d_dat_o[0];
				8'h10: show <= d_dat_o[0];
				8'h18: grad_top <= d_dat_o[23:0];
				8'h20: grad_bot <= d_dat_o[23:0];
				8'h50: begin spi_dat <= d_dat_o[7:0]; spi_wr <= 1'b1; end
				8'h54: begin spi_cs <= d_dat_o[3:0]; spi_cs_wr <= 1'b1; end
				8'h58: begin spi_div <= d_dat_o[15:0]; spi_div_wr <= 1'b1; end
				8'h68: file_ack <= 1'b1;
				8'h70: begin aud_wdat <= d_dat_o; aud_we <= 1'b1; end
				8'h44: aud_rate <= d_dat_o[26:0];
				8'hc0: begin
					ay_addr <= d_dat_o[11:8];
					ay_data <= d_dat_o[7:0];
					ay_chip <= d_dat_o[12];
					ay_cmd <= 1'b1;
					if (d_dat_o[31]) ay_rst_req <= 1'b1;
				end
				8'hc4: begin ay_active <= d_dat_o[0]; ay_gain <= d_dat_o[15:8]; end
				8'hc8: begin sid_addr <= d_dat_o[12:8]; sid_data <= d_dat_o[7:0]; sid_cmd <= 1'b1; end
				8'hcc: begin sid_active <= d_dat_o[0]; sid_gain <= d_dat_o[15:8]; end
				8'h78: aud_stats_clr <= 1'b1;
				8'hb4: begin irq_en <= d_dat_o[0]; irq_src <= d_dat_o[1]; irq_div <= d_dat_o[23:8]; end
				8'hb8: if (d_dat_o[0]) irq_clr <= 1'b1;
				8'h14: begin halted <= 1'b1; show <= 1'b0; launch_clr <= 1'b1; launch_wait <= 1'b1; end
				default: ;
			endcase
		end else if (io_off[11:6] == 6'b000100) begin  // 0x100..0x13c: parallel decode (1 LUT level!)
			case (io_off[5:2])
				4'h0: io_dat <= (HW_MIXER != 0) ? ld_data_sh : 32'd0;
				4'h1: io_dat <= (HW_MIXER != 0) ? ld_addr_sh : 32'd0;
				4'h2: io_dat <= (HW_MIXER != 0) ? { 30'd0, ld_go, mix_ld_rdy } : 32'd0;
				4'h3: io_dat <= (HW_MIXER != 0) ? { 1'b1, 13'd0, mix_batch_stat } : 32'd0;
				4'h4: io_dat <= { mix_avg_r, mix_avg_l };
				4'h5: begin io_dat <= out_tap_q; out_tap_rd <= out_tap_rd + 8'd1; end
				4'h6: io_dat <= { 24'd0, (out_tap_wr - out_tap_rd) };
				4'h7: io_dat <= 32'h5441_5001;
				4'ha: io_dat <= { opl_l, opl_r };
				4'hb: io_dat <= { 14'd0, opl_ready, opl_busy, opl_rem };
				4'hc: io_dat <= 32'h4F50_4C33;
				default: io_dat <= 32'd0;
			endcase
		end else if (HW_MIXER != 0 && io_mix) begin
			io_dat <= mix_rdat;                  // 0xE0..0xFC, mixer_mmio
		end else begin
			case (io_off[7:0])
				8'h04: io_dat <= { 31'd0, fb_shown };
				8'h08: io_dat <= frames;
				8'h0c: io_dat <= cycles;
				8'h1c: io_dat <= ms;
				8'h28: io_dat <= kbd[31:0];
				8'h2c: io_dat <= { 8'd0, kbd[55:32] };
				8'h30: io_dat <= kbd_n;
				8'h34: begin
					io_dat <= { ms_btn | ms_press, ms_dy, ms_dx };
					ms_press <= ms_wr ? ms_b : 8'd0;
					if (ms_wr) begin
						ms_dx <= sat_add(12'sd0, ms_x);
						ms_dy <= sat_add(12'sd0, ms_y);
					end else begin
						ms_dx <= 12'sd0;
						ms_dy <= 12'sd0;
					end
				end
				8'h38: io_dat <= { joy_r, joy_l };
				8'h3c: begin
					io_dat <= { {20{ms_dz[11]}}, ms_dz };
					ms_dz <= ms_wr ? sat_add(12'sd0, ms_z) : 12'sd0;
				end
				8'h40: io_dat <= us;
				8'hb0: io_dat <= { 8'd0, sw };
				8'hb4: io_dat <= { 10'd0, irq_div, 4'd0, irq_src, irq_en };
				8'hb8: io_dat <= { 31'd0, irq_pend };
				8'hd0: begin
					if (ay_tap_rd != ay_tap_wr) begin
						io_dat <= ay_tap[ay_tap_rd];
						ay_tap_rd <= ay_tap_rd + 9'd1;
					end else io_dat <= 32'd0;
				end
				8'hd4: io_dat <= { 31'd0, (ay_tap_rd != ay_tap_wr) };
				8'hd8: begin
					if (sid_tap_rd != sid_tap_wr) begin
						io_dat <= sid_tap[sid_tap_rd];
						sid_tap_rd <= sid_tap_rd + 9'd1;
					end else io_dat <= 32'd0;
				end
				8'hdc: io_dat <= { 23'd0, (sid_tap_wr - sid_tap_rd) }; // how many tap samples are waiting
				8'h8c: io_dat <= { 23'd0, snd_playing[0], 8'd0 };
				8'h9c: io_dat <= { 23'd0, snd_playing[1], 8'd0 };
				8'ha0: io_dat <= { 31'd0, midi_full };
				8'ha4: begin io_dat <= { 23'd0, esp_rx_valid, esp_rx_data }; esp_rx_ack <= esp_rx_valid; end
				8'ha8: io_dat <= { 16'd0, esp_div, 3'd0, esp_own };
				8'h50: io_dat <= { 23'd0, spi_busy, spi_rx };
				8'h54: io_dat <= { 28'd0, spi_cs };
				8'h58: io_dat <= { 16'd0, spi_div };
				8'h60: io_dat <= { 28'd0, file_kind, file_bad, file_ready };
				8'h64: io_dat <= file_size;
				8'h6c: io_dat <= ld_ext;
				8'h74: io_dat <= { 16'd0, aud_free };
				8'hbc: io_dat <= { 31'd0, sdram_ready };
				8'h78: io_dat <= { 16'd0, aud_drop };
				8'h7c: io_dat <= { 16'd0, aud_under };
				8'h44: io_dat <= { 5'd0, aud_rate };
				default: io_dat <= 32'd0;
			endcase
		end
	end

	// the program (kind 0) and the files of the file loader / FL items (kind 1 / 2) go to the SRAM
	// by their own always below (ld_pend / ld_a are shared with the loader owner)
end

// ------------------------------------------------------------------ interrupt source
// b4 bit 0 enable, bit 1 source (0: the 48 kHz audio tick, divided by bits 23..8 of the
// register - 960 gives the 50 Hz tracker tick; 1: the FIFO dropped below IRQ_FIFO_LOW
// free entries). b8 bit 0 is the pending flag of the CPU's external interrupt; the ISR
// clears it by writing 1 there. A set and a clear in the same clock keep the pending flag
// set: an interrupt is never lost.
wire [15:0] aud_free = 16'd8191 - { 3'd0, aud_cnt };
wire [15:0] irq_period = (irq_div == 16'd0) ? 16'd1 : irq_div;

always @(posedge clk) begin
	if (cpu_reset) begin
		irq_pend <= 1'b0;
		irq_cnt <= 16'd0;
	end else begin
		if (irq_clr) irq_pend <= 1'b0;
		if (irq_en) begin
			if (!irq_src) begin
				if (aud_tick) begin
					if ((irq_cnt + 16'd1) >= irq_period) begin
						irq_cnt <= 16'd0;
						irq_pend <= 1'b1;
					end else
						irq_cnt <= irq_cnt + 16'd1;
				end
			end else if (aud_tick && (aud_free < IRQ_FIFO_LOW)) begin
				irq_pend <= 1'b1;
			end
		end else
			irq_cnt <= 16'd0;
	end
end

// ------------------------------------------------------------------ loader: the program and the files

// The file loader and the FL items (LOAD kind 1 / 2) come with the byte offset of the file from 0:
// the bytes are put at FILE_BASE + offset, the size / extension from START (kind 2) are available to
// the CPU at 0x60 / 0x64. A file over FILE_MAX (2.5 MB) sets file_bad; the program (kind 0) goes to
// its address 0 as before.
localparam [21:0] FILE_BASE = 22'h080000;
localparam [21:0] FILE_MAX  = 22'h280000;   // 2.5 MB: the program / heap / stack below 0x80000
reg file_ready = 1'b0, file_bad = 1'b0, file_ack = 1'b0;
reg [1:0] file_kind = 2'd0;
reg [21:0] file_len = 22'd0;
reg [31:0] file_size = 32'd0;

always @(posedge clk) begin
	if (reset) begin
		ld_pend <= 1'b0;
		file_ready <= 1'b0;
		file_bad <= 1'b0;
		file_kind <= 2'd0;
		file_len <= 22'd0;
		file_size <= 32'd0;
	end else begin
		if (file_ack) begin
			file_ready <= 1'b0;
			file_bad <= 1'b0;
		end
		if (ld_start && ld_kind != 2'd0) begin
			file_ready <= 1'b0;
			file_bad <= 1'b0;
			file_kind <= ld_kind;
			file_len <= 22'd0;
			file_size <= (ld_kind == 2'd2) ? ld_size : 32'd0;
		end
		if (ld_wr && !ld_pend) begin
			ld_pend <= 1'b1;
			ld_d <= ld_data;
			if (ld_kind == 2'd0) begin
				ld_a <= ld_addr[21:0];
			end else begin
				if (ld_addr[21:0] < FILE_MAX) ld_a <= FILE_BASE + ld_addr[21:0];
				else begin ld_a <= FILE_BASE; file_bad <= 1'b1; end
				if (file_len < FILE_MAX) file_len <= file_len + 22'd1;
				else file_bad <= 1'b1;
			end
		end
		if (ld_end && ld_kind != 2'd0) begin
			if (file_bad || (ld_kind == 2'd2 && file_size != 32'd0 && file_len != file_size[21:0]))
				file_bad <= 1'b1;
			else begin
				if (!(ld_kind == 2'd2 && file_size != 32'd0))
					file_size <= { 10'd0, file_len };
				file_ready <= 1'b1;
			end
		end
		if (own == O_LD && sr_ack) ld_pend <= 1'b0;
	end
end

// ------------------------------------------------------------------ CPU bus answers

always @(*) begin
	i_ack = (own == O_I) & sr_ack;
	i_dat_i = sr_dat;
	d_ack = ((own == O_D) & sr_ack) | io_ack | sd_ack_m;
	d_dat_i = d_io ? io_dat : (d_sd ? sd_dat_m : sr_dat);
end

endmodule
