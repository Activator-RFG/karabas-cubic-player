`timescale 1ns / 1ps
`default_nettype none
/*
 mixer_with_cache.v - clean synthesis top of the TDM mixer with the sample line
 cache and the SDRAM arbiter (M3b-0/M3b-1).

 The core reads samples through the cache (USE_EXT_SAMPLES=1): the cache holds
 two 16-sample lines per voice in one RAMB16 and fills them with 8-word (32 B)
 SDRAM bursts through the audio master of mixer_sdram_arbiter. The cache's
 read latency is 2 clocks, which matches the core's existing fetch slots, so
 the engine keeps its per-voice clock count (see mixer_tdm_bram.v).

 Ports:
   MMIO        the stage-1 window 0xE0..0xFC (mixer_mmio.v)
   ld_*        the cache's second port: preload 8 words + tag of one line
               (sample loader / tests); ld_ready=0 means hold the request
   cpu_*       the CPU master of the arbiter (the WB side of the SoC): one word
               or an 8-word burst read, single-word writes with cpu_sel
   mem_*       the arbiter's SDRAM master: req + word address, grant, one
               valid/data pulse per returned 32-bit word, plus the write path
               (mem_we/mem_wdata/mem_sel) and the burst type (mem_burst/mem_cti;
               an audio line fill is CTI 010)
   out_*       mixed stereo frame with valid/ready backpressure
   enabled     ctrl_en of 0xF0: 0 after reset, the host turns the mixer on
   busy/frames the engine state and the accepted frame counter
   miss_count/fill_timeout/aud_timeout/cpu_timeout   sticky diagnostics, cleared
               by clr_stats (the SoC drives it from 0xF4 bit0 or its own clear)

 VOICE_AW follows VOICES ($clog2) and is checked at elaboration: the state window
 is STATE_AW = 9, which holds 64 voices x 8 words exactly (32 x 8 is half of it).
 The default is 32 voices: 32 x ~26 clocks = 832 <= 1562 clocks of a 48 kHz frame.

 The cache write port, the sample-load port, does not touch the SDRAM path.
*/
module mixer_with_cache #(
	parameter VOICES          = 32,
	parameter VOICE_AW        = (VOICES <= 1) ? 1 : $clog2(VOICES),
	parameter STATE_AW        = 9,
	parameter AW              = 24,     // sample address bits
	parameter CACHE_LAT       = 2,      // core fetch latency; mixer_line_cache is 2
	parameter PREFETCH_AHEAD  = 8,
	parameter FILL_TIMEOUT    = 1024,
	parameter BURST           = 8,      // words of one line = one CTI 010 burst
	parameter BURST_CLOCKS    = 28,     // real clocks of one BURST on player_sdram
	parameter CPU_MAX_STALL   = 256,    // clocks a CPU request may wait
	parameter WATCHDOG_CLOCKS = 2048
) (
	input  wire clk,
	input  wire reset,
	input  wire tick,

	/* MMIO 0xE0..0xFC */
	input  wire sel,
	input  wire we,
	input  wire [2:0] addr,
	input  wire [31:0] wdat,
	output wire [31:0] rdat,

	/* cache load port */
	input  wire ld_we,
	input  wire [VOICE_AW-1:0] ld_voice,
	input  wire ld_slot,
	input  wire [2:0] ld_word,
	input  wire [31:0] ld_wdata,
	input  wire ld_tag_we,
	input  wire [AW-6:0] ld_tag,
	input  wire ld_valid,
	output wire ld_ready,

	/* status and control */
	input  wire clr_stats,
	output wire [15:0] miss_count,
	output wire fill_timeout,          // sticky: a fill was aborted
	output wire aud_timeout,           // sticky: an audio burst was aborted
	output wire cpu_timeout,           // sticky: a CPU transaction was aborted
	output wire cpu_timeout_pulse,     // the raw abort pulse (the SoC acks the CPU with it)
	output wire enabled,               // ctrl_en, 0 after reset
	output wire freeze,                // ctrl_freeze (MIX_CTRL bit 2): hold engine idle for atomic commits

	/* CPU master of the arbiter */
	input  wire cpu_req,
	input  wire cpu_we,
	input  wire cpu_burst,
	input  wire [AW-2:0] cpu_addr,
	input  wire [31:0] cpu_wdata,
	input  wire [3:0] cpu_sel,         // byte select of a write (sb/sh)
	output wire cpu_grant,
	output wire [31:0] cpu_rdata,
	output wire cpu_rvalid,
	output wire cpu_reject,

	/* SDRAM master */
	output wire mem_req,
	output wire mem_we,
	output wire [AW-2:0] mem_addr,
	output wire [31:0] mem_wdata,
	output wire [3:0] mem_sel,
	output wire mem_burst,
	output wire [2:0] mem_cti,
	input  wire mem_grant,
	input  wire mem_valid,
	input  wire [31:0] mem_rdata,

	/* mixed output */
	output wire signed [15:0] out_l,
	output wire signed [15:0] out_r,
	output wire out_valid,
	input  wire out_ready,
	output wire busy,
	output wire [31:0] frames,
	output wire [15:0] dropped
);
	/* VOICES must be exactly 1 << VOICE_AW (the state index is {voice, word[2:0]}) */
	generate
	if (VOICES != (1 << VOICE_AW)) begin : g_voice_aw_bad
		/* an unresolved module is an elaboration error in every flow */
		ERROR_VOICE_AW_must_be_clog2_of_VOICES u_bad ();
	end
	endgenerate

	/* core <-> cache */
	wire c_req, c_bwd, c_valid, c_hold_clr;
	wire [VOICE_AW-1:0] c_voice, c_hold_v;
	wire [AW-1:0] c_addr, c_len, c_loop_s, c_loop_e;
	wire [15:0] c_data;

	/* cache <-> arbiter (audio master) */
	wire a_req, a_grant, a_rvalid;
	wire [AW-2:0] a_addr;
	wire [31:0] a_rdata;

	/* arbiter <-> SDRAM */
	wire arb_mem_req, arb_mem_we, arb_mem_burst;
	wire [AW-2:0] arb_mem_addr;
	wire [31:0] arb_mem_wdata;
	wire [3:0] arb_mem_sel;
	wire [2:0] arb_mem_cti;

	/* watchdog pulses -> sticky status */
	wire ft_pulse, at_pulse, ct_pulse;
	wire mmio_clr;
	wire clr_all = clr_stats | mmio_clr;
	reg  ft_st, at_st, ct_st;

	mixer_mmio #(
		.VOICES(VOICES), .SAMPLE_AW(10), .STATE_AW(STATE_AW),
		.VOICE_AW(VOICE_AW), .USE_EXT_SAMPLES(1), .EXT_AW(AW),
		.CACHE_LAT(CACHE_LAT)
	) u_mmio (
		.clk(clk), .reset(reset), .tick(tick),
		.sel(sel), .we(we), .addr(addr), .wdat(wdat), .rdat(rdat),
		.smp_we(1'b0), .smp_addr(10'd0), .smp_data(16'd0),
		.fill_timeout(fill_timeout), .aud_timeout(aud_timeout),
		.cpu_timeout(cpu_timeout), .enabled(enabled), .freeze(freeze), .clr_stats(mmio_clr),
		.cs_req(c_req), .cs_voice(c_voice), .cs_addr(c_addr),
		.cs_bwd(c_bwd), .cs_len(c_len), .cs_loop_s(c_loop_s),
		.cs_loop_e(c_loop_e), .cs_data(c_data), .cs_valid(c_valid),
		.hold_clr_we(c_hold_clr), .hold_clr_voice(c_hold_v),
		.out_l(out_l), .out_r(out_r), .out_valid(out_valid),
		.out_ready(out_ready), .busy(busy), .frames(frames),
		.dropped(dropped)
	);

	mixer_line_cache #(
		.VOICES(VOICES), .VOICE_AW(VOICE_AW), .AW(AW),
		.PREFETCH_AHEAD(PREFETCH_AHEAD), .FILL_TIMEOUT(FILL_TIMEOUT)
	) u_cache (
		.clk(clk), .reset(reset),
		.req(c_req), .voice(c_voice), .addr(c_addr), .bwd(c_bwd),
		.smp_len(c_len), .loop_s(c_loop_s), .loop_e(c_loop_e),
		.data(c_data), .valid(c_valid),
		.hold_clr_we(c_hold_clr), .hold_clr_voice(c_hold_v),
		.mem_req(a_req), .mem_addr(a_addr), .mem_grant(a_grant),
		.mem_valid(a_rvalid), .mem_data(a_rdata),
		.fill_timeout(ft_pulse),
		.ld_we(ld_we), .ld_voice(ld_voice), .ld_slot(ld_slot),
		.ld_word(ld_word), .ld_wdata(ld_wdata), .ld_tag_we(ld_tag_we),
		.ld_tag(ld_tag), .ld_valid(ld_valid), .ld_ready(ld_ready),
		.clr_stats(clr_all), .miss_count(miss_count)
	);

	mixer_sdram_arbiter #(
		.ADDR_W(AW-1), .BURST(BURST), .BURST_CLOCKS(BURST_CLOCKS),
		.CPU_MAX_STALL(CPU_MAX_STALL), .WATCHDOG_CLOCKS(WATCHDOG_CLOCKS)
	) u_arb (
		.clk(clk), .reset(reset),
		.cpu_req(cpu_req), .cpu_we(cpu_we), .cpu_burst(cpu_burst),
		.cpu_addr(cpu_addr), .cpu_wdata(cpu_wdata), .cpu_sel(cpu_sel),
		.cpu_grant(cpu_grant), .cpu_rdata(cpu_rdata), .cpu_rvalid(cpu_rvalid),
		.cpu_reject(cpu_reject), .cpu_timeout(ct_pulse),
		.aud_req(a_req), .aud_addr(a_addr), .aud_grant(a_grant),
		.aud_rdata(a_rdata), .aud_rvalid(a_rvalid),
		.aud_timeout(at_pulse),
		.mem_req(arb_mem_req), .mem_we(arb_mem_we),
		.mem_addr(arb_mem_addr), .mem_wdata(arb_mem_wdata),
		.mem_sel(arb_mem_sel), .mem_burst(arb_mem_burst),
		.mem_cti(arb_mem_cti), .mem_grant(mem_grant),
		.mem_valid(mem_valid), .mem_rdata(mem_rdata), .busy()
	);

	/* the sticky watchdog bits: one clock is enough to lose a frame or hang a
	   fill, and a polled register is cheaper than a counter */
	always @(posedge clk) begin
		if (reset || clr_all) begin
			ft_st <= 1'b0;
			at_st <= 1'b0;
			ct_st <= 1'b0;
		end else begin
			if (ft_pulse) ft_st <= 1'b1;
			if (at_pulse) at_st <= 1'b1;
			if (ct_pulse) ct_st <= 1'b1;
		end
	end

	assign fill_timeout      = ft_st;
	assign aud_timeout       = at_st;
	assign cpu_timeout       = ct_st;
	assign cpu_timeout_pulse = ct_pulse;

	assign mem_req   = arb_mem_req;
	assign mem_we    = arb_mem_we;
	assign mem_addr  = arb_mem_addr;
	assign mem_wdata = arb_mem_wdata;
	assign mem_sel   = arb_mem_sel;
	assign mem_burst = arb_mem_burst;
	assign mem_cti   = arb_mem_cti;
endmodule
