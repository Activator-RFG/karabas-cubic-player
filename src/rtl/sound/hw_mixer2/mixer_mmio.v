`timescale 1ns / 1ps
`default_nettype none
/*
 mixer_mmio.v - register window of the TDM mixer (the stage-1 map).

   0 0xE0 W voice/word index (STATE_AW bits), R the index
   1 0xE4 W shadow data,               R the shadow
   2 0xE8 R status: bit0 busy, bit1 pending, bit2 done (selected voice),
                    bit3 commit_lost (sticky, cleared by 0xF4),
                    bit4 fill_timeout (sticky), bit5 aud_timeout (sticky),
                    bit6 cpu_timeout (sticky) - the three cleared by 0xF4 too,
                    bit7 clear_busy (the reset/disable scan is clearing W4),
                    bits 23:8 dropped
   3 0xEC W commit (write 1): copy the shadow to the state word when the engine is idle,
                              R bit0 commit pending
   4 0xF0 W ctrl: bit0 enable (0 mutes the output; 0 after reset, the host enables it)
   5 0xF4 W engine: bit0 clears frames/dropped, commit_lost and the sticky timeouts
   6 0xF8 R live position of the selected voice (word 0 of the state)
   7 0xFC R accepted frames

 The live pos/flags use the voice part of the index (idx >> 3), i.e. the read
 reflects the voice whose word 0..7 is currently addressed.

 ctrl_en is 0 after reset: the voice state lives in BRAM, which reset does not
 clear, so a muted mixer cannot play stale voices or mix into the shared audio
 FIFO until the host has committed the state and enabled it. `enabled` follows
 ctrl_en, so the SoC can keep the engine ticks and the FIFO writes off while it
 is 0 (the player of today stays exactly as it is).

 M3b-1b, guaranteed mute: after reset (once reset is deasserted and the engine is
 idle) and on every 1 -> 0 of ctrl_en the register file scans all voices and
 writes word 4 = 0, i.e. clears len/flags/active. The scan takes one voice per
 idle window (it never clobbers a frame in progress) and `enabled` stays 0 while
 it runs, so no stale voice can start. A commit that arrives during the scan stays
 in the pending slot and is applied after it (a second one may overwrite it,
 commit_lost then says so). Status bit 7 (0xE8) reports the scan, and the host
 must wait for it before committing a fresh voice table. A 0->1 of ctrl_en does
 not clear (the host commits the state first and then enables it).

 clr_stats (0xF4 bit0) is also driven out: the cache's miss counter and the sticky
 watchdog bits of the cache and the SDRAM arbiter are cleared by the same write.

 Every commit goes through the one-entry pending slot and captures idx/shadow at the
 commit, never the live registers. It is applied in the cycle after the engine goes
 idle; the engine registers the state address one cycle later and samples the RAM on
 the following edge, so the next frame always reads the committed word. The CPU polls
 bit1 of the status (or bit0 of 0xEC) before reusing the shadow. A commit that arrives
 while the slot still holds an unapplied word overwrites it; commit_lost (bit3) is
 sticky until 0xF4 so the host can detect the lost update.
*/
module mixer_mmio #(
	parameter VOICES          = 32,
	parameter SAMPLE_AW       = 10,
	parameter STATE_AW        = 9,
	parameter VOICE_AW        = (VOICES <= 1) ? 1 : $clog2(VOICES),
	parameter USE_EXT_SAMPLES = 0,
	parameter EXT_AW          = 24,
	parameter CACHE_LAT       = 2
) (
	input  wire clk,
	input  wire reset,
	input  wire tick,

	input  wire sel,
	input  wire we,
	input  wire [2:0] addr,
	input  wire [31:0] wdat,
	output reg  [31:0] rdat,

	input  wire smp_we,
	input  wire [SAMPLE_AW-1:0] smp_addr,
	input  wire [15:0] smp_data,

	/* sticky watchdog status of the cache and the arbiter (bits 4..6 of 0xE8) */
	input  wire fill_timeout,
	input  wire aud_timeout,
	input  wire cpu_timeout,

	/* control state for the SoC: 0 = muted, no ticks and no FIFO writes */
	output wire enabled,
	output wire freeze,
	output wire clr_stats,

	/* line-cache read port, forwarded from the core (USE_EXT_SAMPLES=1) */
	output wire cs_req,
	output wire [VOICE_AW-1:0] cs_voice,
	output wire [EXT_AW-1:0] cs_addr,
	output wire cs_bwd,
	output wire [EXT_AW-1:0] cs_len,
	output wire [EXT_AW-1:0] cs_loop_s,
	output wire [EXT_AW-1:0] cs_loop_e,
	input  wire [15:0] cs_data,
	input  wire cs_valid,
	output wire hold_clr_we,
	output wire [VOICE_AW-1:0] hold_clr_voice,

	output wire signed [15:0] out_l,
	output wire signed [15:0] out_r,
	output wire out_valid,
	input  wire out_ready,
	output wire busy,
	output wire [31:0] frames,
	output wire [15:0] dropped
);
	reg [STATE_AW-1:0] idx;
	reg [31:0] shadow;
	reg pending;
	reg commit_lost;
	reg [STATE_AW-1:0] idx_pend;
	reg [31:0] shadow_pend;
	reg ctrl_en;
	reg ctrl_freeze;
	reg eng_clr;

	/* M3b-1b: clear the stale voice table (word 4 of every voice). */
	reg                scan;
	reg [VOICE_AW-1:0] scan_v;

	assign enabled   = ctrl_en && !scan;
	assign freeze    = ctrl_freeze;
	assign clr_stats = eng_clr;

	reg cfg_we;
	reg [STATE_AW-1:0] cfg_addr;
	reg [31:0] cfg_data;

	wire core_busy;
	wire [31:0] core_frames;
	wire [15:0] core_dropped;
	wire signed [15:0] core_l, core_r;
	wire core_valid;
	wire [31:0] core_live_pos;
	wire [3:0] core_live_flags;

	/* live reads address the voice that owns the selected state word */
	wire [STATE_AW-1:0] live_pos_addr   = {idx[STATE_AW-1:3], 3'b000};
	wire [STATE_AW-1:0] live_flags_addr = {idx[STATE_AW-1:3], 3'b100};

	mixer_tdm_bram #(
		.VOICES(VOICES), .SAMPLE_AW(SAMPLE_AW), .STATE_AW(STATE_AW),
		.VOICE_AW(VOICE_AW), .USE_EXT_SAMPLES(USE_EXT_SAMPLES),
		.EXT_AW(EXT_AW), .CACHE_LAT(CACHE_LAT)
	) core (
		.clk(clk), .reset(reset), .tick(tick),
		.cfg_we(cfg_we), .cfg_addr(cfg_addr), .cfg_data(cfg_data),
		.smp_we(smp_we), .smp_addr(smp_addr), .smp_data(smp_data),
		.cs_req(cs_req), .cs_voice(cs_voice), .cs_addr(cs_addr),
		.cs_bwd(cs_bwd), .cs_len(cs_len), .cs_loop_s(cs_loop_s),
		.cs_loop_e(cs_loop_e), .cs_data(cs_data), .cs_valid(cs_valid),
		.hold_clr_we(hold_clr_we), .hold_clr_voice(hold_clr_voice),
		.live_pos_addr(live_pos_addr), .live_flags_addr(live_flags_addr),
		.live_pos(core_live_pos), .live_flags(core_live_flags),
		.clr_stats(eng_clr),
		.out_l(core_l), .out_r(core_r), .out_valid(core_valid),
		.out_ready(out_ready), .frames(core_frames), .busy(core_busy),
		.dropped(core_dropped)
	);

	assign busy = core_busy;
	assign frames = core_frames;
	assign dropped = core_dropped;
	assign out_l = ctrl_en ? core_l : 16'sd0;
	assign out_r = ctrl_en ? core_r : 16'sd0;
	assign out_valid = core_valid;


	always @(posedge clk) begin
		cfg_we <= 1'b0;
		eng_clr <= 1'b0;
		if (reset) begin
			idx <= 0;
			shadow <= 0;
			pending <= 0;
			commit_lost <= 0;
			idx_pend <= 0;
			shadow_pend <= 0;
			ctrl_en <= 1'b0;
			ctrl_freeze <= 1'b0;
			scan <= 1'b1;            /* the BRAM is not reset: wipe word 4 first */
			scan_v <= 0;
		end else begin
			if (sel && we) begin
				case (addr)
					3'd0: idx <= wdat[STATE_AW-1:0];
					3'd1: shadow <= wdat;
					3'd3: begin
						/* capture now; the engine state is written by the slot below.
						   A commit that finds the slot still full loses the old word. */
						if (pending && core_busy) commit_lost <= 1'b1;
						pending <= 1'b1;
						idx_pend <= idx;
						shadow_pend <= shadow;
					end
					3'd4: begin
						ctrl_en <= wdat[0];
						ctrl_freeze <= wdat[2] && wdat[0];
						/* 1 -> 0: the mixer is muted from now on, wipe the voice table
						   so that a later enable cannot resurrect a stale voice */
						if (ctrl_en && !wdat[0]) begin
							scan <= 1'b1;
							scan_v <= 0;
							pending <= 1'b0;
						end
					end
					3'd5: begin
						eng_clr <= 1'b1;
						commit_lost <= 1'b0;
					end
					default: ;
				endcase
			end

			if (scan) begin
				/* one word per idle window: never clobber a frame in progress; a
				   commit that arrives now stays pending (and may be lost if the
				   host ignores bit 7, commit_lost then says so) */
				if (!core_busy) begin
					cfg_we <= 1'b1;
					cfg_addr <= {scan_v, 3'b100};
					cfg_data <= 32'd0;
					if (scan_v == VOICES - 1) scan <= 1'b0;
					else scan_v <= scan_v + 1'b1;
				end
			end else if (pending && !core_busy) begin
				cfg_we <= 1'b1;
				cfg_addr <= idx_pend;      /* the values captured at the commit, not the live ones */
				cfg_data <= shadow_pend;
				/* a commit in this very cycle refills the slot, it must not be lost */
				pending <= (sel && we && (addr == 3'd3));
			end
		end
	end

	always @(*) begin
		case (addr)
			3'd0: rdat = idx;
			3'd1: rdat = shadow;
			3'd2: rdat = {8'd0, core_dropped, scan, cpu_timeout, aud_timeout,
			              fill_timeout, commit_lost,
			              core_live_flags[3], pending, core_busy};
			3'd3: rdat = {31'd0, pending};
			3'd4: rdat = {29'd0, ctrl_freeze, 1'b0, ctrl_en};
			3'd5: rdat = 32'd0;
			3'd6: rdat = core_live_pos;
			default: rdat = core_frames;
		endcase
	end
endmodule
