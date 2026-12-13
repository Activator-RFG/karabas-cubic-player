`timescale 1ns / 1ps
`default_nettype none
/*
 mixer_line_cache.v - two-line sample cache of the TDM mixer (M3a).

 32 voices x 2 lines x 16 samples x 16 bit = 2 KB (one RAMB16). A line is
 16 samples = 32 B = 8 words of 32 bit: exactly one CTI 010 (incrementing)
 burst of player_sdram. The line number is addr >> 4: the slot is addr[4], the
 tag is addr[AW-1:5] (the upper bits of the address), plus a valid bit.

 Storage (M3b-1 area pass): the line data is one RAMB16 (kg_sdpram); the tags
 and the hold-last samples are distributed RAM, not registers. The tags are two
 separate arrays (one per slot), each a single-write/single-read 32x19 LUTRAM
 (one LUT6 per bit): both slots are readable in the same cycle, so the demand
 compare and the neighbour-line compare need no second read port and no extra
 pipeline stage. Valid bits (32+32) and the hold RAM (32x16, one write, one
 asynchronous read) are also LUTRAM/registers of a few LUTs each. A single write
 source per array (fill end or the loader, muxed outside) is what lets XST infer
 LUTRAM instead of 1216 flip-flops and two 64-to-1 read muxes (~3.4k LUT).

 Read port: one 16-bit sample per request. The line RAM is an explicit block RAM
 (kg_sdpram, 512x32 = one RAMB16, one write port and one synchronous read), so
 data/valid appear two clocks after the request: the BRAM output register, then
 the output register of the pipeline. A miss returns the last sample that hit for
 that voice (hold-last, no silence and no click) and clears valid. A demand miss
 is counted once per line fill, not once per s0/s1 request: the second request of
 the same line finds the fill already in flight (cur/pending) and adds nothing,
 and prefetch fills are not misses. clr_stats clears the counter.

 Prefetch: when a read is within PREFETCH_AHEAD samples of the end of its line
 (or of the start, when bwd=1) and the neighbouring line is absent, its burst
 is queued. One burst is in flight at a time, one more request waits in the
 pending slot; a demand miss replaces a queued prefetch, so a jump is repaired
 before a look-ahead. The neighbour line is never prefetched past the end of
 the sample (smp_len) or outside the loop (loop_s/loop_e), and never wraps at
 the top of the address space.

 The second port writes 8 32-bit words and the tag directly: it loads the cache
 before the SDRAM path exists and serves the tests. ld_ready is low while a fill
 owns the line RAM (or is about to start); the loader must hold ld_we/ld_tag_we
 until ld_ready is high, so no load is lost. The fill and the loader share the
 single write port of the BRAM through a mux outside the RAM instance (two write
 sources in one always block kept XST from mapping the array to BRAM).

 Fill watchdog: if the arbiter/memory does not grant the burst or does not
 return a word within FILL_TIMEOUT clocks, the fill is aborted (the line stays
 invalid) and fill_timeout pulses, so the engine/CPU cannot hang.

 In the default configuration addr is a 24-bit sample address, so mem_addr is a
 23-bit word address of the 32 MB SDRAM. A 32-byte line never crosses a row
 boundary used by player_sdram (a[9:2]).
*/
module mixer_line_cache #(
	parameter VOICES = 32,
	parameter VOICE_AW = (VOICES <= 1) ? 1 : $clog2(VOICES),          // VOICES must be 1 << VOICE_AW
	parameter AW = 24,               // sample address bits (16-bit samples)
	parameter PREFETCH_AHEAD = 8,    // samples of runway before a line boundary (1..16)
	parameter FILL_TIMEOUT = 1024    // clocks without grant/valid before abort
) (
	input  wire clk,
	input  wire reset,

	/* engine read port: req, voice, addr -> data, valid two clocks later */
	input  wire req,
	input  wire [VOICE_AW-1:0] voice,
	input  wire [AW-1:0] addr,
	input  wire bwd,                 // the address walks backwards: prefetch the previous line
	/* sample bounds of this voice, for the prefetch guard; smp_len = 0 means
	   "no limit", loop_e > loop_s enables the loop bounds */
	input  wire [AW-1:0] smp_len,
	input  wire [AW-1:0] loop_s,
	input  wire [AW-1:0] loop_e,
	output wire [15:0] data,
	output wire valid,               // 1 = hit; 0 = miss, data holds the last valid sample

	/* SDRAM fill port: one 8x32 burst per line, word address */
	output reg  mem_req,
	output reg  [AW-2:0] mem_addr,
	input  wire mem_grant,
	input  wire mem_valid,
	input  wire [31:0] mem_data,
	output reg  fill_timeout,        // one-clock pulse: a fill was aborted

	/* second port: load/test; ld_ready=0 means hold the request */
	input  wire ld_we,
	input  wire [VOICE_AW-1:0] ld_voice,
	input  wire ld_slot,
	input  wire [2:0] ld_word,
	input  wire [31:0] ld_wdata,
	input  wire ld_tag_we,
	input  wire [AW-6:0] ld_tag,
	input  wire ld_valid,
	output wire ld_ready,

	input  wire clr_stats,
	output reg  [15:0] miss_count
);
	localparam TAG_W = AW - 5;       // addr[AW-1:5]
	localparam LINE_WORDS = 8;       // 16 samples = 8 words of 32 bit
	localparam [AW-1:0] ADDR_MAX = {AW{1'b1}};

	// ---- line and tag storage ----------------------------------------------
	wire [VOICE_AW+3:0] raddr = {voice, addr[4], addr[3:1]};
	wire [31:0] line_q;

	/* {voice, slot, word[2:0]}, 8 words of two samples per line: 512x32, one
	   RAMB16. The explicit kg_sdpram keeps the array out of LUTRAM (an inferred
	   array with two write sources and a registered asynchronous read became
	   27k LUTs and 0 BRAM); its write port is shared by the fill and the loader
	   with the mux outside the instance (fill_we/waddr/wdata are assigned below,
	   where the fill state is declared). */
	wire fill_we;
	wire ld_ram_we;
	wire [VOICE_AW+3:0] waddr;
	wire [31:0] wdata;

	kg_sdpram #(.DW(32), .AW(VOICE_AW+4)) line_ram (
		.clka(clk), .wea(fill_we || ld_ram_we), .addra(waddr), .dina(wdata),
		.clkb(clk), .enb(req), .addrb(raddr), .doutb(line_q)
	);

	/* one tag array per slot: each is a single-write, single-read 32x19
	   distributed RAM (one LUT6 per bit), so both slots are readable in the
	   same cycle without a second read port and without a pipeline stage */
	(* ram_style = "distributed" *) reg [TAG_W-1:0] tag_ram0 [0:VOICES-1];
	(* ram_style = "distributed" *) reg [TAG_W-1:0] tag_ram1 [0:VOICES-1];
	reg [VOICES-1:0] valid0, valid1;

	wire [TAG_W-1:0] req_tag = addr[AW-1:5];
	wire req_slot = addr[4];
	wire [TAG_W-1:0] tag0_q = tag_ram0[voice];
	wire [TAG_W-1:0] tag1_q = tag_ram1[voice];
	wire [TAG_W-1:0] tag_q = req_slot ? tag1_q : tag0_q;
	wire req_valid = req_slot ? valid1[voice] : valid0[voice];
	wire hit = req_valid && (tag_q == req_tag);

	// ---- read pipeline: BRAM output register + output register, two clocks --
	reg s1_hit, s1_half;
	reg [VOICE_AW-1:0] s1_voice;
	reg s2_hit, s2_half;
	reg [VOICE_AW-1:0] s2_voice;
	reg [31:0] s2_data;
	/* hold-last sample per voice: distributed RAM (no reset, zero at power-up and
	   in simulation via the initial block), one write and one asynchronous read.
	   A reset on a running system cannot clear the RAM itself; hold_seen makes
	   the read return 0 until the voice has hit once after the reset, which is
	   exactly the old "reset clears hold" behaviour. */
	(* ram_style = "distributed" *) reg [15:0] hold_ram [0:VOICES-1];
	reg [VOICES-1:0] hold_seen;
	integer hi;
	initial begin
		for (hi = 0; hi < VOICES; hi = hi + 1) hold_ram[hi] = 16'd0;
	end
	wire hold_we = s2_hit;
	wire [VOICE_AW-1:0] hold_waddr = s2_voice;
	wire [15:0] hold_wdata = s2_half ? s2_data[31:16] : s2_data[15:0];
	always @(posedge clk) begin
		if (hold_we) hold_ram[hold_waddr] <= hold_wdata;
		if (reset) hold_seen <= 0;
		else if (hold_we) hold_seen[hold_waddr] <= 1'b1;
	end

	wire [15:0] hit_sample = s2_half ? s2_data[31:16] : s2_data[15:0];
	wire [15:0] hold_q = hold_seen[s2_voice] ? hold_ram[s2_voice] : 16'd0;

	assign data  = s2_hit ? hit_sample : hold_q;
	assign valid = s2_hit;

	always @(posedge clk) begin
		if (reset) begin
			s1_hit <= 1'b0;
			s1_half <= 1'b0;
			s1_voice <= 0;
			s2_hit <= 1'b0;
			s2_half <= 1'b0;
			s2_voice <= 0;
			s2_data <= 32'd0;
		end else begin
			s1_hit <= req && hit;
			s1_half <= addr[0];
			s1_voice <= voice;
			s2_hit <= s1_hit;
			s2_half <= s1_half;
			s2_voice <= s1_voice;
			s2_data <= line_q;               // kg_sdpram output register (1 clock)
		end
	end

	// ---- prefetch decision -------------------------------------------------
	wire [AW-1:0] line_base = {addr[AW-1:4], 4'b0000};
	wire [AW-1:0] nb_addr = bwd ? (line_base - 16) : (line_base + 16);
	wire pf_loop = (loop_e > loop_s);
	wire [AW-1:0] pf_lo = pf_loop ? loop_s : {AW{1'b0}};
	/* the prefetch never crosses either the sample end or the loop end */
	wire [AW-1:0] pf_end = (pf_loop && ((smp_len == 0) || (loop_e < smp_len)))
	                     ? loop_e : smp_len;
	wire pf_end_known = (smp_len != 0) || pf_loop;
	wire [AW:0] nb_last = {1'b0, nb_addr} + {{(AW-4){1'b0}}, 4'd15};
	/* the neighbouring line must be complete: forward it must end before the
	   sample/loop end (this is exactly addr <= (1<<AW)-17 for the last line),
	   backward it must start at/after the loop start */
	wire pf_fwd_ok = (addr <= (ADDR_MAX - 16)) &&
	                 (!pf_end_known || (nb_last < {1'b0, pf_end}));
	wire pf_bwd_ok = (line_base >= 16) && (nb_addr >= pf_lo);
	wire nb_ok = bwd ? pf_bwd_ok : pf_fwd_ok;

	wire [TAG_W-1:0] nb_tag = nb_addr[AW-1:5];
	wire nb_slot = nb_addr[4];
	wire [TAG_W-1:0] nb_q = nb_slot ? tag1_q : tag0_q;
	wire nb_valid = nb_slot ? valid1[voice] : valid0[voice];
	wire nb_present = nb_valid && (nb_q == nb_tag);
	wire nb_ofs_ok = bwd ? (addr[3:0] < PREFETCH_AHEAD)
	                     : (addr[3:0] >= (16 - PREFETCH_AHEAD));
	wire prefetch = req && hit && nb_ok && nb_ofs_ok && !nb_present;

	// ---- fill engine: one burst of 8 words in flight, one pending slot ----
	localparam [1:0] F_IDLE = 2'd0, F_REQ = 2'd1, F_DATA = 2'd2;

	reg [1:0] fst;
	reg p_valid;
	reg p_demand;
	reg [VOICE_AW-1:0] p_voice;
	reg p_slot;
	reg [TAG_W-1:0] p_tag;

	reg [VOICE_AW-1:0] f_voice;
	reg f_slot;
	reg [TAG_W-1:0] f_tag;
	reg [2:0] f_word;
	reg [15:0] f_timer;

	wire popped = (fst == F_IDLE) && p_valid;

	/* a miss is a line, not a request: count the start of a demand fill only
	   (prefetch fills and the second s0/s1 request of the same line add nothing) */
	wire demand_fill = popped && p_demand;

	/* the load port may write only when no fill owns the RAM and none starts
	   in this cycle, so ld_we/ld_tag_we are never silently dropped */
	assign ld_ready = (fst == F_IDLE) && !p_valid;

	/* one write port for the fill and the loader (see "line and tag storage") */
	assign fill_we = (fst == F_DATA) && mem_valid;

	/* tag write port: the fill end or the loader, one source per slot array, so
	   each array keeps a single write port and XST infers distributed RAM */
	wire fill_tag_we = (fst == F_DATA) && mem_valid && (f_word == 3'd7);
	wire tag_we = fill_tag_we || (ld_tag_we && ld_ready);
	wire [VOICE_AW-1:0] tag_wvoice = fill_tag_we ? f_voice : ld_voice;
	wire [TAG_W-1:0] tag_wdata = fill_tag_we ? f_tag : ld_tag;
	wire tag_wvalid = fill_tag_we ? 1'b1 : ld_valid;
	wire tag_wslot = fill_tag_we ? f_slot : ld_slot;
	assign ld_ram_we = ld_we && ld_ready;
	assign waddr = fill_we ? {f_voice, f_slot, f_word}
	                       : {ld_voice, ld_slot, ld_word};
	assign wdata = fill_we ? mem_data : ld_wdata;

	wire cur_is_req = (fst != F_IDLE) && (f_voice == voice) &&
	                  (f_slot == req_slot) && (f_tag == req_tag);
	wire pend_is_req = p_valid && (p_voice == voice) &&
	                   (p_slot == req_slot) && (p_tag == req_tag);
	wire cur_is_nb = (fst != F_IDLE) && (f_voice == voice) &&
	                 (f_slot == nb_slot) && (f_tag == nb_tag);
	wire pend_is_nb = p_valid && (p_voice == voice) &&
	                  (p_slot == nb_slot) && (p_tag == nb_tag);

	always @(posedge clk) begin
		if (reset) begin
			fst <= F_IDLE;
			mem_req <= 1'b0;
			mem_addr <= 0;
			fill_timeout <= 1'b0;
			p_valid <= 1'b0;
			p_demand <= 1'b0;
			p_voice <= 0;
			p_slot <= 1'b0;
			p_tag <= 0;
			f_voice <= 0;
			f_slot <= 1'b0;
			f_tag <= 0;
			f_word <= 3'd0;
			f_timer <= 16'd0;
			miss_count <= 16'd0;
			valid0 <= 0;
			valid1 <= 0;
		end else begin
			fill_timeout <= 1'b0;

			case (fst)
				F_IDLE: begin
					f_timer <= 16'd0;
					if (p_valid) begin
						f_voice <= p_voice;
						f_slot <= p_slot;
						f_tag <= p_tag;
						f_word <= 3'd0;
						mem_addr <= {p_tag, p_slot, 3'b000};
						mem_req <= 1'b1;
						p_valid <= 1'b0;
						fst <= F_REQ;
					end
				end

				F_REQ: if (mem_grant) begin
					mem_req <= 1'b0;
					f_word <= 3'd0;
					f_timer <= 16'd0;
					fst <= F_DATA;
				end else if (f_timer >= (FILL_TIMEOUT - 1)) begin
					mem_req <= 1'b0;
					f_timer <= 16'd0;
					fst <= F_IDLE;
					fill_timeout <= 1'b1;
				end else
					f_timer <= f_timer + 1'b1;

				F_DATA: if (mem_valid) begin
					f_timer <= 16'd0;
					if (f_word == 3'd7)
						fst <= F_IDLE;
					else
						f_word <= f_word + 3'd1;
				end else if (f_timer >= (FILL_TIMEOUT - 1)) begin
					mem_req <= 1'b0;
					f_timer <= 16'd0;
					fst <= F_IDLE;
					fill_timeout <= 1'b1;
				end else
					f_timer <= f_timer + 1'b1;

				default: fst <= F_IDLE;
			endcase

			/* a fill starts by killing the valid bit: no stale hit while the
			   8 words are being overwritten (the tag is written at the end) */
			if (popped) begin
				if (p_slot) valid1[p_voice] <= 1'b0;
				else        valid0[p_voice] <= 1'b0;
			end

			/* tag/valid: written when the last word of the burst lands */
			if (tag_we) begin
				if (tag_wslot) begin
					tag_ram1[tag_wvoice] <= tag_wdata;
					valid1[tag_wvoice] <= tag_wvalid;
				end else begin
					tag_ram0[tag_wvoice] <= tag_wdata;
					valid0[tag_wvoice] <= tag_wvalid;
				end
			end

			/* enqueue: a demand miss outranks a prefetch; the slot is free when
			   the engine pops it in this same cycle (the case above captured it) */
			if (req) begin
				if (!hit) begin
					if (!cur_is_req) begin
						if (pend_is_req) begin
							if (!p_demand) p_demand <= 1'b1;
						end else if (!p_valid || popped) begin
							p_valid <= 1'b1;
							p_demand <= 1'b1;
							p_voice <= voice;
							p_slot <= req_slot;
							p_tag <= req_tag;
						end else if (!p_demand) begin
							/* a demand replaces a queued prefetch of another line */
							p_demand <= 1'b1;
							p_voice <= voice;
							p_slot <= req_slot;
							p_tag <= req_tag;
						end
					end
				end else if (prefetch) begin
					if (!cur_is_nb && !pend_is_nb && (!p_valid || popped)) begin
						p_valid <= 1'b1;
						p_demand <= 1'b0;
						p_voice <= voice;
						p_slot <= nb_slot;
						p_tag <= nb_tag;
					end
				end
			end

			if (clr_stats)
				miss_count <= 16'd0;
			else if (demand_fill && miss_count != 16'hFFFF)
				miss_count <= miss_count + 1'b1;
		end
	end
endmodule
