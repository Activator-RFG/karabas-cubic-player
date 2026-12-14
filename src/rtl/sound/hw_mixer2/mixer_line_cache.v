`timescale 1ns / 1ps
`default_nettype none
/*
 mixer_line_cache.v - two-line sample cache of the TDM mixer (M3a + quality fixes).

 32 voices x 2 lines x 16 samples x 16 bit = 2 KB (one RAMB16). A line is
 16 samples = 32 B = 8 words of 32 bit: one CTI 010 burst of player_sdram.

 Quality fixes over original M3a:
  1. Prefetch bounds fixed: pf_fwd_ok checks nb_addr < pf_end (not nb_last < pf_end)
     and pf_bwd_ok checks nb_last >= pf_lo (not nb_addr >= pf_lo), so partial last
     and first cache lines of non-16-aligned samples/loops are always prefetched.
  2. Forward loop-wrap prefetch: when reading the last line of a loop, prefetches
     the cache line of loop_s instead of stopping, eliminating per-wrap misses.
  3. Per-voice hold_seen clear (hold_clr_we / hold_clr_voice): clears stale hold_ram
     on voice stop, sample base change, or seek so new note attacks never blast the
     previous instrument's residual DC sample on a cold cache miss.
  4. 8-entry LUTRAM demand miss FIFO + separate 1-entry prefetch slot: up to 8
     simultaneous voice misses (chords/drums) enqueue cleanly without dropping.
*/
module mixer_line_cache #(
	parameter VOICES = 32,
	parameter VOICE_AW = (VOICES <= 1) ? 1 : $clog2(VOICES),
	parameter AW = 24,
	parameter PREFETCH_AHEAD = 8,
	parameter FILL_TIMEOUT = 1024
) (
	input  wire clk,
	input  wire reset,

	/* engine read port: req, voice, addr -> data, valid two clocks later */
	input  wire req,
	input  wire [VOICE_AW-1:0] voice,
	input  wire [AW-1:0] addr,
	input  wire bwd,
	input  wire [AW-1:0] smp_len,
	input  wire [AW-1:0] loop_s,
	input  wire [AW-1:0] loop_e,
	output wire [15:0] data,
	output wire valid,

	/* clear hold_seen for a voice when it stops, seeks, or switches sample */
	input  wire hold_clr_we,
	input  wire [VOICE_AW-1:0] hold_clr_voice,

	/* SDRAM fill port: one 8x32 burst per line, word address */
	output reg  mem_req,
	output reg  [AW-2:0] mem_addr,
	input  wire mem_grant,
	input  wire mem_valid,
	input  wire [31:0] mem_data,
	output reg  fill_timeout,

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
	localparam DQ_AW = 3;            // 8-entry demand miss FIFO
	localparam DQ_W  = VOICE_AW + 1 + TAG_W;

	// ---- line and tag storage ----------------------------------------------
	wire [VOICE_AW+3:0] raddr = {voice, addr[4], addr[3:1]};
	wire [31:0] line_q;

	wire fill_we;
	wire ld_ram_we;
	wire [VOICE_AW+3:0] waddr;
	wire [31:0] wdata;

	kg_sdpram #(.DW(32), .AW(VOICE_AW+4)) line_ram (
		.clka(clk), .wea(fill_we || ld_ram_we), .addra(waddr), .dina(wdata),
		.clkb(clk), .enb(req), .addrb(raddr), .doutb(line_q)
	);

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
	reg [AW-1:0] s1_addr, s1_smp_len, s1_loop_s, s1_loop_e;
	reg s1_bwd;
	reg s2_hit, s2_half;
	reg [VOICE_AW-1:0] s2_voice;
	reg [31:0] s2_data;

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
		else begin
			if (hold_we) hold_seen[hold_waddr] <= 1'b1;
			if (hold_clr_we) hold_seen[hold_clr_voice] <= 1'b0;
		end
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
			s1_addr <= 0;
			s1_bwd <= 1'b0;
			s1_smp_len <= 0;
			s1_loop_s <= 0;
			s1_loop_e <= 0;
			s2_hit <= 1'b0;
			s2_half <= 1'b0;
			s2_voice <= 0;
			s2_data <= 32'd0;
		end else begin
			s1_hit <= req && hit;
			s1_half <= addr[0];
			s1_voice <= voice;
			if (req) begin
				s1_addr <= addr;
				s1_bwd <= bwd;
				s1_smp_len <= smp_len;
				s1_loop_s <= loop_s;
				s1_loop_e <= loop_e;
			end
			s2_hit <= s1_hit;
			s2_half <= s1_half;
			s2_voice <= s1_voice;
			s2_data <= line_q;
		end
	end

	// ---- prefetch decision (pipelined on s1_* to break ext_addr timing path) -
	wire [AW-1:0] line_base = {s1_addr[AW-1:4], 4'b0000};
	wire [AW-5:0] line_idx  = s1_addr[AW-1:4];
	wire [AW-1:0] fwd_next  = {line_idx + {{(AW-5){1'b0}}, 1'b1}, 4'b0000};
	wire [AW-1:0] bwd_next  = {line_idx - {{(AW-5){1'b0}}, 1'b1}, 4'b0000};
	wire pf_loop = (s1_loop_e > s1_loop_s);
	wire [AW-1:0] pf_lo = pf_loop ? s1_loop_s : {AW{1'b0}};
	wire [AW-1:0] pf_end = (pf_loop && ((s1_smp_len == 0) || (s1_loop_e < s1_smp_len)))
	                     ? s1_loop_e : s1_smp_len;
	wire pf_end_known = (s1_smp_len != 0) || pf_loop;

	/* On the last line of a forward loop, prefetch loop_s's line instead of
	   stopping at loop_e (eliminates per-wrap cache miss). */
	wire pf_wrap_fwd = !s1_bwd && pf_loop &&
	                   ((&line_idx) || (fwd_next >= s1_loop_e));
	wire [AW-1:0] nb_addr = s1_bwd      ? bwd_next :
	                        pf_wrap_fwd ? {s1_loop_s[AW-1:4], 4'b0000} :
	                                      fwd_next;
	wire [AW-1:0] nb_last = {nb_addr[AW-1:4], 4'b1111};

	/* A neighbouring line is valid if ANY of its 16 samples falls inside the
	   sample/loop bounds: forward fwd_next < pf_end, backward nb_last >= pf_lo. */
	wire pf_fwd_ok = pf_wrap_fwd ||
	                 (!(&line_idx) && (!pf_end_known || (fwd_next < pf_end)));
	wire pf_bwd_ok = (line_idx != 0) && (nb_last >= pf_lo);
	wire nb_ok = s1_bwd ? pf_bwd_ok : pf_fwd_ok;

	wire [TAG_W-1:0] nb_tag = nb_addr[AW-1:5];
	wire nb_slot = nb_addr[4];
	wire [TAG_W-1:0] nb_q = nb_slot ? tag_ram1[s1_voice] : tag_ram0[s1_voice];
	wire nb_valid = nb_slot ? valid1[s1_voice] : valid0[s1_voice];
	wire nb_present = nb_valid && (nb_q == nb_tag);
	wire nb_ofs_ok = s1_bwd ? (s1_addr[3:0] < PREFETCH_AHEAD)
	                        : (pf_wrap_fwd || (s1_addr[3:0] >= (16 - PREFETCH_AHEAD)));
	wire prefetch = s1_hit && nb_ok && nb_ofs_ok && !nb_present;

	// ---- fill engine: 8-entry demand FIFO + 1-entry prefetch slot ----------
	localparam [1:0] F_IDLE = 2'd0, F_REQ = 2'd1, F_DATA = 2'd2;

	reg [1:0] fst;
	(* ram_style = "distributed" *) reg [DQ_W-1:0] dq_ram [0:(1 << DQ_AW) - 1];
	reg [DQ_AW-1:0] dq_wr, dq_rd;
	reg [DQ_AW:0]   dq_cnt;
	reg [VOICE_AW-1:0] dq_last_voice;
	reg                dq_last_slot;
	reg [TAG_W-1:0]    dq_last_tag;

	reg                pf_valid;
	reg [VOICE_AW-1:0] pf_voice;
	reg                pf_slot;
	reg [TAG_W-1:0]    pf_tag;

	reg [VOICE_AW-1:0] f_voice;
	reg f_slot;
	reg [TAG_W-1:0] f_tag;
	reg [2:0] f_word;
	reg [15:0] f_timer;

	wire [DQ_W-1:0] dq_head = dq_ram[dq_rd];
	wire [VOICE_AW-1:0] dq_h_voice = dq_head[DQ_W-1 : TAG_W+1];
	wire                dq_h_slot  = dq_head[TAG_W];
	wire [TAG_W-1:0]    dq_h_tag   = dq_head[TAG_W-1 : 0];

	wire dq_pop = (fst == F_IDLE) && (dq_cnt != 0);
	wire pf_pop = (fst == F_IDLE) && (dq_cnt == 0) && pf_valid;
	wire popped = dq_pop || pf_pop;
	wire [VOICE_AW-1:0] pop_voice = dq_pop ? dq_h_voice : pf_voice;
	wire                pop_slot  = dq_pop ? dq_h_slot  : pf_slot;
	wire [TAG_W-1:0]    pop_tag   = dq_pop ? dq_h_tag   : pf_tag;

	wire demand_fill = dq_pop;

	assign ld_ready = (fst == F_IDLE) && (dq_cnt == 0) && !pf_valid;

	assign fill_we = (fst == F_DATA) && mem_valid;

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

	wire cur_is_req  = (fst != F_IDLE) && (f_voice == voice) &&
	                   (f_slot == req_slot) && (f_tag == req_tag);
	wire last_is_req = (dq_cnt != 0) && (dq_last_voice == voice) &&
	                   (dq_last_slot == req_slot) && (dq_last_tag == req_tag);
	wire pf_is_req   = pf_valid && (pf_voice == voice) &&
	                   (pf_slot == req_slot) && (pf_tag == req_tag);

	wire cur_is_nb   = (fst != F_IDLE) && (f_voice == s1_voice) &&
	                   (f_slot == nb_slot) && (f_tag == nb_tag);
	wire last_is_nb  = (dq_cnt != 0) && (dq_last_voice == s1_voice) &&
	                   (dq_last_slot == nb_slot) && (dq_last_tag == nb_tag);
	wire pf_is_nb    = pf_valid && (pf_voice == s1_voice) &&
	                   (pf_slot == nb_slot) && (pf_tag == nb_tag);

	wire dq_full = (dq_cnt == (1 << DQ_AW)) && !dq_pop;
	wire dq_push = req && !hit && !cur_is_req && !last_is_req && !dq_full;

	always @(posedge clk) begin
		if (reset) begin
			fst <= F_IDLE;
			mem_req <= 1'b0;
			mem_addr <= 0;
			fill_timeout <= 1'b0;
			dq_wr <= 0;
			dq_rd <= 0;
			dq_cnt <= 0;
			dq_last_voice <= 0;
			dq_last_slot <= 1'b0;
			dq_last_tag <= 0;
			pf_valid <= 1'b0;
			pf_voice <= 0;
			pf_slot <= 1'b0;
			pf_tag <= 0;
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
					if (popped) begin
						f_voice <= pop_voice;
						f_slot <= pop_slot;
						f_tag <= pop_tag;
						f_word <= 3'd0;
						mem_addr <= {pop_tag, pop_slot, 3'b000};
						mem_req <= 1'b1;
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

			if (dq_pop) dq_rd <= dq_rd + 1'b1;
			if (pf_pop) pf_valid <= 1'b0;

			/* kill valid bit at fill start so no stale hit occurs mid-burst */
			if (popped) begin
				if (pop_slot) valid1[pop_voice] <= 1'b0;
				else          valid0[pop_voice] <= 1'b0;
			end

			/* tag/valid written when last word of burst lands */
			if (tag_we) begin
				if (tag_wslot) begin
					tag_ram1[tag_wvoice] <= tag_wdata;
					valid1[tag_wvoice] <= tag_wvalid;
				end else begin
					tag_ram0[tag_wvoice] <= tag_wdata;
					valid0[tag_wvoice] <= tag_wvalid;
				end
			end

			/* demand FIFO push */
			if (dq_push) begin
				dq_ram[dq_wr] <= {voice, req_slot, req_tag};
				dq_wr <= dq_wr + 1'b1;
				dq_last_voice <= voice;
				dq_last_slot <= req_slot;
				dq_last_tag <= req_tag;
				if (pf_is_req) pf_valid <= 1'b0;
			end

			case ({dq_push, dq_pop})
				2'b10: dq_cnt <= dq_cnt + 1'b1;
				2'b01: dq_cnt <= dq_cnt - 1'b1;
				default: ;
			endcase

			/* prefetch slot enqueue */
			if (prefetch && !cur_is_nb && !last_is_nb && !pf_is_nb && (!pf_valid || pf_pop)) begin
				pf_valid <= 1'b1;
				pf_voice <= s1_voice;
				pf_slot <= nb_slot;
				pf_tag <= nb_tag;
			end

			if (clr_stats)
				miss_count <= 16'd0;
			else if (demand_fill && miss_count != 16'hFFFF)
				miss_count <= miss_count + 1'b1;
		end
	end
endmodule
