`timescale 1ns / 1ps
`default_nettype none
/*
 mixer_tdm_bram.v - TDM voice mixer, voice state in BRAM, one lane.

 M2a: pipelined state reads (one word per clock), sample reads, end/done,
 out_ready/backpressure and a frame counter. Still 16-bit samples only; the 8-bit
 path, the SDRAM line cache and the MMIO/commit live in the next steps.

 M2d: eight state words per voice. The ramp is applied per frame exactly as in
 fastmix.c: gain += delta before the MAC of the frame, and when the last ramp frame
 has been mixed the stored gain snaps to the target for the following frame
 (the MAC of the last ramp frame still uses the incremented gain).

 State word per voice (word index = {voice, word[2:0]}):
   0: pos   (16.16)
   1: step  (16.16, signed)
   2: { gain_r[15:0], gain_l[15:0] }   unsigned Q7.8 (host stores gain>>1);
                                       MAC = s * {1'b0, gain[15:7]}, so 0x8000
                                       means the full 0x10000 scale
   3: { loop_end[15:0], loop_start[15:0] }
   4: { len[15:0], 11'b0, flags[4:0] } flags: 0 active, 1 8-bit, 2 loop, 3 done,
      4 ping-pong (loop reflects at both ends instead of wrapping)
   5: { ramp_len[5:0], delta_r[12:0], delta_l[12:0] } ramp_len = frames left
   6: { target_l[15:0], target_r[15:0] }  stored Q7.8, used at ramp end
   7: base[23:0]  SDRAM address of the sample in 16-bit samples (M3b-1b)

 A second read port serves the MMIO window (live pos of the selected voice via the
 idle port A, live flags via port B), so the engine keeps its own port.

 M3b-1b: word 7 is the 24-bit base address of the voice's sample in SDRAM (in
 16-bit samples). With USE_EXT_SAMPLES=1 every address handed to the cache is
 absolute: cs_addr = base + index, and cs_len/cs_loop_* are base + offset, so the
 prefetch guard works with absolute addresses. The base is read once per voice
 and frame (two extra clocks per voice), the internal-RAM mode ignores it.

 M3b-0: USE_EXT_SAMPLES=1 replaces the internal sample RAM with the line-cache
 read port cs_req/cs_voice/cs_addr/cs_bwd and cs_len/loop_s/loop_e out, with
 cs_data/cs_valid in. The request is combinational and is presented in S_FETCH
 (s0) and S_F1 (s1); the cache returns data two clocks later, in S_F1 and S_F2,
 exactly where the internal BRAM (one wait in S_FW/S_FW2) delivers it, so a
 latency-2 cache costs no extra clocks. CACHE_LAT > 2 inserts wait states
 S_FW1/S_FW2B and leaves the s0/s1 order untouched. cs_valid=0 (miss) is not
 acted upon: the cache already returns the last sample of that voice (hold-last),
 so a miss never breaks the frame. That is the miss contract: the frame produced
 while the line is still in flight uses hold-last, and the filled line is read by
 the frame after the fill lands (the fill is asynchronous, no frame is delayed).
 USE_EXT_SAMPLES=0 keeps the internal RAM and the old timing for the golden/MMIO
 tests; in that mode the cs_* outputs stay inactive and cs_data/cs_valid are
 ignored.

 M3c: ping-pong loops (flags[4]). Direction is the sign of step. After
 pos_next the position is reflected while it is outside [loop_start, loop_end):
 pos = 2*bound - pos - 1 and step = -step, at most 7 reflections per frame (the
 same budget as the forward/reverse wrap and the golden model). The reflection
 is computed in 34 bits (2*(65535<<16) does not fit in 32) and stored back into
 the 33-bit pos_t. A changed step is written back to word 1 in S_WRS; that is
 the only extra state write. The cache direction flag cs_bwd follows the
 reflected sign automatically, because it is driven by step[31].
*/
module mixer_tdm_bram #(
	parameter VOICES          = 32,
	parameter SAMPLE_AW       = 10,
	parameter STATE_AW        = 9,
	parameter VOICE_AW        = (VOICES <= 1) ? 1 : $clog2(VOICES),      // VOICES = 1 << VOICE_AW
	parameter USE_EXT_SAMPLES = 0,
	parameter EXT_AW          = 24,     // sample address bits (cache port), >= 16
	parameter CACHE_LAT       = 2       // cache read latency in clocks, >= 2
) (
	input  wire clk,
	input  wire reset,
	input  wire tick,

	input  wire cfg_we,
	input  wire [STATE_AW-1:0] cfg_addr,
	input  wire [31:0] cfg_data,

	input  wire smp_we,
	input  wire [SAMPLE_AW-1:0] smp_addr,
	input  wire [15:0] smp_data,

	/* line-cache read port (USE_EXT_SAMPLES=1): req is combinational in
	   S_FETCH/S_F1, data/valid arrive CACHE_LAT clocks after the request */
	output wire cs_req,
	output wire [VOICE_AW-1:0] cs_voice,
	output wire [EXT_AW-1:0] cs_addr,
	output wire cs_bwd,
	output wire [EXT_AW-1:0] cs_len,
	output wire [EXT_AW-1:0] cs_loop_s,
	output wire [EXT_AW-1:0] cs_loop_e,
	input  wire [15:0] cs_data,
	input  wire cs_valid,

	/* live read port for the MMIO window: word 0 of the selected voice on the idle
	   port A, word 4 (flags) on the second port */
	input  wire [STATE_AW-1:0] live_pos_addr,
	input  wire [STATE_AW-1:0] live_flags_addr,
	output reg  [31:0] live_pos,
	output wire [3:0] live_flags,
	input  wire clr_stats,

	output reg signed [15:0] out_l,
	output reg signed [15:0] out_r,
	output reg out_valid,
	input  wire out_ready,
	output reg [31:0] frames,
	output wire busy,
	output reg [15:0] dropped
);
	localparam [4:0] S_IDLE = 4'd0, S_RD = 4'd1, S_RDW = 4'd2, S_DEC = 4'd3,
	                 S_DEC2 = 4'd4, S_FETCH = 4'd5, S_FW = 4'd6, S_F1 = 4'd7,
	                 S_FW2 = 4'd8, S_F2 = 4'd9, S_CALC = 5'd10, S_NORM = 5'd11,
	                 S_MUL = 5'd12, S_MAC = 5'd13, S_WR = 5'd14,
	                 S_NEXT = 5'd16, S_OUT = 5'd17, S_WRG = 5'd18, S_WRR = 5'd19,
	                 S_WRT = 5'd20, S_WRF = 5'd21, S_FW1 = 5'd22, S_FW2B = 5'd23,
	                 S_WRS = 5'd24;

	// ---- voice state BRAM ---------------------------------------------------
	reg [31:0] state_ram [0:(1 << STATE_AW) - 1];
	reg [31:0] state_rdata;
	reg [STATE_AW-1:0] state_raddr;

	/* second read port: live flags (word 4) of the selected voice */
	reg [31:0] flags_rdata;

	reg        eng_we;
	reg [STATE_AW-1:0] eng_waddr;
	reg [31:0] eng_wdata;

	wire        st_we    = eng_we | cfg_we;
	wire [STATE_AW-1:0] st_waddr = eng_we ? eng_waddr : cfg_addr;
	wire [31:0] st_wdata = eng_we ? eng_wdata : cfg_data;

	integer ii;
	initial begin
		for (ii = 0; ii < (1 << STATE_AW); ii = ii + 1) state_ram[ii] = 32'd0;
	end

	always @(posedge clk) begin
		if (st_we) state_ram[st_waddr] <= st_wdata;
		state_rdata <= state_ram[state_raddr];
		flags_rdata <= state_ram[live_flags_addr];
	end

	assign live_flags = flags_rdata[3:0];

	// ---- sample RAM (internal) or line-cache read port (external) ----------
	wire [15:0] smp_rdata;
	reg  [SAMPLE_AW-1:0] smp_raddr;

	generate
	if (!USE_EXT_SAMPLES) begin : g_smp_bram
		reg [15:0] smp_ram [0:(1 << SAMPLE_AW) - 1];
		reg [15:0] smp_rdata_r;

		integer jj;
		initial begin
			for (jj = 0; jj < (1 << SAMPLE_AW); jj = jj + 1) smp_ram[jj] = 16'd0;
		end

		always @(posedge clk) begin
			if (smp_we) smp_ram[smp_addr] <= smp_data;
			smp_rdata_r <= smp_ram[smp_raddr];
		end

		assign smp_rdata = smp_rdata_r;
	end else begin : g_smp_ext
		/* the cache returns the last sample of the voice on a miss */
		assign smp_rdata = cs_data;
	end
	endgenerate

	// ---- engine -------------------------------------------------------------
	reg [4:0] st;
	reg [6:0] v;
	reg [2:0] rd;
	reg tick_latch;

	reg [31:0] pos, step;
	reg [15:0] gl, gr;
	reg [15:0] loop_s, loop_e;
	reg [15:0] len;
	reg [4:0] flags;
	reg [EXT_AW-1:0] sbase;         /* word 7: sample address in SDRAM */
	reg signed [12:0] ramp_dl, ramp_dr;
	reg [5:0] ramp_len;
	reg [15:0] tl, tr;              /* ramp target, stored Q7.8 */
	reg [15:0] gl_use, gr_use;      /* gain used by the MAC of this frame */
	wire signed [16:0] gl_add = $signed({1'b0, gl}) + $signed(ramp_dl);
	wire signed [16:0] gr_add = $signed({1'b0, gr}) + $signed(ramp_dr);
	wire [15:0] gl_sat = (gl_add < 0) ? 16'd0 : (gl_add > 17'sd65535 ? 16'hffff : gl_add[15:0]);
	wire [15:0] gr_sat = (gr_add < 0) ? 16'd0 : (gr_add > 17'sd65535 ? 16'hffff : gr_add[15:0]);
	reg end_pending;
	reg signed [32:0] pos_t;
	reg [2:0] norm_i;
	reg tick_d;
	reg step_chg;                   /* a reflection flipped step: write word 1 */

	reg [15:0] idx;
	reg signed [15:0] s0, s1;
	reg s1_hold;                    /* ping-pong top edge: s1 = s0 */
	reg signed [17:0] s;
	reg signed [16:0] diff;
	reg [15:0] frac;
	reg signed [31:0] acc_l, acc_r;
	reg signed [31:0] prod_l, prod_r;
	reg [3:0] ext_wait;             /* extra clocks for CACHE_LAT > 2 */

	/* gain used by the MAC this frame; on the last ramp frame the stored value
	   snaps to the target for the next frame (fastmix snap) */


	assign busy = (st != S_IDLE);

	wire [STATE_AW-1:0] base = {v, 3'b000};
	wire signed [32:0] pos_next = $signed({1'b0, pos}) + $signed(step);
	wire signed [32:0] loop_end_pos = $signed({1'b0, loop_e, 16'd0});
	wire signed [32:0] loop_start_pos = $signed({1'b0, loop_s, 16'd0});
	wire signed [32:0] loop_len_pos = $signed({1'b0, (loop_e - loop_s), 16'd0});
	wire signed [32:0] len_pos = $signed({1'b0, len, 16'd0});
	wire lp_ok = flags[2] && (loop_e > loop_s);
	wire pp_ok = lp_ok && flags[4];
	wire [16:0] idx_p1 = {1'b0, idx} + 1'b1;
	wire signed [16:0] diff_w = s1 - s0;
	wire signed [33:0] lerp_p = diff_w * $signed({1'b0, (frac >> 1)});

	/* ping-pong reflection: 2*bound - pos - 1, in 34 bits so that
	   2*(65535<<16) does not overflow; the result goes back into pos_t[32:0] */
	wire signed [33:0] pos_t34 = $signed({pos_t[32], pos_t});
	wire signed [33:0] refl_e = $signed({1'b0, loop_e, 17'd0}) - pos_t34 - 34'sd1;
	wire signed [33:0] refl_s = $signed({1'b0, loop_s, 17'd0}) - pos_t34 - 34'sd1;

	/* ---- external sample (line cache) port -------------------------------- */
	/* pos/idx are the state of the voice during the fetch states, so the request
	   is combinational: S_FETCH asks for the sample at pos, S_F1 for its successor.
	   Both are exactly one BRAM wait slot long, which is the cache's 2-clock
	   latency (data is sampled in S_F1/S_F2). */
	/* M3b-1b: absolute addresses = base (word 7) + the local index. The internal
	   sample RAM addresses only SAMPLE_AW bits, so there the base is forced to 0. */
	wire [EXT_AW-1:0] ext_sbase = USE_EXT_SAMPLES ? sbase : {EXT_AW{1'b0}};
	wire [EXT_AW-1:0] ext_len    = ext_sbase + {{(EXT_AW-16){1'b0}}, len};
	wire [EXT_AW-1:0] ext_loop_s = ext_sbase + {{(EXT_AW-16){1'b0}}, loop_s};
	wire [EXT_AW-1:0] ext_loop_e = ext_sbase + {{(EXT_AW-16){1'b0}}, loop_e};
	wire [EXT_AW-1:0] ext_idx    = ext_sbase + {{(EXT_AW-16){1'b0}}, idx};
	wire [EXT_AW-1:0] ext_fetch  = ext_sbase + {{(EXT_AW-16){1'b0}}, pos[31:16]};
	wire [EXT_AW-1:0] ext_next   = (lp_ok && idx_p1 >= loop_e) ? ext_loop_s :
	                              (!lp_ok && idx_p1 >= len)    ? ext_idx :
	                                                             ext_idx + 1'b1;

	assign cs_req    = USE_EXT_SAMPLES && ((st == S_FETCH) || (st == S_F1));
	assign cs_voice  = v[VOICE_AW-1:0];
	assign cs_addr   = (st == S_FETCH) ? ext_fetch : ext_next;
	assign cs_bwd    = step[31];
	assign cs_len    = ext_len;
	/* One-shot voices (flags[2]=0) give the cache no loop at all: the prefetch guard
	   treats loop_e > loop_s as "inside a loop" and would stop prefetching at the
	   stale loop bounds of a voice that no longer loops. cs_len stays the raw len. */
	assign cs_loop_s = lp_ok ? ext_loop_s : {EXT_AW{1'b0}};
	assign cs_loop_e = lp_ok ? ext_loop_e : {EXT_AW{1'b0}};





	always @(posedge clk) begin
		if (reset) begin
			st <= S_IDLE;
			tick_latch <= 1'b0;
			eng_we <= 1'b0;
			out_valid <= 1'b0;
			out_l <= 0; out_r <= 0; frames <= 0; dropped <= 0;
			tick_d <= 1'b0;
			v <= 0; rd <= 0; acc_l <= 0; acc_r <= 0;
			state_raddr <= 0; smp_raddr <= 0;
			live_pos <= 0;
			tl <= 0; tr <= 0;
			ramp_dl <= 0; ramp_dr <= 0; ramp_len <= 0;
			ext_wait <= 4'd0;
			sbase <= 0;
			s1_hold <= 1'b0;
			step_chg <= 1'b0;
		end else begin
			eng_we <= 1'b0;
			tick_d <= tick;

			/* live pos of the selected voice on the idle engine port */
			if (st == S_IDLE) begin
				state_raddr <= live_pos_addr;
				live_pos <= state_rdata;
			end

			if (clr_stats) begin
				frames <= 0;
				dropped <= 0;
			end

			if (tick & ~tick_d) begin
				if (tick_latch) dropped <= dropped + 1'b1;
				tick_latch <= 1'b1;
			end

			case (st)
				S_IDLE: if (tick_latch) begin
					v <= 0; rd <= 0;
					acc_l <= 0; acc_r <= 0;
					tick_latch <= 1'b0;
					st <= S_RD;
				end

				S_RD: begin
					state_raddr <= base;      // word 0
					st <= S_RDW;
				end

				S_RDW: begin
					rd <= 3'd0;
					st <= S_DEC;
				end

				S_DEC: begin
					case (rd)
						3'd0: pos <= state_rdata;
						3'd1: step <= state_rdata;
						3'd2: {gr, gl} <= state_rdata;
						3'd3: {loop_e, loop_s} <= state_rdata;
						3'd4: begin
							begin : clamp_len
								reg [15:0] l;
								l = state_rdata[31:16];
								/* the internal RAM is 1<<SAMPLE_AW; the cache
								   address space takes the full 16-bit length */
								if (!USE_EXT_SAMPLES && l > (1 << SAMPLE_AW))
									l = (1 << SAMPLE_AW);
								len <= l;
								if (loop_e > l) loop_e <= l;
							end
							flags <= state_rdata[4:0];
						end
						3'd5: begin
							ramp_dl <= state_rdata[12:0];
							ramp_dr <= state_rdata[25:13];
							ramp_len <= state_rdata[31:26];
						end
						3'd6: {tl, tr} <= state_rdata;
						3'd7: sbase <= state_rdata[EXT_AW-1:0];
						default: ;
					endcase
					if (rd == 3'd4) begin
						if (!state_rdata[0]) st <= S_NEXT;   /* done/inactive: skip the voice */
						else begin
							state_raddr <= base + 3'd5;      /* ramp word, then target */
							st <= S_DEC2;
						end
					end else if (rd == 3'd6) begin
						state_raddr <= base + 3'd7;          /* base word, then fetch */
						st <= S_DEC2;
					end else if (rd == 3'd7) begin
						st <= S_FETCH;
					end else begin
						state_raddr <= base + rd + 1'b1;
						st <= S_DEC2;
					end
				end

				S_DEC2: begin
					rd <= rd + 1'b1;
					st <= S_DEC;
				end

				S_FETCH: begin
					idx <= pos[31:16];
					if (!USE_EXT_SAMPLES) smp_raddr <= pos[16 +: SAMPLE_AW];
					st <= S_FW;
				end

				S_FW: begin
					/* CACHE_LAT-2 extra clocks between the request and S_F1 */
					ext_wait <= (CACHE_LAT > 3) ? CACHE_LAT - 3 : 4'd0;
					if (USE_EXT_SAMPLES && (CACHE_LAT > 2)) st <= S_FW1;
					else st <= S_F1;
				end

				S_FW1: begin
					if (ext_wait == 4'd0) st <= S_F1;
					else begin ext_wait <= ext_wait - 1'b1; st <= S_FW1; end
				end

				S_F1: begin
					s0 <= smp_rdata;
					/* ping-pong top edge: fastmix slow_frame takes s1 = s0
					   (not loop_start) when pos+1 reaches loop_end */
					s1_hold <= pp_ok && (idx_p1 >= loop_e);
					if (!USE_EXT_SAMPLES) begin
						if (pp_ok && idx_p1 >= loop_e)
							smp_raddr <= idx[SAMPLE_AW-1:0];        /* s1 = s0 */
						else if (lp_ok && idx_p1 >= loop_e)
							smp_raddr <= loop_s[SAMPLE_AW-1:0];
						else if (!lp_ok && idx_p1 >= len)
							smp_raddr <= idx[SAMPLE_AW-1:0];    /* last sample: s1 = s0 */
						else
							smp_raddr <= idx[SAMPLE_AW-1:0] + 1'b1;
					end
					st <= S_FW2;
				end

				S_FW2: begin
					ext_wait <= (CACHE_LAT > 3) ? CACHE_LAT - 3 : 4'd0;
					if (USE_EXT_SAMPLES && (CACHE_LAT > 2)) st <= S_FW2B;
					else st <= S_F2;
				end

				S_FW2B: begin
					if (ext_wait == 4'd0) st <= S_F2;
					else begin ext_wait <= ext_wait - 1'b1; st <= S_FW2B; end
				end

				S_F2: begin
					s1 <= s1_hold ? s0 : smp_rdata;
					frac <= pos[15:0];
					st <= S_CALC;
				end

				S_CALC: begin
					s <= s0 + (lerp_p >>> 15);

					end_pending <= (!lp_ok && (pos_next >= len_pos || pos_next < 0));
					pos_t <= pos_next;
					norm_i <= 3'd0;
					step_chg <= 1'b0;
					if (!lp_ok && pos_next >= len_pos) pos_t <= len_pos;
					if (!lp_ok && pos_next < 0) pos_t <= 33'sd0;

					/* fastmix order: gain += delta before the MAC of this frame */
					if (ramp_len != 6'd0) begin
						if (ramp_len == 6'd1) begin
							/* the last ramp frame lands exactly on the target */
							gl_use <= tl; gr_use <= tr;
							gl <= tl; gr <= tr;
						end else begin
							gl_use <= gl_sat; gr_use <= gr_sat;
							gl <= gl_sat; gr <= gr_sat;
						end
						ramp_len <= ramp_len - 1'b1;
					end else begin
						gl_use <= gl;
						gr_use <= gr;
					end

					st <= S_MUL;
				end

				S_MUL: begin
					prod_l <= s * $signed({1'b0, gl_use[15:7]});
					prod_r <= s * $signed({1'b0, gr_use[15:7]});
					st <= S_NORM;
				end

				S_NORM: begin
					/* several subtracts, so |step| > loop length stays inside the loop
					   (up to 7x the loop length, the golden model mirrors this limit) */
					if (pp_ok && !step[31] && pos_t >= loop_end_pos && norm_i != 3'd7) begin
						/* ping-pong: reflect at loop_end only while moving forward
						   (a voice may start before loop_start: it must play the
						   intro forward, not reflect at the bottom) */
						pos_t <= refl_e[32:0];
						step <= -step;
						step_chg <= 1'b1;
						norm_i <= norm_i + 1'b1;
						st <= S_NORM;
					end else if (pp_ok && step[31] && pos_t < loop_start_pos && norm_i != 3'd7) begin
						/* ping-pong: reflect at loop_start only while moving backward */
						pos_t <= refl_s[32:0];
						step <= -step;
						step_chg <= 1'b1;
						norm_i <= norm_i + 1'b1;
						st <= S_NORM;
					end else if (!pp_ok && lp_ok && pos_t >= loop_end_pos && norm_i != 3'd7) begin
						pos_t <= pos_t - loop_len_pos;
						norm_i <= norm_i + 1'b1;
						st <= S_NORM;
					end else if (!pp_ok && lp_ok && step[31] && pos_t < loop_start_pos && norm_i != 3'd7) begin
						pos_t <= pos_t + loop_len_pos;
						norm_i <= norm_i + 1'b1;
						st <= S_NORM;
					end else begin
						pos <= pos_t[31:0];
						st <= S_MAC;
					end
				end

				S_MAC: begin
					if (flags[0]) begin
						acc_l <= acc_l + prod_l;
						acc_r <= acc_r + prod_r;
					end
					if (end_pending) begin flags[0] <= 1'b0; flags[3] <= 1'b1; end
					st <= S_WR;
				end

				S_WR: begin
					eng_we <= 1'b1;
					eng_waddr <= base;
					eng_wdata <= pos;
					st <= step_chg ? S_WRS : S_WRG;
				end

				S_WRS: begin
					/* a ping-pong reflection flipped the direction */
					eng_we <= 1'b1;
					eng_waddr <= base + 3'd1;
					eng_wdata <= step;
					st <= S_WRG;
				end

				S_WRG: begin
					eng_we <= 1'b1;
					eng_waddr <= base + 3'd2;
					eng_wdata <= {gr, gl};
					st <= S_WRR;
				end

				S_WRR: begin
					eng_we <= 1'b1;
					eng_waddr <= base + 3'd5;
					eng_wdata <= {ramp_len, ramp_dr, ramp_dl};
					st <= S_WRT;
				end

				S_WRT: begin
					eng_we <= 1'b1;
					eng_waddr <= base + 3'd6;
					eng_wdata <= {tl, tr};
					st <= end_pending ? S_WRF : S_NEXT;
				end

				S_WRF: begin
					eng_we <= 1'b1;
					eng_waddr <= base + 3'd4;
					eng_wdata <= {len, 11'd0, flags};
					st <= S_NEXT;
				end

				S_NEXT: begin
					if (v == VOICES - 1) begin
						out_l <= acc_l > 32'sd8388352 ? 16'sd32767 :
						         acc_l < -32'sd8388608 ? -16'sd32768 : acc_l[23:8];
						out_r <= acc_r > 32'sd8388352 ? 16'sd32767 :
						         acc_r < -32'sd8388608 ? -16'sd32768 : acc_r[23:8];
						out_valid <= 1'b1;
						st <= S_OUT;
					end else begin
						v <= v + 1'b1;
						rd <= 3'd0;
						st <= S_RD;
					end
				end

				S_OUT: begin
					if (out_ready) begin
						out_valid <= 1'b0;
						frames <= frames + 1'b1;
						st <= S_IDLE;
					end
				end

				default: st <= S_IDLE;
			endcase
		end
	end
endmodule
