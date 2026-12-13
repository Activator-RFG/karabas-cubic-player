`timescale 1ns / 1ps
`default_nettype none
/*
 opl3_soc.v

 Synchronous 75 MHz hardware OPL3 (YMF262, full 18-ch 2-op/4-op FM + rhythm,
 Greg Taylor / Nuked-OPL3 bit-exact RTL from tsconf) wrapper for menu_soc.

 Demand-driven burst engine:
   - Accepts 1 register write per clock ({ bank[0], addr[7:0], data[7:0] })
   - Soft-reset auto-initializes all 512 OPL3 registers in 512 clocks (6.8 us @ 75 MHz)
   - On run_wr, renders run_cnt stereo 48,000 Hz samples by stepping native 49,715.9 Hz
     OPL3 (ratio 1 + 2343/65536 = 1.035751) with linear interpolation, volume scaling
     (gain 0..64, 2.0x at 64 matching YMF278B/OPL4), and signed 16-bit saturation.
   - Pushes each sample directly into the shared 8192-sample DAC FIFO (stalling cleanly
     when fifo_full) or holds in out_l/out_r when run_no_fifo=1 for hybrid mixing.
*/
module opl3_soc (
	input  wire        clk,
	input  wire        reset,

	input  wire        reg_wr,
	input  wire        reg_rst,
	input  wire [16:0] reg_word,      // { bank, addr[7:0], data[7:0] }

	input  wire        run_wr,
	input  wire [15:0] run_cnt,
	input  wire        run_no_fifo,
	input  wire [7:0]  gain,          // 0..64

	input  wire        fifo_full,
	output reg         fifo_we = 1'b0,
	output reg  signed [15:0] out_l = 16'sd0,
	output reg  signed [15:0] out_r = 16'sd0,

	output wire        busy,
	output wire        ready,
	output wire [15:0] rem_out
);

// ------------------------------------------------------------------ reset & 512-reg init
reg [2:0] rst_cnt = 3'd0;
wire soft_rst = reset || reg_rst || (rst_cnt != 3'd0);
reg [9:0] init_cnt = 10'd0;

always @(posedge clk) begin
	if (reset) begin
		rst_cnt <= 3'd7;
		init_cnt <= 10'd0;
	end else if (reg_rst) begin
		rst_cnt <= 3'd4;
		init_cnt <= 10'd0;
	end else begin
		if (rst_cnt != 3'd0)
			rst_cnt <= rst_cnt - 3'd1;
		else if (!init_cnt[9])
			init_cnt <= init_cnt + 10'd1;
	end
end

assign ready = init_cnt[9] && !soft_rst;

wire [7:0] ia = init_cnt[7:0];
wire [7:0] init_data = ((ia >= 8'h40) && (ia <= 8'h55)) ? 8'h3F :
                       ((ia >= 8'h80) && (ia <= 8'h95)) ? 8'h0F : 8'h00;

reg [17:0] ch_reg_wr = 18'd0;
always @(posedge clk) begin
	ch_reg_wr <= 18'd0;
	if (!soft_rst) begin
		if (!init_cnt[9]) begin
			ch_reg_wr <= { 1'b1, init_cnt[8], ia, init_data };
		end else if (reg_wr) begin
			ch_reg_wr <= { 1'b1, reg_word };
		end
	end
end

// ------------------------------------------------------------------ OPL3 core (channels)
reg sample_clk_en = 1'b0;
wire acc_valid;
wire signed [19:0] acc_l, acc_r;

channels u_channels (
	.clk           (clk),
	.reset         (soft_rst),
	.opl3_reg_wr   (ch_reg_wr),
	.sample_clk_en (sample_clk_en),
	.acc_valid     (acc_valid),
	.acc_l         (acc_l),
	.acc_r         (acc_r)
);

// ------------------------------------------------------------------ 49716 -> 48000 Hz burst FSM
localparam [2:0]
	S_IDLE  = 3'd0,
	S_STEP1 = 3'd1,
	S_STEP2 = 3'd2,
	S_CALC  = 3'd3,
	S_SCALE = 3'd4,
	S_PUSH  = 3'd5;

reg [2:0]  st = S_IDLE;
reg [15:0] run_rem = 16'd0;
reg        no_fifo = 1'b0;
reg [15:0] res_ph = 16'd0;
reg        need_two = 1'b0;
reg signed [19:0] ya_l = 20'sd0, ya_r = 20'sd0;
reg signed [19:0] yb_l = 20'sd0, yb_r = 20'sd0;
reg signed [20:0] interp_l = 21'sd0, interp_r = 21'sd0;
reg signed [28:0] scaled_l = 29'sd0, scaled_r = 29'sd0;

// Exact 49,715.90 / 48,000 = 1 + 2343 / 65536
wire [16:0] ph_next = { 1'b0, res_ph } + 17'd2343;
wire [7:0]  gain_c  = (gain > 8'd64) ? 8'd64 : gain;

wire signed [20:0] diff_l = yb_l - ya_l;
wire signed [20:0] diff_r = yb_r - ya_r;
wire signed [29:0] prod_l = diff_l * $signed({ 1'b0, res_ph[15:8] });
wire signed [29:0] prod_r = diff_r * $signed({ 1'b0, res_ph[15:8] });

function signed [15:0] sat16(input signed [28:0] v);
	begin
		sat16 = (v > 29'sd32767) ? 16'sh7FFF : (v < -29'sd32768) ? 16'sh8000 : v[15:0];
	end
endfunction

assign rem_out = run_rem;
assign busy    = !ready || (run_rem != 16'd0) || (st != S_IDLE);

always @(posedge clk) begin
	sample_clk_en <= 1'b0;
	fifo_we <= 1'b0;

	if (soft_rst) begin
		st <= S_IDLE;
		run_rem <= 16'd0;
		no_fifo <= 1'b0;
		res_ph <= 16'd0;
		need_two <= 1'b0;
		ya_l <= 20'sd0; ya_r <= 20'sd0;
		yb_l <= 20'sd0; yb_r <= 20'sd0;
		interp_l <= 21'sd0; interp_r <= 21'sd0;
		scaled_l <= 29'sd0; scaled_r <= 29'sd0;
		out_l <= 16'sd0; out_r <= 16'sd0;
	end else begin
		if (run_wr) begin
			run_rem <= run_cnt;
			no_fifo <= run_no_fifo;
		end

		case (st)
			S_IDLE: begin
				if (ready && run_rem != 16'd0 && (no_fifo || !fifo_full)) begin
					need_two <= ph_next[16];
					res_ph <= ph_next[15:0];
					sample_clk_en <= 1'b1;
					st <= S_STEP1;
				end
			end

			S_STEP1: begin
				if (acc_valid) begin
					ya_l <= yb_l; ya_r <= yb_r;
					yb_l <= acc_l; yb_r <= acc_r;
					if (need_two) begin
						sample_clk_en <= 1'b1;
						st <= S_STEP2;
					end else begin
						st <= S_CALC;
					end
				end
			end

			S_STEP2: begin
				if (acc_valid) begin
					ya_l <= yb_l; ya_r <= yb_r;
					yb_l <= acc_l; yb_r <= acc_r;
					st <= S_CALC;
				end
			end

			S_CALC: begin
				interp_l <= $signed({ ya_l[19], ya_l }) + $signed(prod_l[28:8]);
				interp_r <= $signed({ ya_r[19], ya_r }) + $signed(prod_r[28:8]);
				st <= S_SCALE;
			end

			S_SCALE: begin
				// gain=64 -> *2.0x matching YMF278B/OPL4 FM output level
				scaled_l <= (interp_l * $signed({ 1'b0, gain_c })) >>> 5;
				scaled_r <= (interp_r * $signed({ 1'b0, gain_c })) >>> 5;
				st <= S_PUSH;
			end

			S_PUSH: begin
				if (no_fifo || !fifo_full) begin
					out_l <= sat16(scaled_l);
					out_r <= sat16(scaled_r);
					if (!no_fifo) fifo_we <= 1'b1;
					if (run_rem != 16'd0 && !run_wr)
						run_rem <= run_rem - 16'd1;
					st <= S_IDLE;
				end
			end

			default: st <= S_IDLE;
		endcase
	end
end

endmodule
`default_nettype wire
