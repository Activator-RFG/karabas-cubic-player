`timescale 1ns / 1ps
`default_nettype none
/*
 mixer_sdram_arbiter.v - two-master SDRAM arbiter of the TDM mixer (M3a).

 Masters: the CPU (one word or an 8-word burst read, single-word writes) and the
 audio line cache (8-word read bursts, CTI 010). The audio master has priority,
 but the CPU is not starved: it wins as soon as it has waited
 CPU_MAX_STALL - BURST_CLOCKS clocks, and no new audio burst is started while that
 would push its wait past CPU_MAX_STALL. A burst already in flight is never
 preempted, so the actual wait is bounded by CPU_MAX_STALL + (one burst + memory
 latency).

 BURST_CLOCKS is the real cost of one audio burst on player_sdram, not BURST:
 ACTIVE + tRCD + 16 halfword READs of the 32-byte line (one per clock) + CAS/RD_DELAY
 + tRP after the auto precharge is ~25-30 clocks (see player_sdram.v). CPU_MAX_STALL
 must be larger than that, or every audio request looks urgent and the audio master
 starves.

 Handshake, the same on every port (req/grant/valid):
   req + addr       held until grant (the master may drop req after the grant)
   grant            one clock, the request is accepted at this edge
   rvalid + rdata   one pulse per returned word; for a write rvalid is the ack
 A burst is BURST words; the master counts the rvalid pulses.

 Writes carry the CPU's byte select all the way to the memory port (mem_sel), so
 sb/sh in the SDRAM window no longer clobber the neighbouring bytes.

 CPU burst writes (cpu_we=1, cpu_burst=1) are NOT supported: player_sdram writes
 one 32-bit word per transaction. Such a request is granted and rejected in the
 same cycle (cpu_reject=1) and starts no memory transaction; the CPU must check
 cpu_reject and not expect any rvalid words. Single-word writes work normally.

 Memory side: mem_req/mem_grant start a transaction, mem_valid returns one word per
 clock (for a write it is the write acknowledge). The audio path is read-only.
 mem_burst/mem_cti describe the transaction to the memory controller: a burst is
 CTI 010 (an incrementing 8-word/32-byte line fill of player_sdram), a single word is
 CTI 000, so the controller reads exactly what the master counts.

 Watchdog: if the memory does not grant an issued transaction or does not return
 a word within WATCHDOG_CLOCKS, the transaction is aborted, the memory request is
 dropped and cpu_timeout/aud_timeout pulses for the owner, so a dead memory cannot
 hang the CPU forever.
*/
module mixer_sdram_arbiter #(
	parameter ADDR_W = 23,           // word address (32-bit words)
	parameter BURST = 8,             // 32-byte line = 8 words (CTI 010)
	parameter BURST_CLOCKS = 28,     // real clocks of one BURST on player_sdram
	parameter CPU_MAX_STALL = 256,   // clocks a CPU request may wait (>= BURST_CLOCKS)
	parameter WATCHDOG_CLOCKS = 2048
) (
	input  wire clk,
	input  wire reset,

	/* CPU master */
	input  wire cpu_req,
	input  wire cpu_we,
	input  wire cpu_burst,
	input  wire [ADDR_W-1:0] cpu_addr,
	input  wire [31:0] cpu_wdata,
	input  wire [3:0] cpu_sel,        // byte select of a write (sb/sh)
	output reg  cpu_grant,
	output reg  [31:0] cpu_rdata,
	output reg  cpu_rvalid,
	output reg  cpu_reject,          // burst write: granted but not executed
	output reg  cpu_timeout,         // watchdog aborted a CPU transaction

	/* audio master (read bursts) */
	input  wire aud_req,
	input  wire [ADDR_W-1:0] aud_addr,
	output reg  aud_grant,
	output reg  [31:0] aud_rdata,
	output reg  aud_rvalid,
	output reg  aud_timeout,         // watchdog aborted an audio transaction

	/* memory controller */
	output reg  mem_req,
	output reg  mem_we,
	output reg  [ADDR_W-1:0] mem_addr,
	output reg  [31:0] mem_wdata,
	output reg  [3:0] mem_sel,
	output reg  mem_burst,
	output wire [2:0] mem_cti,
	input  wire mem_grant,
	input  wire mem_valid,
	input  wire [31:0] mem_rdata,

	output wire busy
);
	localparam [1:0] A_IDLE = 2'd0, A_ISSUE = 2'd1, A_DATA = 2'd2;

	reg [1:0] ast;
	reg sel_cpu;                     // 1 = the current transaction belongs to the CPU
	reg [4:0] len;                   // words of this transaction
	reg [4:0] beat;
	reg [15:0] cpu_wait;             // clocks the CPU request has been pending
	reg cpu_force;                   // the CPU has waited long enough, it must win
	reg [15:0] wd;                   // watchdog of the current memory transaction

	assign busy = (ast != A_IDLE);

	/* the memory controller needs the burst type at the accept edge: an incrementing
	   8-word line fill is CTI 010, a single word CTI 000 (no wrap, no special cycle) */
	assign mem_cti = mem_burst ? 3'b010 : 3'b000;

	/* a new audio burst costs BURST_CLOCKS (not BURST) plus the memory latency; start
	   one only if the CPU still has that much slack */
	wire cpu_urgent = cpu_force ||
	                  (cpu_req && ((cpu_wait + BURST_CLOCKS) >= CPU_MAX_STALL));

	always @(posedge clk) begin
		if (reset) begin
			ast <= A_IDLE;
			sel_cpu <= 1'b0;
			len <= 5'd1;
			beat <= 5'd0;
			cpu_wait <= 16'd0;
			cpu_force <= 1'b0;
			wd <= 16'd0;
			mem_req <= 1'b0;
			mem_we <= 1'b0;
			mem_addr <= 0;
			mem_wdata <= 32'd0;
			mem_sel <= 4'hF;
			mem_burst <= 1'b0;
			cpu_grant <= 1'b0;
			cpu_rvalid <= 1'b0;
			cpu_rdata <= 32'd0;
			cpu_reject <= 1'b0;
			cpu_timeout <= 1'b0;
			aud_grant <= 1'b0;
			aud_rvalid <= 1'b0;
			aud_rdata <= 32'd0;
			aud_timeout <= 1'b0;
		end else begin
			cpu_grant <= 1'b0;
			cpu_rvalid <= 1'b0;
			cpu_reject <= 1'b0;
			cpu_timeout <= 1'b0;
			aud_grant <= 1'b0;
			aud_rvalid <= 1'b0;
			aud_timeout <= 1'b0;

			/* fairness: count the wait, force the CPU when it runs out of slack */
			if (cpu_grant || !cpu_req) begin
				cpu_wait <= 16'd0;
				cpu_force <= 1'b0;
			end else begin
				if (cpu_wait != 16'hFFFF) cpu_wait <= cpu_wait + 1'b1;
				if (!cpu_force && ((cpu_wait + 1'b1) >= CPU_MAX_STALL))
					cpu_force <= 1'b1;
			end

			case (ast)
				A_IDLE: begin
					wd <= 16'd0;
					if (aud_req && !cpu_urgent) begin
						sel_cpu <= 1'b0;
						len <= BURST;
						mem_addr <= aud_addr;
						mem_we <= 1'b0;
						mem_wdata <= 32'd0;
						mem_sel <= 4'hF;
						mem_burst <= 1'b1;
						mem_req <= 1'b1;
						aud_grant <= 1'b1;
						ast <= A_ISSUE;
					end else if (cpu_req) begin
						if (cpu_we && cpu_burst) begin
							/* explicit reject: no transaction, grant+reject pulse */
							cpu_grant <= 1'b1;
							cpu_reject <= 1'b1;
							ast <= A_IDLE;
						end else begin
							sel_cpu <= 1'b1;
							len <= (cpu_we || !cpu_burst) ? 5'd1 : BURST;
							mem_addr <= cpu_addr;
							mem_we <= cpu_we;
							mem_wdata <= cpu_wdata;
							mem_sel <= cpu_sel;      /* sb/sh: only the addressed bytes */
							mem_burst <= cpu_we ? 1'b0 : cpu_burst;
							mem_req <= 1'b1;
							cpu_grant <= 1'b1;
							ast <= A_ISSUE;
						end
					end
				end

				A_ISSUE: if (mem_grant) begin
					mem_req <= 1'b0;
					beat <= 5'd0;
					wd <= 16'd0;
					ast <= A_DATA;
				end else if (wd >= (WATCHDOG_CLOCKS - 1)) begin
					mem_req <= 1'b0;
					wd <= 16'd0;
					ast <= A_IDLE;
					if (sel_cpu) cpu_timeout <= 1'b1;
					else aud_timeout <= 1'b1;
				end else
					wd <= wd + 1'b1;

				A_DATA: if (mem_valid) begin
					wd <= 16'd0;
					if (sel_cpu) begin
						cpu_rdata <= mem_rdata;
						cpu_rvalid <= 1'b1;
					end else begin
						aud_rdata <= mem_rdata;
						aud_rvalid <= 1'b1;
					end
					if (beat == (len - 5'd1)) begin
						mem_req <= 1'b0;
						ast <= A_IDLE;
					end else
						beat <= beat + 5'd1;
				end else if (wd >= (WATCHDOG_CLOCKS - 1)) begin
					mem_req <= 1'b0;
					wd <= 16'd0;
					ast <= A_IDLE;
					if (sel_cpu) cpu_timeout <= 1'b1;
					else aud_timeout <= 1'b1;
				end else
					wd <= wd + 1'b1;

				default: ast <= A_IDLE;
			endcase
		end
	end
endmodule
