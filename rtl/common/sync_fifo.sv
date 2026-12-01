`default_nettype none

// First-word-fall-through FIFO with a registered read, so the memory maps to
// block RAM or LUT RAM. Holds up to DEPTH + 2 words (memory plus two output
// stages). in_full refers to the memory only. A push while full is a caller
// error; event_fifo checks full before pushing.
module sync_fifo #(
  parameter int unsigned WIDTH = 8,
  parameter int unsigned DEPTH = 16
) (
  input  wire logic             clk,
  input  wire logic             rst,

  input  wire logic             in_valid,
  input  wire logic [WIDTH-1:0] in_data,
  output logic                  in_full,

  output logic                  out_valid,
  input  wire logic             out_ready,
  output logic [WIDTH-1:0]      out_data
);
  localparam int unsigned AW = $clog2(DEPTH);

  logic [WIDTH-1:0] mem [DEPTH];
  logic [AW-1:0]    wr_ptr_q, rd_ptr_q;
  logic [AW:0]      count_q;
  // Pure data registers; their valid flags are reset.
  logic [WIDTH-1:0] ram_q, out_q;
  logic             ram_valid_q, out_valid_q;

  logic push, rd_en, move;

  assign in_full  = (count_q == (AW + 1)'(DEPTH));
  assign push     = in_valid && !in_full;
  assign move     = ram_valid_q && (!out_valid_q || out_ready);
  assign rd_en    = (count_q != '0) && (!ram_valid_q || move);
  assign out_valid = out_valid_q;
  assign out_data  = out_q;

  always_ff @(posedge clk) begin
    if (push) mem[wr_ptr_q] <= in_data;
    if (rd_en) ram_q <= mem[rd_ptr_q];
    if (move) out_q <= ram_q;
  end

  always_ff @(posedge clk) begin
    if (rst) begin
      wr_ptr_q    <= '0;
      rd_ptr_q    <= '0;
      count_q     <= '0;
      ram_valid_q <= 1'b0;
      out_valid_q <= 1'b0;
    end else begin
      if (push) wr_ptr_q <= wr_ptr_q + AW'(1);
      if (rd_en) rd_ptr_q <= rd_ptr_q + AW'(1);
      count_q <= count_q + (AW + 1)'(push) - (AW + 1)'(rd_en);
      if (rd_en)     ram_valid_q <= 1'b1;
      else if (move) ram_valid_q <= 1'b0;
      if (move)           out_valid_q <= 1'b1;
      else if (out_ready) out_valid_q <= 1'b0;
    end
  end

`ifndef SYNTHESIS
  // The pointers wrap at DEPTH, so it must be a power of two.
  if (DEPTH != (1 << AW)) begin : g_depth_check
    $fatal(1, "sync_fifo DEPTH must be a power of two");
  end
  a_out_stable: assert property (@(posedge clk) disable iff (rst)
    out_valid && !out_ready |=> out_valid && $stable(out_data));
  a_count_in_range: assert property (@(posedge clk) disable iff (rst) count_q <= (AW + 1)'(DEPTH));
`endif

endmodule

`default_nettype wire
