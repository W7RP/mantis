`default_nettype none

// Rotation compensation slot. Until Phase 6 it is a one-register pass-through
// whatever ego_comp_en says; the enable and gyro ports are wired now so the
// Phase 6 version drops in without changing mantis_top.
module ego_comp
  import mantis_pkg::*;
(
  input  wire logic  clk,
  input  wire logic  rst,

  // Waived: read from Phase 6, when the correction is built.
  /* verilator lint_off UNUSEDSIGNAL */
  input  wire logic  ego_comp_en,   // cfg
  input  wire logic  gyro_valid,
  input  wire gyro_t gyro_data,
  /* verilator lint_on UNUSEDSIGNAL */

  input  wire logic  in_valid,
  output logic       in_ready,
  input  wire item_t in_data,

  output logic       out_valid,
  input  wire logic  out_ready,
  output item_t      out_data
);
  logic  valid_q;
  // Pure data register; only read while valid_q is set.
  item_t data_q;

  assign in_ready  = !valid_q || out_ready;
  assign out_valid = valid_q;
  assign out_data  = data_q;

  always_ff @(posedge clk) begin
    if (rst) valid_q <= 1'b0;
    else if (in_ready) valid_q <= in_valid;
  end

  always_ff @(posedge clk) begin
    if (in_valid && in_ready) data_q <= in_data;
  end

`ifndef SYNTHESIS
  a_out_stable: assert property (@(posedge clk) disable iff (rst)
    out_valid && !out_ready |=> out_valid && $stable(out_data));
`endif

endmodule

`default_nettype wire
