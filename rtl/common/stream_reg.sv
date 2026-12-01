`default_nettype none

// Two-entry register slice (skid buffer): one word per cycle, and in_ready
// and the output both come straight from registers, which cuts long
// combinational paths between stages.
module stream_reg #(
  parameter int unsigned WIDTH = 8
) (
  input  wire logic             clk,
  input  wire logic             rst,

  input  wire logic             in_valid,
  output logic                  in_ready,
  input  wire logic [WIDTH-1:0] in_data,

  output logic                  out_valid,
  input  wire logic             out_ready,
  output logic [WIDTH-1:0]      out_data
);
  logic             main_valid_q, skid_valid_q;
  // Pure data registers; read only while their valid flag is set.
  logic [WIDTH-1:0] main_q, skid_q;

  assign in_ready  = !skid_valid_q;
  assign out_valid = main_valid_q;
  assign out_data  = main_q;

  always_ff @(posedge clk) begin
    if (rst) begin
      main_valid_q <= 1'b0;
      skid_valid_q <= 1'b0;
    end else if (!main_valid_q || out_ready) begin
      main_valid_q <= skid_valid_q || in_valid;
      skid_valid_q <= 1'b0;
    end else if (in_valid && in_ready) begin
      skid_valid_q <= 1'b1;
    end
  end

  always_ff @(posedge clk) begin
    if (!main_valid_q || out_ready) begin
      main_q <= skid_valid_q ? skid_q : in_data;
    end else if (in_valid && in_ready) begin
      skid_q <= in_data;
    end
  end

`ifndef SYNTHESIS
  a_out_stable: assert property (@(posedge clk) disable iff (rst)
    out_valid && !out_ready |=> out_valid && $stable(out_data));
`endif

endmodule

`default_nettype wire
