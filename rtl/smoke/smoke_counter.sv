// Toolchain check only. Delete after Phase 0.
`default_nettype none

module smoke_counter (
  input  wire logic  clk,
  input  wire logic  rst,
  input  wire logic  en,
  output logic [7:0] count_q  // wraps at 255
);
  always_ff @(posedge clk) begin
    if (rst)     count_q <= '0;
    else if (en) count_q <= count_q + 8'd1;
  end
endmodule

`default_nettype wire
