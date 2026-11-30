`default_nettype none

// Ingress buffer for the camera port. The port has no ready: an event offered
// while the buffer is full is dropped and counted, never back-pressured
// (decision 15).
module event_fifo
  import mantis_pkg::*;
#(
  parameter int unsigned DEPTH = 512,
  parameter int unsigned CNT_W = EVENT_CNT_W
) (
  input  wire logic        clk,
  input  wire logic        rst,

  input  wire logic        ev_valid,
  input  wire event_t      ev_data,
  output logic             ev_taken,   // the event offered this cycle was stored

  output logic             out_valid,
  input  wire logic        out_ready,
  output event_t           out_data,

  output logic [CNT_W-1:0] accepted,   // saturates
  output logic [CNT_W-1:0] dropped     // saturates
);
  logic             full;
  logic [CNT_W-1:0] accepted_q, dropped_q;

  sync_fifo #(.WIDTH($bits(event_t)), .DEPTH(DEPTH)) u_sync_fifo (
    .clk,
    .rst,
    .in_valid  (ev_valid),
    .in_data   (ev_data),
    .in_full   (full),
    .out_valid,
    .out_ready,
    .out_data
  );

  assign ev_taken = ev_valid && !full;
  assign accepted = accepted_q;
  assign dropped  = dropped_q;

  always_ff @(posedge clk) begin
    if (rst) begin
      accepted_q <= '0;
      dropped_q  <= '0;
    end else if (ev_valid) begin
      if (full) begin
        if (dropped_q != '1) dropped_q <= dropped_q + CNT_W'(1);
      end else begin
        if (accepted_q != '1) accepted_q <= accepted_q + CNT_W'(1);
      end
    end
  end

endmodule

`default_nettype wire
