`default_nettype none

// Ingress buffer for the camera port. The port has no ready: an event offered
// while the buffer is full is dropped and counted, never back-pressured
// (decision 15). Each event is stored with its tick tag from tick_sync.
module event_fifo
  import mantis_pkg::*;
#(
  parameter int unsigned DEPTH = 512,
  parameter int unsigned TAG_W = 4,
  parameter int unsigned CNT_W = EVENT_CNT_W
) (
  input  wire logic             clk,
  input  wire logic             rst,

  input  wire logic             ev_valid,
  input  wire event_t           ev_data,
  input  wire logic [TAG_W-1:0] ev_tag,

  output logic                  out_valid,
  input  wire logic             out_ready,
  output event_t                out_data,
  output logic [TAG_W-1:0]      out_tag,

  output logic [CNT_W-1:0]      accepted,  // saturates
  output logic [CNT_W-1:0]      dropped    // saturates
);
  localparam int unsigned WIDTH = TAG_W + $bits(event_t);

  logic             full;
  logic [WIDTH-1:0] fifo_out;
  logic [CNT_W-1:0] accepted_q, dropped_q;

  sync_fifo #(.WIDTH(WIDTH), .DEPTH(DEPTH)) u_sync_fifo (
    .clk,
    .rst,
    .in_valid  (ev_valid),
    .in_data   ({ev_tag, ev_data}),
    .in_full   (full),
    .out_valid,
    .out_ready,
    .out_data  (fifo_out)
  );

  assign {out_tag, out_data} = fifo_out;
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
