`default_nettype none

// Test harness: the ingress as mantis_top wires it, event_fifo into tick_sync.
// EXTRA_EVENT_DELAY puts a register slice on the event path, so the test can
// show the order does not depend on both paths having the same latency.
module tick_sync_tb
  import mantis_pkg::*;
#(
  parameter int unsigned EXTRA_EVENT_DELAY = 0
) (
  input  wire logic                  clk,
  input  wire logic                  rst,
  input  wire logic [15:0]           gate_q4_12,
  input  wire logic                  hb_valid,
  input  wire logic                  gyro_valid,
  input  wire gyro_t                 gyro_data,
  input  wire logic                  ev_valid,
  input  wire event_t                ev_data,
  output logic                       out_valid,
  input  wire logic                  out_ready,
  output item_t                      out_data,
  output logic [TICK_CNT_W-1:0]      ticks,
  output logic [EVENT_CNT_W-1:0]     accepted,
  output logic [EVENT_CNT_W-1:0]     dropped
);
  logic   ev_taken, fifo_valid, fifo_ready, mid_valid, mid_ready;
  event_t fifo_data, mid_data;

  event_fifo #(.DEPTH(16)) u_event_fifo (
    .clk, .rst,
    .ev_valid, .ev_data, .ev_taken,
    .out_valid (fifo_valid), .out_ready (fifo_ready), .out_data (fifo_data),
    .accepted, .dropped
  );

  if (EXTRA_EVENT_DELAY != 0) begin : g_delay
    stream_reg #(.WIDTH($bits(event_t))) u_stream_reg (
      .clk, .rst,
      .in_valid (fifo_valid), .in_ready (fifo_ready), .in_data (fifo_data),
      .out_valid (mid_valid), .out_ready (mid_ready), .out_data (mid_data)
    );
  end else begin : g_direct
    assign mid_valid  = fifo_valid;
    assign mid_data   = fifo_data;
    assign fifo_ready = mid_ready;
  end

  tick_sync u_tick_sync (
    .clk, .rst,
    .gate_q4_12,
    .hb_valid,
    .gyro_valid, .gyro_data,
    .ev_taken,
    .ev_valid (mid_valid), .ev_ready (mid_ready), .ev_data (mid_data),
    .out_valid, .out_ready, .out_data,
    .ticks
  );
endmodule

`default_nettype wire
