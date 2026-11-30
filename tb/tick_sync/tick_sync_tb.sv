`default_nettype none

// Test harness: the ingress as mantis_top wires it, event_fifo into tick_sync.
module tick_sync_tb
  import mantis_pkg::*;
(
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
  localparam int unsigned TAG_W = 4;

  logic [TAG_W-1:0] tag, fifo_tag;
  logic             fifo_valid, fifo_ready;
  event_t           fifo_data;

  event_fifo #(.DEPTH(16), .TAG_W(TAG_W)) u_event_fifo (
    .clk, .rst,
    .ev_valid, .ev_data, .ev_tag (tag),
    .out_valid (fifo_valid), .out_ready (fifo_ready), .out_data (fifo_data), .out_tag (fifo_tag),
    .accepted, .dropped
  );

  tick_sync #(.TAG_W(TAG_W)) u_tick_sync (
    .clk, .rst,
    .gate_q4_12,
    .hb_valid,
    .gyro_valid, .gyro_data,
    .ev_tag (tag),
    .ev_valid (fifo_valid), .ev_ready (fifo_ready), .ev_data (fifo_data), .ev_data_tag (fifo_tag),
    .out_valid, .out_ready, .out_data,
    .ticks
  );
endmodule

`default_nettype wire
