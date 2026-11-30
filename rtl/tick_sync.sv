`default_nettype none

// Puts the heartbeat in order with the events (decision 32, decision 33).
// Each event is tagged at the input with the number of heartbeats seen so far
// (mod 2^TAG_W). Each heartbeat queues a tick marker that carries whether any
// gyro sample since the previous heartbeat exceeded the gate rate, and the
// newest gyro time. The merge passes events of the current tick, then that
// tick's marker. A sample in the same cycle as a heartbeat belongs to the tick
// the heartbeat closes. The marker queue and the event FIFO are the same
// sync_fifo, so a marker never becomes visible before an event pushed in the
// same cycle or earlier.
module tick_sync
  import mantis_pkg::*;
#(
  parameter int unsigned TAG_W = 4,
  parameter int unsigned MARKER_DEPTH = 8
) (
  input  wire logic             clk,
  input  wire logic             rst,

  input  wire logic [15:0]      gate_q4_12,  // cfg: unsigned Q4.12 rad/s

  input  wire logic             hb_valid,

  input  wire logic             gyro_valid,
  input  wire gyro_t            gyro_data,

  output logic [TAG_W-1:0]      ev_tag,      // tag for an event offered this cycle

  input  wire logic             ev_valid,
  output logic                  ev_ready,
  input  wire event_t           ev_data,
  input  wire logic [TAG_W-1:0] ev_data_tag,

  output logic                  out_valid,
  input  wire logic             out_ready,
  output item_t                 out_data,

  output logic [TICK_CNT_W-1:0] ticks        // heartbeats seen; saturates
);
  localparam int unsigned MARKER_W = 2 + T_US_W;

  logic [TAG_W-1:0]      tick_in_q, cur_q;
  logic                  fast_q, gyro_seen_q;
  logic [T_US_W-1:0]     gyro_t_q;
  logic [TICK_CNT_W-1:0] ticks_q;

  logic                  fast_now, marker_full, push_marker;
  logic                  marker_valid, marker_ready, take_event;
  logic [MARKER_W-1:0]   marker_in, marker_out;
  logic [16:0]           abs_wx, abs_wy, abs_wz;

  function automatic logic [16:0] abs17(input rate_q4_12_t w);
    return w[15] ? 17'(-$signed({w[15], w})) : {1'b0, w};
  endfunction

  assign abs_wx   = abs17(gyro_data.wx);
  assign abs_wy   = abs17(gyro_data.wy);
  assign abs_wz   = abs17(gyro_data.wz);
  assign fast_now = gyro_valid && (abs_wx > {1'b0, gate_q4_12} || abs_wy > {1'b0, gate_q4_12} ||
                                   abs_wz > {1'b0, gate_q4_12});

  assign push_marker = hb_valid && !marker_full;
  assign marker_in   = {fast_q || fast_now,
                        gyro_seen_q || gyro_valid,
                        gyro_valid ? gyro_data.t_us : gyro_t_q};
  assign ev_tag      = tick_in_q;
  assign ticks       = ticks_q;

  sync_fifo #(.WIDTH(MARKER_W), .DEPTH(MARKER_DEPTH)) u_marker_fifo (
    .clk,
    .rst,
    .in_valid  (push_marker),
    .in_data   (marker_in),
    .in_full   (marker_full),
    .out_valid (marker_valid),
    .out_ready (marker_ready),
    .out_data  (marker_out)
  );

  assign take_event   = ev_valid && (ev_data_tag == cur_q);
  assign ev_ready     = take_event && out_ready;
  assign marker_ready = !take_event && out_ready;

  always_comb begin
    out_data = '0;
    if (take_event) begin
      out_valid       = 1'b1;
      out_data.t_valid = 1'b1;
      out_data.ev     = ev_data;
    end else begin
      out_valid          = marker_valid;
      out_data.is_tick   = 1'b1;
      out_data.gyro_fast = marker_out[MARKER_W-1];
      out_data.t_valid   = marker_out[T_US_W];
      out_data.ev.t_us   = marker_out[T_US_W-1:0];
    end
  end

  always_ff @(posedge clk) begin
    if (rst) begin
      tick_in_q   <= '0;
      cur_q       <= '0;
      fast_q      <= 1'b0;
      gyro_seen_q <= 1'b0;
      gyro_t_q    <= '0;
      ticks_q     <= '0;
    end else begin
      if (gyro_valid) begin
        gyro_seen_q <= 1'b1;
        gyro_t_q    <= gyro_data.t_us;
      end
      // A heartbeat that finds the marker queue full is merged into the next
      // tick (its fast flag stays pending); a_marker_not_lost shows it never happens.
      if (push_marker) begin
        tick_in_q <= tick_in_q + TAG_W'(1);
        fast_q    <= 1'b0;
      end else if (fast_now) begin
        fast_q <= 1'b1;
      end
      if (hb_valid && ticks_q != '1) ticks_q <= ticks_q + TICK_CNT_W'(1);
      if (marker_valid && marker_ready) cur_q <= cur_q + TAG_W'(1);
    end
  end

`ifndef SYNTHESIS
  // Heartbeats are 200,000 cycles apart and the pipeline drains a full event
  // FIFO in far fewer, so the marker queue cannot fill.
  a_marker_not_lost: assert property (@(posedge clk) disable iff (rst) !(hb_valid && marker_full));
  // An event of a later tick can only be at the head once that tick's marker
  // is waiting; otherwise a marker was lost or overtook an event.
  a_marker_before_next_tick: assert property (@(posedge clk) disable iff (rst)
    ev_valid && ev_data_tag != cur_q |-> marker_valid);
  a_out_stable: assert property (@(posedge clk) disable iff (rst)
    out_valid && !out_ready |=> out_valid && $stable(out_data));
`endif

endmodule

`default_nettype wire
