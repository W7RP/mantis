`default_nettype none

// Puts the heartbeat in order with the events (decisions 32 and 36). Each
// heartbeat queues a tick marker that carries whether any gyro sample since
// the previous heartbeat exceeded the gate rate, the newest gyro time, and
// how many events the FIFO had taken up to and including that heartbeat's
// cycle. The merge passes events until that many have left, then the marker,
// so the order holds whatever the latency of the event path. A sample in the
// same cycle as a heartbeat belongs to the tick the heartbeat closes.
module tick_sync
  import mantis_pkg::*;
#(
  parameter int unsigned MARKER_DEPTH = 8,
  // Running event counts wrap; they only need to cover the events in flight
  // between the FIFO input and this merge (at most 514).
  parameter int unsigned SEQ_W = 16
) (
  input  wire logic             clk,
  input  wire logic             rst,

  input  wire logic [15:0]      gate_q4_12,  // cfg: unsigned Q4.12 rad/s

  input  wire logic             hb_valid,

  input  wire logic             gyro_valid,
  input  wire gyro_t            gyro_data,

  input  wire logic             ev_taken,    // event_fifo took an event this cycle

  input  wire logic             ev_valid,
  output logic                  ev_ready,
  input  wire event_t           ev_data,

  output logic                  out_valid,
  input  wire logic             out_ready,
  output item_t                 out_data,

  output logic [TICK_CNT_W-1:0] ticks        // heartbeats seen; saturates
);
  localparam int unsigned MARKER_W = 2 + SEQ_W + T_US_W;

  logic [SEQ_W-1:0]      in_seq_q, out_seq_q;  // events taken in / passed out; wrap
  logic [3:0]            pending_q;            // markers queued, at most MARKER_DEPTH + 2
  logic                  held_q;               // an event was offered and not taken
  logic                  fast_q, gyro_seen_q;
  logic [T_US_W-1:0]     gyro_t_q;
  logic [TICK_CNT_W-1:0] ticks_q;

  logic                  fast_now, marker_full, push_marker;
  logic                  marker_valid, marker_ready, marker_due, take_event, take_marker;
  logic [MARKER_W-1:0]   marker_in, marker_out;
  logic [SEQ_W-1:0]      marker_seq;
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
                        in_seq_q + SEQ_W'(ev_taken),
                        gyro_valid ? gyro_data.t_us : gyro_t_q};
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

  assign marker_seq   = marker_out[T_US_W +: SEQ_W];
  // The marker at the head is due once every event of its tick has passed.
  // While a queued marker is not yet visible nothing passes, since the next
  // event may belong to a later tick.
  assign marker_due   = marker_valid && out_seq_q == marker_seq;
  assign take_marker  = marker_due && !(held_q && ev_valid);
  // An event already offered stays offered: it was at the head before any
  // newer marker existed, so it belongs before it.
  assign take_event   = ev_valid && (held_q || pending_q == '0 || (marker_valid && !marker_due));
  assign ev_ready     = take_event && out_ready;
  assign marker_ready = take_marker && out_ready;

  always_comb begin
    out_data  = '0;
    out_valid = 1'b0;
    if (take_marker) begin
      out_valid          = 1'b1;
      out_data.is_tick   = 1'b1;
      out_data.gyro_fast = marker_out[MARKER_W-1];
      out_data.t_valid   = marker_out[MARKER_W-2];
      out_data.ev.t_us   = marker_out[T_US_W-1:0];
    end else if (take_event) begin
      out_valid        = 1'b1;
      out_data.t_valid = 1'b1;
      out_data.ev      = ev_data;
    end
  end

  always_ff @(posedge clk) begin
    if (rst) begin
      in_seq_q    <= '0;
      out_seq_q   <= '0;
      pending_q   <= '0;
      held_q      <= 1'b0;
      fast_q      <= 1'b0;
      gyro_seen_q <= 1'b0;
      gyro_t_q    <= '0;
      ticks_q     <= '0;
    end else begin
      if (gyro_valid) begin
        gyro_seen_q <= 1'b1;
        gyro_t_q    <= gyro_data.t_us;
      end
      if (ev_taken) in_seq_q <= in_seq_q + SEQ_W'(1);
      pending_q <= pending_q + 4'(push_marker) - 4'(marker_valid && marker_ready);
      held_q    <= take_event && !out_ready;
      if (ev_valid && ev_ready) out_seq_q <= out_seq_q + SEQ_W'(1);
      // A heartbeat that finds the marker queue full is merged into the next
      // tick (its fast flag stays pending); a_marker_not_lost shows it never happens.
      if (push_marker) fast_q <= 1'b0;
      else if (fast_now) fast_q <= 1'b1;
      if (hb_valid && ticks_q != '1) ticks_q <= ticks_q + TICK_CNT_W'(1);
    end
  end

`ifndef SYNTHESIS
  // Heartbeats are 200,000 cycles apart and the pipeline drains a full event
  // FIFO in far fewer, so the marker queue cannot fill.
  a_marker_not_lost: assert property (@(posedge clk) disable iff (rst) !(hb_valid && marker_full));
  // Passing a marker's count would mean an event of a later tick went first.
  a_events_never_pass_a_marker: assert property (@(posedge clk) disable iff (rst)
    marker_valid && ev_valid && ev_ready |-> out_seq_q != marker_seq);
  a_pending_in_range: assert property (@(posedge clk) disable iff (rst)
    pending_q <= 4'(MARKER_DEPTH + 2));
  if (MARKER_DEPTH + 2 > 15) begin : g_pending_width_check
    $fatal(1, "tick_sync pending_q is too narrow for MARKER_DEPTH");
  end
  a_out_stable: assert property (@(posedge clk) disable iff (rst)
    out_valid && !out_ready |=> out_valid && $stable(out_data));
`endif

endmodule

`default_nettype wire
