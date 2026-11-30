`default_nettype none

// One decision per closed tick (model.fixed_model.run): sums of the per-tick
// looming counts over the last window_ticks ticks, the rotation gate held for
// gate_hold_ticks after the last fast tick, the alarm and the side.
module looming_detect
  import mantis_pkg::*;
(
  input  wire logic                    clk,
  input  wire logic                    rst,

  input  wire logic [5:0]              window_ticks,     // cfg, clamped to 1..WINDOW_TICKS_MAX
  input  wire logic [7:0]              gate_hold_ticks,  // cfg
  input  wire logic [WINDOW_CNT_W-1:0] count_threshold,  // cfg

  input  wire logic                    in_valid,
  output logic                         in_ready,
  input  wire tick_counts_t            in_data,

  output logic                         out_valid,
  input  wire logic                    out_ready,
  output decision_t                    out_data,

  output logic [ALARM_CNT_W-1:0]       alarms            // rising alarms; saturates
);
  localparam int unsigned PTR_W = $clog2(WINDOW_TICKS_MAX);
  localparam logic [5:0] W_MAX = 6'(WINDOW_TICKS_MAX);

  // Per-tick counts of the last WINDOW_TICKS_MAX ticks. Not reset: an entry is
  // read only once seen_q shows it was written since reset.
  logic [PER_TICK_W-1:0] hist_roi_q [WINDOW_TICKS_MAX];
  logic [PER_TICK_W-1:0] hist_left_q [WINDOW_TICKS_MAX];
  logic [PER_TICK_W-1:0] hist_right_q [WINDOW_TICKS_MAX];

  logic [PTR_W-1:0]        wr_ptr_q, rd_ptr;   // wrap at WINDOW_TICKS_MAX
  logic [5:0]              seen_q;    // ticks since reset, saturates at WINDOW_TICKS_MAX
  logic [5:0]              w;
  logic [WINDOW_CNT_W-1:0] sum_roi_q, sum_left_q, sum_right_q;
  logic [WINDOW_CNT_W-1:0] sum_roi, sum_left, sum_right;
  logic [PER_TICK_W-1:0]   old_roi, old_left, old_right;
  logic [7:0]              hold_q;
  logic                    gate, alarm, take, prev_alarm_q, out_valid_q;
  side_e                   side;
  decision_t               out_q;
  logic [ALARM_CNT_W-1:0]  alarms_q;

  assign w        = (window_ticks == '0) ? 6'd1 : (window_ticks > W_MAX) ? W_MAX : window_ticks;
  assign rd_ptr   = wr_ptr_q - PTR_W'(w);
  assign in_ready = !out_valid_q || out_ready;
  assign take     = in_valid && in_ready;

  always_comb begin
    old_roi   = '0;
    old_left  = '0;
    old_right = '0;
    if (seen_q >= w) begin
      old_roi   = hist_roi_q[rd_ptr];
      old_left  = hist_left_q[rd_ptr];
      old_right = hist_right_q[rd_ptr];
    end
    sum_roi   = sum_roi_q + WINDOW_CNT_W'(in_data.roi) - WINDOW_CNT_W'(old_roi);
    sum_left  = sum_left_q + WINDOW_CNT_W'(in_data.left) - WINDOW_CNT_W'(old_left);
    sum_right = sum_right_q + WINDOW_CNT_W'(in_data.right) - WINDOW_CNT_W'(old_right);

    gate  = in_data.gyro_fast || hold_q != '0;
    alarm = sum_roi >= count_threshold && !gate;
    if (sum_left > sum_right)      side = SIDE_RIGHT;
    else if (sum_right > sum_left) side = SIDE_LEFT;
    else                           side = SIDE_NONE;
  end

  always_ff @(posedge clk) begin
    if (take) begin
      hist_roi_q[wr_ptr_q]   <= in_data.roi;
      hist_left_q[wr_ptr_q]  <= in_data.left;
      hist_right_q[wr_ptr_q] <= in_data.right;
    end
  end

  always_ff @(posedge clk) begin
    if (rst) begin
      wr_ptr_q     <= '0;
      seen_q       <= '0;
      sum_roi_q    <= '0;
      sum_left_q   <= '0;
      sum_right_q  <= '0;
      hold_q       <= '0;
      prev_alarm_q <= 1'b0;
      alarms_q     <= '0;
      out_valid_q  <= 1'b0;
    end else begin
      if (out_ready) out_valid_q <= 1'b0;
      if (take) begin
        wr_ptr_q    <= wr_ptr_q + PTR_W'(1);
        if (seen_q != W_MAX) seen_q <= seen_q + 6'd1;
        sum_roi_q   <= sum_roi;
        sum_left_q  <= sum_left;
        sum_right_q <= sum_right;
        if (in_data.gyro_fast)  hold_q <= gate_hold_ticks;
        else if (hold_q != '0)  hold_q <= hold_q - 8'd1;
        prev_alarm_q <= alarm;
        if (alarm && !prev_alarm_q && alarms_q != '1) alarms_q <= alarms_q + ALARM_CNT_W'(1);
        out_valid_q <= 1'b1;
      end
    end
  end

  // Pure data: only read while out_valid_q is set.
  always_ff @(posedge clk) begin
    if (take) begin
      out_q.alarm       <= alarm;
      out_q.side        <= side;
      out_q.gate        <= gate;
      out_q.count       <= sum_roi;
      out_q.left        <= sum_left;
      out_q.right       <= sum_right;
      out_q.newest_t_us <= in_data.newest_t_us;
    end
  end

  assign out_valid = out_valid_q;
  assign out_data  = out_q;
  assign alarms    = alarms_q;

`ifndef SYNTHESIS
  a_out_stable: assert property (@(posedge clk) disable iff (rst)
    out_valid && !out_ready |=> out_valid && $stable(out_data));
  a_sums_never_wrap: assert property (@(posedge clk) disable iff (rst)
    take |-> sum_roi_q + WINDOW_CNT_W'(in_data.roi) >= WINDOW_CNT_W'(old_roi));
`endif

endmodule

`default_nettype wire
