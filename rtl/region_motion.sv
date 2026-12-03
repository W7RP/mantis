`default_nettype none

// Time surface of the filtered events (pixel_age_map, K = 4) and the time to
// contact each event sees (model.fixed_model.run, tau). Counts looming events
// per tick in the corridor and in each upper half, and hands the counts on
// when the tick's marker arrives.
//
// gx, gy: signed map units, the newer axis neighbour's age (negative when it
// is on the + side), 0 when both are older than age_max.
// tau = gx * cx + gy * cy, signed, 16 us units (map unit x half pixel); with
// 17-bit gradients and 8-bit centred coordinates it needs 26 bits for any cfg.
module region_motion
  import mantis_pkg::*;
(
  input  wire logic                    clk,
  input  wire logic                    rst,

  input  wire logic [COORD_W-1:0]      roi_col_min,  // cfg
  input  wire logic [COORD_W-1:0]      roi_col_max,
  input  wire logic [COORD_W:0]        roi_row_max,
  input  wire logic [STAMP_W-1:0]      age_max,
  input  wire logic signed [TTC_W-1:0] tau_min,
  input  wire logic signed [TTC_W-1:0] tau_max,
  input  wire logic [CENTRED_W-2:0]    lever_min,    // half pixels (decision 41)

  input  wire logic                    in_valid,
  output logic                         in_ready,
  input  wire item_t                   in_data,

  output logic                         out_valid,
  input  wire logic                    out_ready,
  output tick_counts_t                 out_data
);
  localparam int unsigned K = 4;
  localparam int unsigned GRAD_W = STAMP_W + 1;
  localparam int unsigned PROD_W = GRAD_W + CENTRED_W;
  localparam int unsigned TAU_W = PROD_W + 1;
  localparam logic [COORD_W-1:0] HALF_PX = 7'd64;

  logic                      map_valid, map_ready;
  // Waived: t_valid, pol and the reserved bit only matter inside the map.
  /* verilator lint_off UNUSEDSIGNAL */
  item_t                     map_data;
  /* verilator lint_on UNUSEDSIGNAL */
  logic [K-1:0][STAMP_W-1:0] ages;

  pixel_age_map #(.K(K)) u_pixel_age_map (
    .clk,
    .rst,
    .in_valid,
    .in_ready,
    .in_data,
    .out_valid (map_valid),
    .out_ready (map_ready),
    .out_data  (map_data),
    .out_ages  (ages)
  );

  function automatic logic signed [GRAD_W-1:0] gradient(input logic [STAMP_W-1:0] minus_side,
                                                        input logic [STAMP_W-1:0] plus_side,
                                                        input logic [STAMP_W-1:0] limit);
    logic [STAMP_W-1:0] newer;
    newer = (minus_side <= plus_side) ? minus_side : plus_side;
    if (newer > limit) return '0;
    return (minus_side <= plus_side) ? $signed({1'b0, minus_side}) : -$signed({1'b0, plus_side});
  endfunction

  // 2 * c - 127 lies in [-127, 127], so 8-bit wrapping arithmetic is exact.
  function automatic logic signed [CENTRED_W-1:0] centred(input logic [COORD_W-1:0] c);
    return $signed({c, 1'b0} - 8'd127);
  endfunction

  // An axis term counts only at |centred| >= lever_min half pixels (decision 41).
  // |2c - 127| is 127 - 2c below the centre and 2c - 127 above it.
  function automatic logic far_enough(input logic [COORD_W-1:0] c, input logic [CENTRED_W-2:0] limit);
    logic [CENTRED_W-2:0] offset;
    offset = c[COORD_W-1] ? {c[COORD_W-2:0], 1'b1} : ~{c[COORD_W-2:0], 1'b0};
    return offset >= limit;
  endfunction

  // Pipeline: stage 1 gradients and regions, stage 2 products, then tau and counts.
  logic en;
  logic                         v1_q, v2_q;
  logic                         tick1_q, tick2_q, fast1_q, fast2_q;
  logic [T_US_W-1:0]            t1_q, t2_q;
  logic signed [GRAD_W-1:0]     gx_q, gy_q;
  logic signed [CENTRED_W-1:0]  cx_q, cy_q;
  logic                         roi1_q, left1_q, right1_q, roi2_q, left2_q, right2_q;
  logic signed [PROD_W-1:0]     px_q, py_q;

  logic signed [TAU_W-1:0]      tau;
  logic                         looming, event_now, tick_now;
  logic                         upper;

  logic [PER_TICK_W-1:0]        roi_cnt_q, left_cnt_q, right_cnt_q;
  logic [T_US_W-1:0]            newest_q;
  logic                         out_valid_q;
  tick_counts_t                 out_q;

  assign en        = !(v2_q && tick2_q && out_valid_q && !out_ready);
  assign map_ready = en;
  assign upper     = {1'b0, map_data.ev.y} < roi_row_max;

  always_ff @(posedge clk) begin
    if (rst) begin
      v1_q <= 1'b0;
      v2_q <= 1'b0;
    end else if (en) begin
      v1_q <= map_valid;
      v2_q <= v1_q;
    end
  end

  // Pure data registers, read only while their stage's valid is set.
  always_ff @(posedge clk) begin
    if (en) begin
      tick1_q  <= map_data.is_tick;
      fast1_q  <= map_data.gyro_fast;
      t1_q     <= map_data.ev.t_us;
      gx_q     <= far_enough(map_data.ev.x, lever_min) ? gradient(ages[0], ages[1], age_max) : '0;
      gy_q     <= far_enough(map_data.ev.y, lever_min) ? gradient(ages[2], ages[3], age_max) : '0;
      cx_q     <= centred(map_data.ev.x);
      cy_q     <= centred(map_data.ev.y);
      roi1_q   <= upper && map_data.ev.x >= roi_col_min && map_data.ev.x <= roi_col_max;
      left1_q  <= upper && map_data.ev.x < HALF_PX;
      right1_q <= upper && map_data.ev.x >= HALF_PX;

      tick2_q  <= tick1_q;
      fast2_q  <= fast1_q;
      t2_q     <= t1_q;
      px_q     <= PROD_W'(gx_q) * PROD_W'(cx_q);
      py_q     <= PROD_W'(gy_q) * PROD_W'(cy_q);
      roi2_q   <= roi1_q;
      left2_q  <= left1_q;
      right2_q <= right1_q;
    end
  end

  assign tau       = TAU_W'(px_q) + TAU_W'(py_q);
  assign looming   = tau >= TAU_W'(tau_min) && tau <= TAU_W'(tau_max);
  assign event_now = en && v2_q && !tick2_q;
  assign tick_now  = en && v2_q && tick2_q;

  function automatic logic [PER_TICK_W-1:0] bump(input logic [PER_TICK_W-1:0] c, input logic hit);
    return (hit && c != '1) ? c + PER_TICK_W'(1) : c;
  endfunction

  always_ff @(posedge clk) begin
    if (rst) begin
      roi_cnt_q   <= '0;
      left_cnt_q  <= '0;
      right_cnt_q <= '0;
      newest_q    <= '0;
      out_valid_q <= 1'b0;
    end else begin
      if (out_ready) out_valid_q <= 1'b0;
      if (event_now) begin
        roi_cnt_q   <= bump(roi_cnt_q, looming && roi2_q);
        left_cnt_q  <= bump(left_cnt_q, looming && left2_q);
        right_cnt_q <= bump(right_cnt_q, looming && right2_q);
        newest_q    <= t2_q;
      end
      if (tick_now) begin
        roi_cnt_q   <= '0;
        left_cnt_q  <= '0;
        right_cnt_q <= '0;
        out_valid_q <= 1'b1;
      end
    end
  end

  // Pure data: only read while out_valid_q is set.
  always_ff @(posedge clk) begin
    if (tick_now) begin
      out_q.gyro_fast   <= fast2_q;
      out_q.roi         <= roi_cnt_q;
      out_q.left        <= left_cnt_q;
      out_q.right       <= right_cnt_q;
      out_q.newest_t_us <= newest_q;
    end
  end

  assign out_valid = out_valid_q;
  assign out_data  = out_q;

`ifndef SYNTHESIS
  a_out_stable: assert property (@(posedge clk) disable iff (rst)
    out_valid && !out_ready |=> out_valid && $stable(out_data));
`endif

endmodule

`default_nettype wire
