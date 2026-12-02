`default_nettype none

// Event camera and gyro in; one detector decision per camera heartbeat and the
// flight command out (docs/ARCHITECTURE.md).
module mantis_top
  import mantis_pkg::*;
(
  input  wire logic clk,
  input  wire logic rst,

  input  wire logic   ev_valid,
  input  wire event_t ev_data,

  input  wire logic   gyro_valid,
  input  wire gyro_t  gyro_data,

  input  wire logic   hb_valid,

  input  wire cfg_t   cfg,

  output logic        dec_valid,
  output decision_t   dec_data,

  output logic        cmd_valid,
  output cmd_t        cmd_data,

  output counters_t   counters,
  output fault_t      fault
);
  localparam int unsigned FIFO_DEPTH = 512;

  logic   ev_taken, fifo_valid, fifo_ready;
  event_t fifo_data;

  logic  sync_valid, sync_ready, filt_valid, filt_ready, ego_valid, ego_ready;
  item_t sync_data, filt_data, ego_data;

  logic         tc_valid, tc_ready;
  tick_counts_t tc_data;

  event_fifo #(.DEPTH(FIFO_DEPTH)) u_event_fifo (
    .clk,
    .rst,
    .ev_valid,
    .ev_data,
    .ev_taken,
    .out_valid (fifo_valid),
    .out_ready (fifo_ready),
    .out_data  (fifo_data),
    .accepted  (counters.accepted),
    .dropped   (counters.dropped)
  );

  tick_sync u_tick_sync (
    .clk,
    .rst,
    .gate_q4_12  (cfg.gate_q4_12),
    .hb_valid,
    .gyro_valid,
    .gyro_data,
    .ev_taken,
    .ev_valid    (fifo_valid),
    .ev_ready    (fifo_ready),
    .ev_data     (fifo_data),
    .out_valid   (sync_valid),
    .out_ready   (sync_ready),
    .out_data    (sync_data),
    .ticks       (counters.ticks)
  );

  noise_filter u_noise_filter (
    .clk,
    .rst,
    .filter_age_max (cfg.filter_age_max),
    .in_valid       (sync_valid),
    .in_ready       (sync_ready),
    .in_data        (sync_data),
    .out_valid      (filt_valid),
    .out_ready      (filt_ready),
    .out_data       (filt_data),
    .filtered       (counters.filtered)
  );

  ego_comp u_ego_comp (
    .clk,
    .rst,
    .ego_comp_en (cfg.ego_comp_en),
    .gyro_valid,
    .gyro_data,
    .in_valid    (filt_valid),
    .in_ready    (filt_ready),
    .in_data     (filt_data),
    .out_valid   (ego_valid),
    .out_ready   (ego_ready),
    .out_data    (ego_data)
  );

  region_motion u_region_motion (
    .clk,
    .rst,
    .roi_col_min (cfg.roi_col_min),
    .roi_col_max (cfg.roi_col_max),
    .roi_row_max (cfg.roi_row_max),
    .age_max     (cfg.age_max),
    .tau_min     (cfg.tau_min),
    .tau_max     (cfg.tau_max),
    .lever_min   (cfg.lever_min),
    .in_valid    (ego_valid),
    .in_ready    (ego_ready),
    .in_data     (ego_data),
    .out_valid   (tc_valid),
    .out_ready   (tc_ready),
    .out_data    (tc_data)
  );

  // The decision port has no ready: control_fsm takes one per tick.
  looming_detect u_looming_detect (
    .clk,
    .rst,
    .window_ticks    (cfg.window_ticks),
    .gate_hold_ticks (cfg.gate_hold_ticks),
    .count_threshold (cfg.count_threshold),
    .in_valid        (tc_valid),
    .in_ready        (tc_ready),
    .in_data         (tc_data),
    .out_valid       (dec_valid),
    .out_ready       (1'b1),
    .out_data        (dec_data),
    .alarms          (counters.alarms)
  );

  control_fsm u_control_fsm (
    .clk,
    .rst,
    .hb_valid,
    .gyro_valid,
    .dec_valid,
    .dec_data,
    .cmd_valid,
    .cmd_data,
    .fault
  );

endmodule

`default_nettype wire
