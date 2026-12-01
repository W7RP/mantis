`default_nettype none

// Turns the per-tick decision into the flight command (docs/ARCHITECTURE.md).
// After reset it brakes until a heartbeat and a gyro sample have both been
// seen. An alarm latches BRAKE: in Phase 5 only reset leaves it, so a stopped
// drone, which sees almost no events, never resumes because the alarm faded
// (decision 38). Each source has a timer of cycles since its last sample;
// at SRC_TIMEOUT_CYCLES its fault is set and latched and the command brakes
// (R9). Liveness comes only from the heartbeat and gyro ports, never from
// events, so a burst of lost event messages cannot brake the drone.
module control_fsm
  import mantis_pkg::*;
#(
  // Cycles of silence before a source counts as stopped; tests may shorten it.
  parameter int unsigned TIMEOUT_CYCLES = SRC_TIMEOUT_CYCLES
) (
  input  wire logic      clk,
  input  wire logic      rst,

  input  wire logic      hb_valid,
  input  wire logic      gyro_valid,

  input  wire logic      dec_valid,
  // Waived: side is for the dodge states of Phase 7; gate and the window sums
  // are already folded into alarm by looming_detect.
  /* verilator lint_off UNUSEDSIGNAL */
  input  wire decision_t dec_data,
  /* verilator lint_on UNUSEDSIGNAL */

  output logic           cmd_valid,
  output cmd_t           cmd_data,

  output fault_t         fault
);
  localparam int unsigned SILENT_W = $clog2(TIMEOUT_CYCLES + 1);
  localparam logic [SILENT_W-1:0] SILENT_MAX = SILENT_W'(TIMEOUT_CYCLES);

  // DODGE_LEFT and DODGE_RIGHT join in Phase 7; the width leaves room for them.
  typedef enum logic [2:0] {
    ST_START,
    ST_CRUISE,
    ST_BRAKE,
    ST_FAULT
  } state_e;

  state_e state_q, state_d;

  // Cycles since the last sample of each source; saturate at SILENT_MAX.
  logic [SILENT_W-1:0] cam_silent_q, gyro_silent_q;
  logic                hb_seen_q, gyro_seen_q;
  logic                cam_expired, gyro_expired, sources_seen;
  fault_t              fault_q;
  action_e             action_d;
  cmd_t                cmd_q;
  logic                cmd_valid_q;
  logic [T_US_W-1:0]   newest_q, newest;

  assign cam_expired  = cam_silent_q == SILENT_MAX;
  assign gyro_expired = gyro_silent_q == SILENT_MAX;
  assign sources_seen = (hb_seen_q || hb_valid) && (gyro_seen_q || gyro_valid);
  assign newest       = dec_valid ? dec_data.newest_t_us : newest_q;

  always_comb begin
    state_d  = state_q;
    action_d = ACT_BRAKE;
    unique case (state_q)
      ST_START: begin
        if (cam_expired || gyro_expired)   state_d = ST_FAULT;
        else if (dec_valid && dec_data.alarm) state_d = ST_BRAKE;
        else if (sources_seen)             state_d = ST_CRUISE;
      end
      ST_CRUISE: begin
        if (cam_expired || gyro_expired)   state_d = ST_FAULT;
        else if (dec_valid && dec_data.alarm) state_d = ST_BRAKE;
      end
      ST_BRAKE: begin
        if (cam_expired || gyro_expired)   state_d = ST_FAULT;
      end
      ST_FAULT: state_d = ST_FAULT;
      default:  state_d = ST_FAULT;
    endcase
    if (state_d == ST_CRUISE) action_d = ACT_CRUISE;
  end

  always_ff @(posedge clk) begin
    if (rst) state_q <= ST_START;
    else     state_q <= state_d;
  end

  always_ff @(posedge clk) begin
    if (rst) begin
      cam_silent_q  <= '0;
      gyro_silent_q <= '0;
      hb_seen_q     <= 1'b0;
      gyro_seen_q   <= 1'b0;
      fault_q       <= '0;
      newest_q      <= '0;
      cmd_q         <= '{action: ACT_BRAKE, t_us: '0};
      cmd_valid_q   <= 1'b0;
    end else begin
      if (hb_valid)               cam_silent_q <= '0;
      else if (!cam_expired)      cam_silent_q <= cam_silent_q + SILENT_W'(1);
      if (gyro_valid)             gyro_silent_q <= '0;
      else if (!gyro_expired)     gyro_silent_q <= gyro_silent_q + SILENT_W'(1);
      if (hb_valid)               hb_seen_q <= 1'b1;
      if (gyro_valid)             gyro_seen_q <= 1'b1;
      if (cam_expired)            fault_q.cam_timeout <= 1'b1;
      if (gyro_expired)           fault_q.gyro_timeout <= 1'b1;
      if (dec_valid)              newest_q <= dec_data.newest_t_us;
      cmd_valid_q <= action_d != cmd_q.action;
      if (action_d != cmd_q.action) cmd_q <= '{action: action_d, t_us: newest};
    end
  end

  assign cmd_valid = cmd_valid_q;
  assign cmd_data  = cmd_q;
  assign fault     = fault_q;

`ifndef SYNTHESIS
  function automatic logic legal_step(input state_e from, input state_e to);
    unique case (from)
      ST_START:  return to inside {ST_START, ST_CRUISE, ST_BRAKE, ST_FAULT};
      ST_CRUISE: return to inside {ST_CRUISE, ST_BRAKE, ST_FAULT};
      ST_BRAKE:  return to inside {ST_BRAKE, ST_FAULT};
      ST_FAULT:  return to == ST_FAULT;
      default:   return 1'b0;
    endcase
  endfunction

  if (TIMEOUT_CYCLES < 1) begin : g_timeout_check
    $error("control_fsm TIMEOUT_CYCLES must be at least 1");
  end

  a_legal_transition: assert property (@(posedge clk) disable iff (rst)
    legal_step(state_q, state_d));
  // Each transition only for its own reason.
  a_brake_only_on_alarm: assert property (@(posedge clk) disable iff (rst)
    state_q != ST_BRAKE && state_d == ST_BRAKE |-> dec_valid && dec_data.alarm && !(cam_expired || gyro_expired));
  a_fault_only_on_timeout: assert property (@(posedge clk) disable iff (rst)
    state_q != ST_FAULT && state_d == ST_FAULT |-> cam_expired || gyro_expired);
  a_cruise_only_when_sources_seen: assert property (@(posedge clk) disable iff (rst)
    state_q == ST_START && state_d == ST_CRUISE |-> sources_seen && !(dec_valid && dec_data.alarm));
  a_fault_state_has_a_fault: assert property (@(posedge clk) disable iff (rst)
    state_q == ST_FAULT |-> fault_q != '0);
  a_brake_latched: assert property (@(posedge clk) disable iff (rst)
    state_q == ST_BRAKE |=> state_q inside {ST_BRAKE, ST_FAULT});
  a_fault_latched: assert property (@(posedge clk) disable iff (rst)
    state_q == ST_FAULT |=> state_q == ST_FAULT);
  a_cam_fault_held: assert property (@(posedge clk) disable iff (rst)
    fault_q.cam_timeout |=> fault_q.cam_timeout);
  a_gyro_fault_held: assert property (@(posedge clk) disable iff (rst)
    fault_q.gyro_timeout |=> fault_q.gyro_timeout);
  a_fault_means_fault_state: assert property (@(posedge clk) disable iff (rst)
    fault_q != '0 |-> state_q == ST_FAULT);
  a_cruise_needs_sources: assert property (@(posedge clk) disable iff (rst)
    state_q == ST_CRUISE |-> hb_seen_q && gyro_seen_q && fault_q == '0);
  a_fault_brakes: assert property (@(posedge clk) disable iff (rst)
    fault_q != '0 |-> cmd_q.action == ACT_BRAKE);
  // Reset sets the action to BRAKE without a pulse, so skip the cycle after it.
  a_cmd_valid_on_change: assert property (@(posedge clk) disable iff (rst)
    !$past(rst) |-> cmd_valid_q == (cmd_q.action != $past(cmd_q.action)));
  // R9: a source silent for the full timeout plus one cycle is always braking.
  a_silence_brakes: assert property (@(posedge clk) disable iff (rst)
    cam_expired || gyro_expired |=> cmd_q.action == ACT_BRAKE);
`endif

endmodule

`default_nettype wire
