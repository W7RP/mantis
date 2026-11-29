// Shared types. Must stay consistent with docs/ARCHITECTURE.md.
`default_nettype none

package mantis_pkg;

  localparam int unsigned COORD_W = 7;
  localparam int unsigned T_US_W = 32;

  // Waived: control_fsm uses this from Phase 4; until then linting the package alone has no user.
  /* verilator lint_off UNUSEDPARAM */
  // 9.99 ms at 100 MHz: leaves 1,000 cycles of the 10 ms R9 bound for the path to the command.
  // Counted in cycles because the heartbeat has no timestamp.
  localparam int unsigned SRC_TIMEOUT_CYCLES = 999_000;
  /* verilator lint_on UNUSEDPARAM */

  localparam int unsigned EVENT_CNT_W = 32;
  localparam int unsigned ALARM_CNT_W = 16;

  // t_us wraps after 2^32 us.
  typedef struct packed {
    logic [T_US_W-1:0]  t_us;
    logic [COORD_W-1:0] y;
    logic [COORD_W-1:0] x;
    logic               pol;
    logic               rsvd;
  } event_t;

  // Q4.12 signed, rad/s, range [-8, 8).
  typedef logic signed [15:0] rate_q4_12_t;

  // Rates in the camera optical frame: x right, y down, z forward.
  typedef struct packed {
    logic [T_US_W-1:0] t_us;
    rate_q4_12_t       wx;
    rate_q4_12_t       wy;
    rate_q4_12_t       wz;
  } gyro_t;

  typedef enum logic [2:0] {
    ACT_CRUISE      = 3'd0,
    ACT_BRAKE       = 3'd1,
    ACT_DODGE_LEFT  = 3'd2,
    ACT_DODGE_RIGHT = 3'd3
  } action_e;

  // t_us is the newest event the decision used.
  typedef struct packed {
    action_e           action;
    logic [T_US_W-1:0] t_us;
  } cmd_t;

  // All counters saturate instead of wrapping.
  typedef struct packed {
    logic [EVENT_CNT_W-1:0] accepted;
    logic [EVENT_CNT_W-1:0] filtered;
    logic [EVENT_CNT_W-1:0] dropped;
    logic [ALARM_CNT_W-1:0] alarms;
  } counters_t;

  typedef struct packed {
    logic cam_timeout;
    logic gyro_timeout;
  } fault_t;

  // Detector thresholds join this struct in Phase 3.
  typedef struct packed {
    logic ego_comp_en;
  } cfg_t;

endpackage

`default_nettype wire
