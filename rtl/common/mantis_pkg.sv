`default_nettype none

// Shared types. Must stay consistent with docs/ARCHITECTURE.md.

package mantis_pkg;

  localparam int unsigned COORD_W = 7;
  localparam int unsigned SENSOR_PX = 128;
  localparam int unsigned T_US_W = 32;

  // Waived: control_fsm uses this from Phase 5; until then nothing reads it.
  /* verilator lint_off UNUSEDPARAM */
  // 9.99 ms at 100 MHz: leaves 1,000 cycles of the 10 ms R9 bound for the path to the command.
  // Counted in cycles because the heartbeat has no timestamp.
  localparam int unsigned SRC_TIMEOUT_CYCLES = 999_000;
  /* verilator lint_on UNUSEDPARAM */

  localparam int unsigned EVENT_CNT_W = 32;
  localparam int unsigned ALARM_CNT_W = 16;
  localparam int unsigned TICK_CNT_W = 32;

  // Maps hold 16-bit stamps in 32 us units: bits [20:5] of t_us (decision 29).
  localparam int unsigned MAP_SHIFT = 5;
  localparam int unsigned STAMP_W = 16;
  localparam int unsigned UNIT_W = T_US_W - MAP_SHIFT;
  localparam logic [STAMP_W-1:0] STALE_UNITS = 16'h8000;
  localparam logic [STAMP_W-1:0] AGE_INVALID = 16'hFFFF;
  // Longest stretch of stream time one sweeper pass may span (decision 31).
  localparam logic [UNIT_W-1:0] PASS_SPAN_UNITS = 27'd1024;

  // Time to contact, signed, in 16 us units (age in map units x half-pixel offset).
  localparam int unsigned TTC_W = 22;
  // Centred coordinate, signed, in half pixels: 2 * x - 127.
  localparam int unsigned CENTRED_W = 8;

  // Looming events per tick saturate at 16 bits; real time allows at most
  // 200,000 cycles per tick, so a tick never holds more than about 20,000.
  localparam int unsigned PER_TICK_W = 16;
  localparam int unsigned WINDOW_TICKS_MAX = 32;
  localparam int unsigned WINDOW_CNT_W = PER_TICK_W + $clog2(WINDOW_TICKS_MAX);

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

  // All counters saturate instead of wrapping. ticks counts heartbeats at the
  // input, so later phases can judge liveness without relying on events.
  typedef struct packed {
    logic [EVENT_CNT_W-1:0] accepted;
    logic [EVENT_CNT_W-1:0] filtered;
    logic [EVENT_CNT_W-1:0] dropped;
    logic [ALARM_CNT_W-1:0] alarms;
    logic [TICK_CNT_W-1:0]  ticks;
  } counters_t;

  typedef struct packed {
    logic cam_timeout;
    logic gyro_timeout;
  } fault_t;

  // Detector thresholds, the integer values of model.fixed_model.FixedConfig.
  typedef struct packed {
    logic                     ego_comp_en;
    logic [STAMP_W-1:0]       filter_age_max;   // map units; an 8-neighbour age <= this keeps an event
    logic [15:0]              gate_q4_12;       // Q4.12 rad/s, unsigned; |w| > this on any axis gates
    logic [7:0]               gate_hold_ticks;
    logic [COORD_W-1:0]       roi_col_min;      // corridor columns, inclusive
    logic [COORD_W-1:0]       roi_col_max;
    logic [COORD_W:0]         roi_row_max;      // rows y < this are the upper half
    logic [STAMP_W-1:0]       age_max;          // map units; older axis neighbours mean no motion
    logic signed [TTC_W-1:0]  tau_min;          // 16 us units, inclusive
    logic signed [TTC_W-1:0]  tau_max;
    logic [5:0]               window_ticks;     // 1 to WINDOW_TICKS_MAX; others are clamped
    logic [WINDOW_CNT_W-1:0]  count_threshold;
  } cfg_t;

  // Internal stream word: an event, or a tick marker that closes a tick.
  // A marker carries in ev.t_us the newest gyro time seen (if t_valid), and
  // gyro_fast when any gyro sample of its tick exceeded the gate rate.
  typedef struct packed {
    logic   is_tick;
    logic   gyro_fast;
    logic   t_valid;
    event_t ev;
  } item_t;

  typedef enum logic [1:0] {
    SIDE_NONE  = 2'd0,
    SIDE_LEFT  = 2'd1,
    SIDE_RIGHT = 2'd2
  } side_e;

  // Looming event counts of one closed tick, from region_motion.
  typedef struct packed {
    logic                  gyro_fast;
    logic [PER_TICK_W-1:0] roi;
    logic [PER_TICK_W-1:0] left;
    logic [PER_TICK_W-1:0] right;
    logic [T_US_W-1:0]     newest_t_us;
  } tick_counts_t;

  // One decision per tick. newest_t_us is the newest filtered event the
  // decision used, 0 before the first one.
  typedef struct packed {
    logic                    alarm;
    side_e                   side;
    logic                    gate;
    logic [WINDOW_CNT_W-1:0] count;
    logic [WINDOW_CNT_W-1:0] left;
    logic [WINDOW_CNT_W-1:0] right;
    logic [T_US_W-1:0]       newest_t_us;
  } decision_t;

endpackage

`default_nettype wire
