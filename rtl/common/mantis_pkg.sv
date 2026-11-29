// Shared types. Must stay consistent with docs/ARCHITECTURE.md.
package mantis_pkg;

  typedef struct packed {
    logic [31:0] t_us;
    logic [6:0]  y;
    logic [6:0]  x;
    logic        pol;
    logic        rsvd;
  } event_t;

  typedef enum logic [2:0] {
    ACT_CRUISE      = 3'd0,
    ACT_BRAKE       = 3'd1,
    ACT_DODGE_LEFT  = 3'd2,
    ACT_DODGE_RIGHT = 3'd3
  } action_e;

endpackage
