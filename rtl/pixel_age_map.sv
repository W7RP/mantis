`default_nettype none

// 128 x 128 map of 16-bit stamps with valid bits (decision 29). For each event
// it reads the age of K neighbours, then the event's own pixel holds its
// stamp. Markers pass through and move stream time on. Ages are map units, or
// AGE_INVALID for a neighbour off the sensor, never written, or 2^15 units old
// or more. K = 8 reads the 8-neighbourhood in model.neighbours.NEIGHBOURS_8
// order; K = 4 reads left, right, up, down (model.fixed_model.AXIS_NEIGHBOURS).
//
// Sweeper (decision 31, model/sweeper.py): on idle cycles one entry is
// checked per cycle against stream time and cleared once stale. A pass may not
// span more than PASS_SPAN_UNITS of stream time; an item that would break that
// waits while a full forced pass runs with its time step added to every age.
//
// Port use per cycle: port A reads, port B writes, never the same address.
// After reset the whole map is cleared before the first item is taken.
module pixel_age_map
  import mantis_pkg::*;
#(
  parameter int unsigned K = 8
) (
  input  wire logic   clk,
  input  wire logic   rst,

  input  wire logic   in_valid,
  output logic        in_ready,
  input  wire item_t  in_data,

  output logic                     out_valid,
  input  wire logic                out_ready,
  output item_t                    out_data,
  output logic [K-1:0][STAMP_W-1:0] out_ages   // map units, or AGE_INVALID
);
  localparam int unsigned ADDR_W = 2 * COORD_W;
  localparam int unsigned WORD_W = STAMP_W + 1;
  localparam int unsigned IDX_W = $clog2(K);
  localparam logic [ADDR_W-1:0] LAST_ADDR = '1;

  typedef enum logic [2:0] {
    S_INIT,
    S_IDLE,
    S_READ,
    S_LAST,
    S_OUT,
    S_FORCE,
    S_FORCE_DRAIN
  } state_e;

  state_e state_q, state_d;

  logic [WORD_W-1:0] mem [SENSOR_PX * SENSOR_PX];
  // Block RAM output register: not reset, and only used in the cycle after a
  // read (chk_valid_q or the S_READ/S_LAST states say so).
  logic [WORD_W-1:0] rd_data_q;
  logic              rd_en, wr_en;
  logic [ADDR_W-1:0] rd_addr, wr_addr;
  logic [WORD_W-1:0] wr_data;

  // Item being processed; a pure data register, only read while state_q says it is valid.
  item_t             item_q;
  logic [K-1:0][STAMP_W-1:0] ages_q;
  logic [IDX_W:0]    idx_q;       // neighbour read this cycle; K in S_LAST
  logic [IDX_W-1:0]  prev_idx;    // neighbour whose read returns this cycle
  logic              last_on_q;   // the read issued last cycle was on the sensor

  logic [ADDR_W-1:0] ptr_q;       // sweep pointer, wraps every pass
  logic              chk_valid_q; // a sweep read was issued last cycle
  logic [ADDR_W-1:0] chk_addr_q;
  logic [STAMP_W-1:0] offset_q;   // added to every age in a forced pass

  logic [UNIT_W-1:0] now_q, pass_start_q, force_to_q;
  logic              known_q;

  logic [UNIT_W-1:0] in_units, ahead, step;
  logic              in_has_time, need_force, accept, sweep_issue, chk_stale;
  logic [STAMP_W-1:0] chk_age;
  localparam int unsigned SPAN_BITS = $clog2(PASS_SPAN_UNITS);
  logic [SPAN_BITS:0] span_sum;
  logic [SPAN_BITS-1:0] used;

  // The register slice keeps the time arithmetic below off the path from
  // the upstream FIFO (it failed 100 MHz without it).
  logic  q_valid;
  item_t q_data;

  stream_reg #(.WIDTH($bits(item_t))) u_stream_reg (
    .clk,
    .rst,
    .in_valid,
    .in_ready,
    .in_data,
    .out_valid (q_valid),
    .out_ready (accept),
    .out_data  (q_data)
  );

  // Neighbour offsets, in the model's order.
  function automatic logic signed [1:0] dx_of(input int unsigned i);
    if (K == 4) return (i == 0) ? -2'sd1 : (i == 1) ? 2'sd1 : 2'sd0;
    case (i)
      0, 3, 5: return -2'sd1;
      2, 4, 7: return 2'sd1;
      default: return 2'sd0;
    endcase
  endfunction

  function automatic logic signed [1:0] dy_of(input int unsigned i);
    if (K == 4) return (i == 2) ? -2'sd1 : (i == 3) ? 2'sd1 : 2'sd0;
    case (i)
      0, 1, 2: return -2'sd1;
      5, 6, 7: return 2'sd1;
      default: return 2'sd0;
    endcase
  endfunction

  // Neighbour coordinates with one extra bit: off the sensor when it is set.
  logic [COORD_W:0] nx, ny;
  logic             n_on;
  logic signed [1:0] dx, dy;
  always_comb begin
    dx = dx_of(32'(idx_q));
    dy = dy_of(32'(idx_q));
    nx = {1'b0, item_q.ev.x} + {{COORD_W{dx[1]}}, dx[0]};
    ny = {1'b0, item_q.ev.y} + {{COORD_W{dy[1]}}, dy[0]};
    n_on = !nx[COORD_W] && !ny[COORD_W];
  end

  function automatic logic [STAMP_W-1:0] age_of(input logic [WORD_W-1:0] word,
                                                 input logic [STAMP_W-1:0] t_stamp);
    logic [STAMP_W-1:0] age;
    age = t_stamp - word[STAMP_W-1:0];
    return (word[STAMP_W] && age < STALE_UNITS) ? age : AGE_INVALID;
  endfunction

  // idx_q runs 1 to K while reads return, so dropping its top bit is exact.
  assign prev_idx    = IDX_W'(idx_q - (IDX_W + 1)'(1));
  assign in_units    = q_data.ev.t_us[T_US_W-1:MAP_SHIFT];
  assign in_has_time = q_data.t_valid && known_q;
  assign ahead       = in_units - now_q;
  // A time behind stream time (a marker's gyro time can trail the newest event) moves nothing.
  assign step        = (in_has_time && !ahead[UNIT_W-1]) ? ahead : '0;
  assign used        = SPAN_BITS'(now_q - pass_start_q);
  // used < PASS_SPAN_UNITS always (a_pass_span_kept), so once any step of a
  // full span or more is caught, SPAN_BITS + 1 bits hold the sum.
  assign span_sum    = {1'b0, used} + {1'b0, step[SPAN_BITS-1:0]};
  assign need_force  = (step[UNIT_W-1:SPAN_BITS] != '0) || span_sum[SPAN_BITS];

  assign accept      = (state_q == S_IDLE) && q_valid && !need_force;
  assign sweep_issue = (state_q == S_IDLE && !q_valid) || state_q == S_FORCE;

  // The sweep check of the entry read last cycle.
  assign chk_age   = (now_q[STAMP_W-1:0] - rd_data_q[STAMP_W-1:0]);
  assign chk_stale = chk_valid_q && rd_data_q[STAMP_W] &&
                     ({1'b0, chk_age} + {1'b0, offset_q} >= {1'b0, STALE_UNITS});

  always_comb begin
    rd_en   = 1'b0;
    rd_addr = ptr_q;
    wr_en   = 1'b0;
    wr_addr = chk_addr_q;
    wr_data = '0;
    if (state_q == S_INIT) begin
      wr_en   = 1'b1;
      wr_addr = ptr_q;
    end else if (state_q == S_READ) begin
      rd_en   = n_on;
      rd_addr = {ny[COORD_W-1:0], nx[COORD_W-1:0]};
      if (idx_q == '0) begin
        wr_en   = 1'b1;
        wr_addr = {item_q.ev.y, item_q.ev.x};
        wr_data = {1'b1, item_q.ev.t_us[MAP_SHIFT+STAMP_W-1:MAP_SHIFT]};
      end
    end else begin
      rd_en = sweep_issue;
      wr_en = chk_stale;
    end
  end

  always_ff @(posedge clk) begin
    if (rd_en) rd_data_q <= mem[rd_addr];
    if (wr_en) mem[wr_addr] <= wr_data;
  end

  always_comb begin
    state_d = state_q;
    unique case (state_q)
      S_INIT:        if (ptr_q == LAST_ADDR) state_d = S_IDLE;
      S_IDLE:        if (accept) state_d = q_data.is_tick ? S_OUT : S_READ;
                     else if (q_valid) state_d = S_FORCE;
      S_READ:        if (idx_q == (IDX_W + 1)'(K - 1)) state_d = S_LAST;
      S_LAST:        state_d = S_OUT;
      S_OUT:         if (out_ready) state_d = S_IDLE;
      S_FORCE:       if (ptr_q == LAST_ADDR) state_d = S_FORCE_DRAIN;
      S_FORCE_DRAIN: state_d = S_IDLE;
      default:       state_d = S_INIT;
    endcase
  end

  always_ff @(posedge clk) begin
    if (rst) begin
      state_q      <= S_INIT;
      ptr_q        <= '0;
      chk_valid_q  <= 1'b0;
      chk_addr_q   <= '0;
      offset_q     <= '0;
      now_q        <= '0;
      pass_start_q <= '0;
      force_to_q   <= '0;
      known_q      <= 1'b0;
      idx_q        <= '0;
      last_on_q    <= 1'b0;
    end else begin
      state_q     <= state_d;
      chk_valid_q <= rd_en && state_q != S_READ;
      chk_addr_q  <= ptr_q;
      last_on_q   <= n_on;

      unique case (state_q)
        S_INIT: ptr_q <= ptr_q + ADDR_W'(1);
        S_IDLE: begin
          if (sweep_issue) begin
            ptr_q <= ptr_q + ADDR_W'(1);
            if (ptr_q == LAST_ADDR) pass_start_q <= now_q;
          end
          if (accept) begin
            idx_q <= '0;
            if (q_data.t_valid && !known_q) begin
              known_q      <= 1'b1;
              now_q        <= in_units;
              pass_start_q <= in_units;
            end else begin
              now_q <= now_q + step;
            end
          end else if (q_valid) begin
            ptr_q      <= '0;
            offset_q   <= (step >= UNIT_W'(STALE_UNITS)) ? STALE_UNITS : step[STAMP_W-1:0];
            force_to_q <= now_q + step;
          end
        end
        S_READ:  idx_q <= idx_q + (IDX_W + 1)'(1);
        S_FORCE: ptr_q <= ptr_q + ADDR_W'(1);
        S_FORCE_DRAIN: begin
          offset_q     <= '0;
          now_q        <= force_to_q;
          pass_start_q <= force_to_q;
        end
        default: ;
      endcase
    end
  end

  // Pure data: written only when an item is taken or a read returns, and read
  // only in states that follow those writes.
  always_ff @(posedge clk) begin
    if (accept) begin
      item_q <= q_data;
      ages_q <= {K{AGE_INVALID}};
    end
    if ((state_q == S_READ && idx_q != '0) || state_q == S_LAST) begin
      ages_q[prev_idx] <=
          last_on_q ? age_of(rd_data_q, item_q.ev.t_us[MAP_SHIFT+STAMP_W-1:MAP_SHIFT]) : AGE_INVALID;
    end
  end

  assign out_valid = (state_q == S_OUT);
  assign out_data  = item_q;
  assign out_ages  = ages_q;

`ifndef SYNTHESIS
  a_out_stable: assert property (@(posedge clk) disable iff (rst)
    out_valid && !out_ready |=> out_valid && $stable(out_data) && $stable(out_ages));
  a_no_same_address: assert property (@(posedge clk) disable iff (rst)
    rd_en && wr_en |-> rd_addr != wr_addr);
  a_no_sweep_write_during_event: assert property (@(posedge clk) disable iff (rst)
    state_q == S_READ |-> !chk_stale);
  a_pass_span_kept: assert property (@(posedge clk) disable iff (rst)
    known_q |-> (now_q - pass_start_q) < PASS_SPAN_UNITS);
  a_read_goes_to_last: assert property (@(posedge clk) disable iff (rst)
    state_q == S_READ |=> state_q inside {S_READ, S_LAST});
  a_init_goes_to_idle: assert property (@(posedge clk) disable iff (rst)
    state_q == S_INIT |=> state_q inside {S_INIT, S_IDLE});
  a_force_goes_to_drain: assert property (@(posedge clk) disable iff (rst)
    state_q == S_FORCE |=> state_q inside {S_FORCE, S_FORCE_DRAIN});
  a_out_goes_to_idle: assert property (@(posedge clk) disable iff (rst)
    state_q == S_OUT |=> state_q inside {S_OUT, S_IDLE});
  // Input contract behind decision 31 (decisions 32 and 37): no event is older
  // than stream time, which a marker's gyro time has moved on. A gyro clock
  // ahead of the camera clock would break the sweeper's exactness.
  a_event_not_behind_stream_time: assert property (@(posedge clk) disable iff (rst)
    accept && !q_data.is_tick && known_q |-> !ahead[UNIT_W-1]);
`endif

endmodule

`default_nettype wire
