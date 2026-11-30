`default_nettype none

// Keeps an event only when one of its 8 neighbours fired at most
// filter_age_max map units before it (model.fixed_model, keep). Every event
// is written to the map whether kept or not. Markers always pass.
module noise_filter
  import mantis_pkg::*;
(
  input  wire logic               clk,
  input  wire logic               rst,

  input  wire logic [STAMP_W-1:0] filter_age_max,  // cfg, map units

  input  wire logic               in_valid,
  output logic                    in_ready,
  input  wire item_t              in_data,

  output logic                    out_valid,
  input  wire logic               out_ready,
  output item_t                   out_data,

  output logic [EVENT_CNT_W-1:0]  filtered         // events removed; saturates
);
  localparam int unsigned K = 8;

  logic                      map_valid, map_ready, keep;
  item_t                     map_data;
  logic [K-1:0][STAMP_W-1:0] ages;
  logic [EVENT_CNT_W-1:0]    filtered_q;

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

  always_comb begin
    keep = 1'b0;
    for (int unsigned i = 0; i < K; i++) begin
      if (ages[i] <= filter_age_max) keep = 1'b1;
    end
  end

  assign out_valid = map_valid && (map_data.is_tick || keep);
  assign out_data  = map_data;
  assign map_ready = out_ready || !(map_data.is_tick || keep);
  assign filtered  = filtered_q;

  always_ff @(posedge clk) begin
    if (rst) begin
      filtered_q <= '0;
    end else if (map_valid && !map_data.is_tick && !keep && filtered_q != '1) begin
      filtered_q <= filtered_q + EVENT_CNT_W'(1);
    end
  end

endmodule

`default_nettype wire
