`default_nettype none

// File-driven harness so long replays run at Verilator speed rather than one
// Python call per cycle. cocotb writes a stimulus file, pulses start, and
// waits for done. Each 24-byte record is one active input cycle:
//   [191:160] idle cycles before it, [159:152] flags (0 event, 1 gyro, 2 heartbeat),
//   [151:104] event_t, [103:24] gyro_t, [23:0] unused.
// The output file gets one line per observed transfer:
//   F <event_t>               an event leaving the noise filter
//   T <tau> <looming>         an event's time to contact in region_motion
//   D <decision_t> <latency>  a decision, with cycles since its heartbeat
//   M <cmd_t> <latency> <n>   a command change, with cycles since the newest
//                             heartbeat and the number of decisions before it
//   C <counters_t> <cycles> <fault_t>  the counters and faults when the run ends
module mantis_top_tb
  import mantis_pkg::*;
(
  output logic             clk,
  input  wire logic        rst,
  input  wire cfg_t        cfg,
  input  wire logic        start,
  input  wire logic [15:0] run_id,
  input  wire logic [31:0] drain_cycles,
  output logic             done
);
  logic      ev_valid, gyro_valid, hb_valid;
  event_t    ev_data;
  gyro_t     gyro_data;
  logic      dec_valid, cmd_valid;
  decision_t dec_data;
  cmd_t      cmd_data;
  counters_t counters;
  fault_t    fault;

  mantis_top u_mantis_top (
    .clk, .rst,
    .ev_valid, .ev_data,
    .gyro_valid, .gyro_data,
    .hb_valid,
    .cfg,
    .dec_valid, .dec_data,
    .cmd_valid, .cmd_data,
    .counters,
    .fault
  );

  string       dir;
  integer      fin, fout;
  logic [191:0] rec;
  logic [31:0] gap;
  logic        running, draining;
  logic [31:0] drain_left;
  logic [63:0] cycle;
  logic [63:0] hb_cycles [256];
  logic [7:0]  hb_wr, hb_rd;
  logic [63:0] last_hb_cycle;
  logic [31:0] n_dec;

  // The clock runs inside the simulator: a cocotb clock costs a Python round
  // trip per edge, which made long replays about ten times slower.
  initial clk = 1'b0;
  always #5ns clk = ~clk;

  initial begin
    if (!$value$plusargs("stimdir=%s", dir)) dir = ".";
    running = 1'b0;
    draining = 1'b0;
    done = 1'b0;
    ev_valid = 1'b0;
    gyro_valid = 1'b0;
    hb_valid = 1'b0;
    ev_data = '0;
    gyro_data = '0;
    cycle = '0;
    hb_wr = '0;
    hb_rd = '0;
    last_hb_cycle = '0;
    n_dec = '0;
  end

  function automatic logic next_record();
    integer n;
    n = $fread(rec, fin);
    return n == 24;
  endfunction

  always @(posedge clk) begin
    cycle <= cycle + 64'd1;

    if (start && !running && !draining) begin
      fin = $fopen($sformatf("%s/stim_%0d.bin", dir, run_id), "rb");
      fout = $fopen($sformatf("%s/out_%0d.txt", dir, run_id), "w");
      if (fin == 0 || fout == 0) $fatal(1, "cannot open the stimulus or output file in %s", dir);
      done <= 1'b0;
      hb_wr <= '0;
      hb_rd <= '0;
      n_dec <= '0;
      if (next_record()) begin
        running <= 1'b1;
        gap <= rec[191:160];
      end else begin
        draining <= 1'b1;
        drain_left <= drain_cycles;
      end
    end

    ev_valid <= 1'b0;
    gyro_valid <= 1'b0;
    hb_valid <= 1'b0;
    if (running) begin
      if (gap != 0) begin
        gap <= gap - 32'd1;
      end else begin
        ev_valid <= rec[152];
        gyro_valid <= rec[153];
        hb_valid <= rec[154];
        ev_data <= rec[151:104];
        gyro_data <= rec[103:24];
        if (next_record()) begin
          gap <= rec[191:160];
        end else begin
          running <= 1'b0;
          draining <= 1'b1;
          drain_left <= drain_cycles;
        end
      end
    end

    if (draining) begin
      if (drain_left == 0) begin
        $fwrite(fout, "C %h %0d %h\n", counters, cycle, fault);
        $fclose(fin);
        $fclose(fout);
        draining <= 1'b0;
        done <= 1'b1;
      end else begin
        drain_left <= drain_left - 32'd1;
      end
    end

    if (!rst) begin
      if (hb_valid) begin
        hb_cycles[hb_wr] <= cycle;
        hb_wr <= hb_wr + 8'd1;
        last_hb_cycle <= cycle;
      end
      if (cmd_valid) begin
        $fwrite(fout, "M %h %0d %0d\n", cmd_data, cycle - last_hb_cycle, n_dec);
      end
      if (u_mantis_top.u_noise_filter.out_valid && u_mantis_top.u_noise_filter.out_ready &&
          !u_mantis_top.u_noise_filter.out_data.is_tick) begin
        $fwrite(fout, "F %h\n", u_mantis_top.u_noise_filter.out_data.ev);
      end
      if (u_mantis_top.u_region_motion.event_now) begin
        $fwrite(fout, "T %h %0d\n", u_mantis_top.u_region_motion.tau, u_mantis_top.u_region_motion.looming);
      end
      if (dec_valid) begin
        $fwrite(fout, "D %h %0d\n", dec_data, cycle - hb_cycles[hb_rd]);
        hb_rd <= hb_rd + 8'd1;
        n_dec <= n_dec + 32'd1;
      end
    end
  end
endmodule

`default_nettype wire
