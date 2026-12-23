`timescale 1ns/1fs

module tb_tacan_shortwin24;
    localparam integer CLK_HZ = 65_000_000;
    localparam integer FS_HZ = 5_000_000;
    localparam integer CLOCKS_PER_SAMPLE = CLK_HZ / FS_HZ;
    localparam integer SAMPLE_COUNT = FS_HZ / 4;
    localparam logic [23:0] PULSE_GATE = 24'd367002;
    localparam real BEARING_START = 115.0;
    localparam real BEARING_RATE = 35.0 / 6.0;

    logic sys_clk = 1'b0;
    logic rst_n = 1'b0;
    logic [23:0] data_in = 24'd0;
    logic data_in_valid = 1'b0;
    wire angle_valid;
    wire [24:0] angle;
    logic [23:0] samples [0:SAMPLE_COUNT-1];

    integer results_fd;
    integer sampled = 0;
    integer skipped = 0;
    integer peak_count = 0;
    integer fit_count = 0;
    integer result_count = 0;
    integer valid_count = 0;
    integer fifo_full_cycles = 0;

    tacan_degree_calculater dut (
        .sys_clk(sys_clk),
        .rst_n(rst_n),
        .data_in(data_in),
        .data_in_valid(data_in_valid),
        .pulse_gate(PULSE_GATE),
        .angle_valid(angle_valid),
        .angle(angle)
    );

    always #(500_000_000.0 / CLK_HZ) sys_clk = ~sys_clk;

    initial begin : replay
        integer i, pending_ticks;
        bit skip_idle;
        string result_path;
        skip_idle = $test$plusargs("skip_idle");
        pending_ticks = 0;
        if (skip_idle)
            result_path = "results_fast.csv";
        else
            result_path = "results.csv";
        $readmemh("samples_24bit.hex", samples);
        results_fd = $fopen(result_path, "w");
        if (results_fd == 0)
            $fatal(1, "Could not create %s.", result_path);
        $fdisplay(results_fd, "window,start_s,end_s,aux_groups,status,valid,angle_deg,truth_mid_deg");
        $display("REPLAY: %0d samples at %0d Hz with sys_clk=%0d Hz, gate=%0d",
                 SAMPLE_COUNT, FS_HZ, CLK_HZ, PULSE_GATE);

        repeat (32) @(negedge sys_clk);
        rst_n = 1'b1;
        repeat (32) @(negedge sys_clk);
        for (i = 0; i < SAMPLE_COUNT; i = i + 1) begin
            if ($isunknown(samples[i]))
                $fatal(1, "Missing or invalid sample %0d.", i);
            // The latest clocked sample has already been followed by 12 idle
            // clocks. The detector ignores below-gate samples in IDLE.
            if (skip_idle && samples[i] <= PULSE_GATE &&
                dut.PPD_state == 0 && !dut.pulse_valid && !dut.fit_start &&
                dut.tacan_degree_waveform_fitter_inst.FIT_state == 0) begin
                pending_ticks = pending_ticks + CLOCKS_PER_SAMPLE;
                skipped = skipped + 1;
                continue;
            end
            if (pending_ticks != 0) begin
                dut.sys_time_tag = dut.sys_time_tag + pending_ticks;
                pending_ticks = 0;
            end
            data_in = samples[i];
            data_in_valid = 1'b1;
            @(negedge sys_clk);
            data_in_valid = 1'b0;
            repeat (CLOCKS_PER_SAMPLE-1) @(negedge sys_clk);
        end
        if (pending_ticks != 0)
            dut.sys_time_tag = dut.sys_time_tag + pending_ticks;
        data_in = 24'd0;
        repeat (20_000) @(negedge sys_clk);
        $display("SUMMARY: samples=%0d skipped=%0d peaks=%0d fit_starts=%0d results=%0d valid=%0d fifo_full_cycles=%0d",
                 sampled, skipped, peak_count, fit_count, result_count, valid_count, fifo_full_cycles);
        $fclose(results_fd);
        if (sampled + skipped != SAMPLE_COUNT)
            $fatal(1, "Wrong number of processed samples.");
        $finish;
    end

    always @(posedge sys_clk) begin
        if (rst_n && data_in_valid)
            sampled = sampled + 1;
    end

    // Observe the existing fitter outputs without changing the project RTL.
    always @(negedge sys_clk) begin : monitor
        real start_s, end_s, angle_deg, truth_deg;
        if (rst_n) begin
            if (dut.pulse_valid)
                peak_count = peak_count + 1;
            if (dut.fifo_full)
                fifo_full_cycles = fifo_full_cycles + 1;
            if (dut.fit_start) begin
                fit_count = fit_count + 1;
                $display("FIT %0d: start_tick=%0d end_tick=%0d aux_groups=%0d",
                         fit_count, dut.MRG_info_M0, dut.MRG_info_M1, dut.fit_arg_count);
            end
            if (dut.tacan_degree_waveform_fitter_inst.result_done) begin
                result_count = result_count + 1;
                if (angle_valid)
                    valid_count = valid_count + 1;
                start_s = (dut.tacan_degree_waveform_fitter_inst.saved_start_tick - 32.0) / CLK_HZ;
                end_s = (dut.tacan_degree_waveform_fitter_inst.saved_end_tick - 32.0) / CLK_HZ;
                angle_deg = angle / 65536.0;
                truth_deg = BEARING_START + BEARING_RATE * (start_s + end_s) / 2.0;
                $display("RESULT %0d: status=%0d valid=%0b angle=%0.6f truth_mid=%0.6f",
                         result_count, dut.tacan_degree_waveform_fitter_inst.result_status,
                         angle_valid, angle_deg, truth_deg);
                $fdisplay(results_fd, "%0d,%.9f,%.9f,%0d,%0d,%0b,%.8f,%.8f",
                          dut.tacan_degree_waveform_fitter_inst.window_number,
                          start_s, end_s, dut.tacan_degree_waveform_fitter_inst.saved_arg_count,
                          dut.tacan_degree_waveform_fitter_inst.result_status,
                          angle_valid, angle_deg, truth_deg);
            end
        end
    end
endmodule
