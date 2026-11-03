`timescale 1ns / 1ps

module tb_task3_low_frequency;

    // Fixed-camera board measurements show another 49-51 ns between DA1 and
    // the visible scope trace. Three clocks model the rounded physical path.
    localparam integer OBSERVED_Y_LATENCY = 8;

    reg clk;
    reg rst_n;
    reg [9:0] ad_ch1_data;
    reg [9:0] ad_ch2_data;
    reg [1:0] lissajous_mode;
    reg signed [7:0] phase_trim;
    reg [1:0] amplitude_index;
    reg [31:0] period_cycles;
    reg signal_present;

    wire [9:0] ad_ch1_sample;
    wire [9:0] ad_ch2_sample;
    wire [9:0] da_ch1_data;
    wire [9:0] da_ch2_data;
    wire phase_calibrated;
    wire phase_locked;
    wire signed [31:0] phase_delta_ticks;
    wire [31:0] applied_delay_ticks;
    wire phase_feedback_inverted;
    wire [3:0] phase_reason;

    integer current_period;
    integer phase_index;
    integer history_index;
    integer settle_index;
    integer measure_index;
    integer crossing_sum;
    integer crossing_count;
    integer crossing_average;
    integer y_min;
    integer y_max;
    integer y_center;
    integer failures;
    integer sample_code;
    real angle;
    reg [9:0] y_history [0:OBSERVED_Y_LATENCY];

    always #10 clk = ~clk;

    adda_data_path dut (
        .clk                    (clk),
        .rst_n                  (rst_n),
        .ad_ch1_data            (ad_ch1_data),
        .ad_ch2_data            (ad_ch2_data),
        .lissajous_mode         (lissajous_mode),
        .phase_trim             (phase_trim),
        .amplitude_index        (amplitude_index),
        .period_cycles          (period_cycles),
        .signal_present         (signal_present),
        .ad_ch1_sample          (ad_ch1_sample),
        .ad_ch2_sample          (ad_ch2_sample),
        .da_ch1_data            (da_ch1_data),
        .da_ch2_data            (da_ch2_data),
        .phase_calibrated_o     (phase_calibrated),
        .phase_locked_o         (phase_locked),
        .phase_delta_ticks_o    (phase_delta_ticks),
        .applied_delay_ticks_o  (applied_delay_ticks),
        .phase_feedback_inverted_o(phase_feedback_inverted),
        .phase_reason_o         (phase_reason)
    );

    function integer absolute_difference;
        input integer lhs;
        input integer rhs;
        begin
            if (lhs >= rhs)
                absolute_difference = lhs - rhs;
            else
                absolute_difference = rhs - lhs;
        end
    endfunction

    task drive_one_sample;
        begin
            @(posedge clk);
            angle = 6.283185307179586 * phase_index / current_period;
            sample_code = 512 + $rtoi(205.0 * $sin(angle));
            ad_ch1_data = sample_code;
            ad_ch2_data = sample_code;
            @(negedge clk);
            #1;

            for (history_index = OBSERVED_Y_LATENCY;
                 history_index > 0;
                 history_index = history_index - 1)
                y_history[history_index] = y_history[history_index - 1];
            y_history[0] = dut.lissajous_code;

            if (phase_index == current_period - 1)
                phase_index = 0;
            else
                phase_index = phase_index + 1;
        end
    endtask

    task measure_crossing;
        input integer frequency_hz;
        input integer requested_period;
        input integer settle_samples;
        input integer measure_samples;
        input integer maximum_error_codes;
        begin
            current_period = requested_period;
            period_cycles = requested_period;
            phase_index = 0;
            lissajous_mode = 2'd0;
            repeat (8) drive_one_sample();
            lissajous_mode = 2'd2;

            for (settle_index = 0; settle_index < settle_samples;
                 settle_index = settle_index + 1)
                drive_one_sample();

            crossing_sum = 0;
            crossing_count = 0;
            y_min = 1024;
            y_max = 0;
            for (measure_index = 0; measure_index < measure_samples;
                 measure_index = measure_index + 1) begin
                drive_one_sample();
                if (y_history[OBSERVED_Y_LATENCY] < y_min)
                    y_min = y_history[OBSERVED_Y_LATENCY];
                if (y_history[OBSERVED_Y_LATENCY] > y_max)
                    y_max = y_history[OBSERVED_Y_LATENCY];
                if (phase_index == 1 ||
                    phase_index == (current_period / 2 + 1)) begin
                    crossing_sum = crossing_sum +
                                   y_history[OBSERVED_Y_LATENCY];
                    crossing_count = crossing_count + 1;
                end
            end

            crossing_average = crossing_sum / crossing_count;
            y_center = (y_max + y_min) / 2;
            $display("INFO: Task3 %0d Hz crossing/center=%0d/%0d Y=%0d..%0d",
                     frequency_hz, crossing_average, y_center, y_min, y_max);
            if (absolute_difference(crossing_average, y_center) >
                maximum_error_codes) begin
                $display("FAIL: Task3 %0d Hz crossing error=%0d codes",
                         frequency_hz,
                         absolute_difference(crossing_average, y_center));
                failures = failures + 1;
            end
        end
    endtask

    initial begin
        clk = 1'b0;
        rst_n = 1'b0;
        ad_ch1_data = 10'd512;
        ad_ch2_data = 10'd512;
        lissajous_mode = 2'd0;
        phase_trim = 8'sd0;
        amplitude_index = 2'd3;
        period_cycles = 32'd50000;
        signal_present = 1'b1;
        current_period = 50000;
        phase_index = 0;
        failures = 0;
        for (history_index = 0; history_index <= OBSERVED_Y_LATENCY;
             history_index = history_index + 1)
            y_history[history_index] = 10'd512;

        #75;
        rst_n = 1'b1;
        force dut.task1_loop_latency = 16'd12;
        force dut.task1_loop_latency_valid = 1'b1;
        force dut.task1_feedback_inverted = 1'b0;

        // Six million clocks are about 120 ms, over five effective Task3 DC
        // time constants.  Ten complete 1 kHz periods are then measured.
        measure_crossing(1000, 50000, 6000000, 500000, 10);

        // The filters are already centered after the low-frequency case.  A
        // further 20 ms covers the frequency/tap transition before measuring.
        measure_crossing(20000, 2500, 1000000, 50000, 6);

        if (failures == 0)
            $display("PASS: Task3 low-frequency crossings are centered");
        else
            $display("FAIL: %0d Task3 low-frequency check(s) failed", failures);

        release dut.task1_loop_latency;
        release dut.task1_loop_latency_valid;
        release dut.task1_feedback_inverted;
        $finish;
    end

endmodule
