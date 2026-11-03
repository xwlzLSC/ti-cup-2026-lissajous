`timescale 1ns / 1ps

`ifndef TASK3_TEST_PERIOD
`define TASK3_TEST_PERIOD 500
`endif

module tb_task3_phase_alignment #(
    parameter integer PERIOD = `TASK3_TEST_PERIOD
);

    localparam integer LOOP_LATENCY = 12;
    localparam integer LOOPBACK_EXCESS_LATENCY = 8;
    localparam integer SCOPE_Y_PATH_LATENCY = 3;
    localparam integer OBSERVED_Y_LATENCY =
        LOOP_LATENCY - LOOPBACK_EXCESS_LATENCY + 1 +
        SCOPE_Y_PATH_LATENCY;
    localparam integer EXPECTED_TASK3_DELAY =
        (PERIOD / 4) - (LOOP_LATENCY * 2) - 13 +
        (LOOPBACK_EXCESS_LATENCY * 2);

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

    integer phase_index;
    integer drive_code;
    integer settle_index;
    integer measure_index;
    integer history_index;
    integer crossing_sum;
    integer crossing_count;
    integer crossing_average;
    integer y_min;
    integer y_max;
    integer y_center;
    integer y_amplitude;
    integer failures;
    real angle;
    reg [9:0] y_history [0:OBSERVED_Y_LATENCY];

    always #10 clk = ~clk;

    adda_data_path dut (
        .clk(clk),
        .rst_n(rst_n),
        .ad_ch1_data(ad_ch1_data),
        .ad_ch2_data(ad_ch2_data),
        .lissajous_mode(lissajous_mode),
        .phase_trim(phase_trim),
        .amplitude_index(amplitude_index),
        .period_cycles(period_cycles),
        .signal_present(signal_present),
        .ad_ch1_sample(ad_ch1_sample),
        .ad_ch2_sample(ad_ch2_sample),
        .da_ch1_data(da_ch1_data),
        .da_ch2_data(da_ch2_data),
        .phase_calibrated_o(phase_calibrated),
        .phase_locked_o(phase_locked),
        .phase_delta_ticks_o(phase_delta_ticks),
        .applied_delay_ticks_o(applied_delay_ticks),
        .phase_feedback_inverted_o(phase_feedback_inverted),
        .phase_reason_o(phase_reason)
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
            angle = 6.283185307179586 * phase_index / PERIOD;
            drive_code = 540 + $rtoi(205.0 * $sin(angle));
            ad_ch1_data = drive_code;
            ad_ch2_data = drive_code;
            @(negedge clk);
            #1;

            for (history_index = OBSERVED_Y_LATENCY; history_index > 0;
                 history_index = history_index - 1)
                y_history[history_index] = y_history[history_index - 1];
            y_history[0] = dut.lissajous_code;

            if (phase_index == PERIOD - 1)
                phase_index = 0;
            else
                phase_index = phase_index + 1;
        end
    endtask

    initial begin
        clk = 1'b0;
        rst_n = 1'b0;
        ad_ch1_data = 10'd540;
        ad_ch2_data = 10'd540;
        lissajous_mode = 2'd0;
        phase_trim = 8'sd0;
        amplitude_index = 2'd3;
        period_cycles = PERIOD;
        signal_present = 1'b1;
        phase_index = 0;
        failures = 0;

        for (history_index = 0; history_index <= OBSERVED_Y_LATENCY;
             history_index = history_index + 1)
            y_history[history_index] = 10'd512;

        #75;
        rst_n = 1'b1;
        force dut.task1_loop_latency = LOOP_LATENCY;
        force dut.task1_loop_latency_valid = 1'b1;
        force dut.task1_feedback_inverted = 1'b0;

        repeat (700) drive_one_sample();
        lissajous_mode = 2'd2;
        // The Task3 DC estimators now update every 16 clocks.  Wait over five
        // effective Q16 time constants before checking phase and amplitude.
        for (settle_index = 0; settle_index < 6000000;
             settle_index = settle_index + 1)
            drive_one_sample();

        if (dut.active_delay_latched !== EXPECTED_TASK3_DELAY) begin
            $display("FAIL: Task3 tap=%0d expected=%0d",
                     dut.active_delay_latched, EXPECTED_TASK3_DELAY);
            failures = failures + 1;
        end

        phase_trim = 8'sd1;
        repeat (4) drive_one_sample();
        if (dut.active_delay_latched !== EXPECTED_TASK3_DELAY) begin
            $display("FAIL: legacy Task3 trim changed automatic tap=%0d expected=%0d",
                     dut.active_delay_latched, EXPECTED_TASK3_DELAY);
            failures = failures + 1;
        end
        phase_trim = 8'sd0;
        repeat (4) drive_one_sample();

        crossing_sum = 0;
        crossing_count = 0;
        y_min = 1024;
        y_max = 0;

        // The modeled DA1 observation path is eight clocks shorter than the
        // loaded DA2 -> AD2 calibration loop, plus one testbench capture tick.
        for (measure_index = 0; measure_index < 5000;
             measure_index = measure_index + 1) begin
            drive_one_sample();
            if (y_history[OBSERVED_Y_LATENCY] < y_min)
                y_min = y_history[OBSERVED_Y_LATENCY];
            if (y_history[OBSERVED_Y_LATENCY] > y_max)
                y_max = y_history[OBSERVED_Y_LATENCY];

            if (phase_index == 1 ||
                phase_index == (PERIOD / 2 + 1)) begin
                crossing_sum = crossing_sum + y_history[OBSERVED_Y_LATENCY];
                crossing_count = crossing_count + 1;
            end
        end

        crossing_average = crossing_sum / crossing_count;
        y_center = (y_max + y_min) / 2;
        y_amplitude = (y_max - y_min) / 2;

        // Integer ADC samples and the calibrated hardware estimate leave a few
        // codes of quantization at the zero crossing; keep it below 1.5 deg.
        if (absolute_difference(crossing_average, y_center) > 5) begin
            $display("FAIL: Task3 crossing=%0d vertical center=%0d",
                     crossing_average, y_center);
            failures = failures + 1;
        end
        if (y_min <= 1 || y_max >= 1022) begin
            $display("FAIL: Task3 Y clipped at DAC limit (%0d..%0d)",
                     y_min, y_max);
            failures = failures + 1;
        end
        if (absolute_difference(y_amplitude, 207) > 5) begin
            $display("FAIL: Task3 amplitude=%0d expected about 207",
                     y_amplitude);
            failures = failures + 1;
        end

        if (failures == 0)
            $display("PASS: Task3 period=%0d tap=%0d crossing/center=%0d/%0d Y=%0d..%0d amplitude=%0d",
                     PERIOD, dut.active_delay_latched, crossing_average, y_center,
                     y_min, y_max, y_amplitude);
        else
            $display("FAIL: %0d Task3 phase/amplitude check(s) failed",
                     failures);

        release dut.task1_loop_latency;
        release dut.task1_loop_latency_valid;
        release dut.task1_feedback_inverted;
        $finish;
    end

endmodule

module tb_task3_phase_alignment_75khz;
    tb_task3_phase_alignment #(
        .PERIOD (666)
    ) u_test ();
endmodule
