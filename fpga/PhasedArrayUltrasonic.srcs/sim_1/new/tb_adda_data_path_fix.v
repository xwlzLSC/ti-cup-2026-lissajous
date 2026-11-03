`timescale 1ns / 1ps

module tb_adda_data_path_fix;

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
    wire [3:0] phase_hold_reason;

    integer failures;
    integer index;
    integer sample_code;
    integer right_max;
    integer right_min;
    integer left_max;
    integer left_min;
    integer global_max;
    integer global_min;
    integer x_max;
    integer x_min;
    integer x_amplitude;
    integer y_amplitude;
    integer up_extent;
    integer down_extent;
    integer unbalanced_up_extent;
    integer unbalanced_down_extent;
    integer balanced_up_extent;
    integer balanced_down_extent;
    integer unknown_y_count;
    integer mean_unknown_reported;
    integer internal_y_sample;
    real angle;
    real sine_value;

    always #10 clk = ~clk;

    always @(negedge clk) begin
        #1;
        if (rst_n && (^dut.product_mean_accumulator === 1'bx) &&
            !mean_unknown_reported) begin
            $display("DEBUG: mean first unknown at %0t mode=%0d active=%0d pipe=%0d delayed=%h product_reg=%h error=%h",
                     $time, lissajous_mode, dut.active_delay_latched,
                     dut.delay_pipeline_valid,
                     dut.delayed_sample_safe, dut.double_product_reg,
                     dut.product_mean_error);
            mean_unknown_reported = 1;
        end
    end

    adda_data_path dut (
        .clk             (clk),
        .rst_n           (rst_n),
        .ad_ch1_data     (ad_ch1_data),
        .ad_ch2_data     (ad_ch2_data),
        .lissajous_mode  (lissajous_mode),
        .phase_trim      (phase_trim),
        .amplitude_index (amplitude_index),
        .period_cycles   (period_cycles),
        .signal_present  (signal_present),
        .ad_ch1_sample   (ad_ch1_sample),
        .ad_ch2_sample   (ad_ch2_sample),
        .da_ch1_data     (da_ch1_data),
        .da_ch2_data     (da_ch2_data),
        .phase_calibrated_o(phase_calibrated),
        .phase_locked_o  (phase_locked),
        .phase_delta_ticks_o(phase_delta_ticks),
        .applied_delay_ticks_o(applied_delay_ticks),
        .phase_feedback_inverted_o(phase_feedback_inverted),
        .phase_reason_o   (phase_hold_reason)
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

    task check_auto_delay;
        input [1:0] requested_mode;
        input signed [7:0] requested_trim;
        input [31:0] requested_period;
        input [15:0] expected_delay;
        begin
            @(negedge clk);
            lissajous_mode = requested_mode;
            phase_trim = requested_trim;
            period_cycles = requested_period;
            repeat (4) @(posedge clk);
            #1;
            if (dut.active_delay_latched !== expected_delay) begin
                $display("FAIL: mode=%0d period=%0d trim=%0d delay=%0d expected=%0d",
                         requested_mode, requested_period, requested_trim,
                         dut.active_delay_latched, expected_delay);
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
        phase_trim = -8'sd1;
        amplitude_index = 2'd3;
        period_cycles = 32'd499;
        signal_present = 1'b1;
        failures = 0;
        mean_unknown_reported = 0;

        #75;
        rst_n = 1'b1;
        repeat (2) @(negedge clk);
        #1;

        // Without a completed AD2 calibration, Task1 starts as a true direct
        // path and the legacy phase byte is ignored.
        if (dut.active_delay_latched !== 16'd0) begin
            $display("FAIL: uncalibrated Task1 delay=%0d expected 0",
                     dut.active_delay_latched);
            failures = failures + 1;
        end

        @(posedge clk);
        ad_ch1_data = 10'd600;
        @(negedge clk);
        #1;
        if (dut.lissajous_code !== 10'd600 ||
            da_ch1_data !== ~10'd600) begin
            $display("FAIL: uncalibrated Task1 is not direct (%0d/%0d)",
                     dut.lissajous_code, da_ch1_data);
            failures = failures + 1;
        end

        // Isolate the common automatic-delay arithmetic from the crossing
        // detector, which is covered in tb_task1_phase_calibrator.
        @(negedge clk);
        period_cycles = 32'd500;
        force dut.task1_loop_latency = 16'd12;
        force dut.task1_loop_latency_valid = 1'b1;
        check_auto_delay(2'd0, 8'sd0, 32'd500, 16'd496);
        check_auto_delay(2'd1, 8'sd0, 32'd500, 16'd120);
        check_auto_delay(2'd2, 8'sd0, 32'd500, 16'd104);
        if (dut.eight_peak_window_length !== 17'd4096) begin
            $display("FAIL: 100 kHz Task3 peak window=%0d expected 4096",
                     dut.eight_peak_window_length);
            failures = failures + 1;
        end
        check_auto_delay(2'd3, 8'sd0, 32'd500, 16'd120);

        // Tasks1-4 are fully automatic. Legacy UART phase bytes must not move
        // any tap, including malformed values from an older STM32 image.
        check_auto_delay(2'd0, 8'sd1,   32'd500, 16'd496);
        check_auto_delay(2'd1, -8'sd9,  32'd500, 16'd120);
        check_auto_delay(2'd2, 8'sd127, 32'd500, 16'd104);
        check_auto_delay(2'd3, 8'sh80,  32'd500, 16'd120);

        // At 100 kHz, one period tick is tolerated but a stable two-tick
        // change must update the automatic tap after the three confirmations.
        check_auto_delay(2'd0, 8'sd0, 32'd501, 16'd496);
        check_auto_delay(2'd0, 8'sd0, 32'd502, 16'd498);
        check_auto_delay(2'd0, 8'sd0, 32'd500, 16'd496);
        if (phase_delta_ticks !== 32'sd12) begin
            $display("FAIL: normal feedback phase delta=%0d expected 12",
                     phase_delta_ticks);
            failures = failures + 1;
        end

        // A locked zero-delay result stays on the periodic BRAM path. This
        // makes the 0-to-1 tick transition a one-tap move instead of switching
        // between the direct bypass and almost one full period of memory.
        force dut.task1_loop_latency = 16'd0;
        check_auto_delay(2'd0, 8'sd0, 32'd500, 16'd8);
        force dut.task1_loop_latency = 16'd1;
        check_auto_delay(2'd0, 8'sd0, 32'd500, 16'd7);
        force dut.task1_loop_latency = 16'd12;

        // Reproduce the 10 kHz period spread seen in the video. The displayed
        // measurement may move between 4996 and 5006, but the control period
        // and Task1 tap must remain fixed at their 5000-clock values.
        check_auto_delay(2'd0, 8'sd0, 32'd5000, 16'd4996);
        repeat (4) begin
            @(negedge clk);
            period_cycles = 32'd4996;
            @(posedge clk);
            @(negedge clk);
            period_cycles = 32'd5006;
            @(posedge clk);
        end
        #1;
        if (dut.delay_period_latched !== 32'd5000 ||
            dut.active_delay_latched !== 16'd4996) begin
            $display("FAIL: video-like period jitter moved control P/D to %0d/%0d",
                     dut.delay_period_latched, dut.active_delay_latched);
            failures = failures + 1;
        end

        // A real frequency step is accepted after three consistent period
        // measurements and recomputes the tap from that stable period.
        check_auto_delay(2'd0, 8'sd0, 32'd5100, 16'd5096);

        // An inverted analog loop has an additional half-period displacement.
        // Verify that both telemetry and every Task compensate that polarity.
        force dut.task1_feedback_inverted = 1'b1;
        check_auto_delay(2'd0, 8'sd0, 32'd500, 16'd246);
        check_auto_delay(2'd1, 8'sd0, 32'd500, 16'd370);
        check_auto_delay(2'd2, 8'sd0, 32'd500, 16'd354);
        check_auto_delay(2'd3, 8'sd0, 32'd500, 16'd370);
        if (phase_delta_ticks !== -32'sd238 ||
            phase_feedback_inverted !== 1'b1 ||
            applied_delay_ticks !== 32'd370) begin
            $display("FAIL: inverted feedback telemetry delta/polarity/tap=%0d/%0d/%0d",
                     phase_delta_ticks, phase_feedback_inverted,
                     applied_delay_ticks);
            failures = failures + 1;
        end
        release dut.task1_feedback_inverted;

        // A new calibration must update any active Task, not just Task1.
        force dut.task1_loop_latency = 16'd20;
        check_auto_delay(2'd3, 8'sd0, 32'd500, 16'd112);

        // 2 kHz: P=25000, L=20.
        check_auto_delay(2'd0, 8'sd0, 32'd25000, 16'd24988);
        check_auto_delay(2'd1, 8'sd0, 32'd25000, 16'd6237);
        check_auto_delay(2'd2, 8'sd0, 32'd25000, 16'd6213);
        check_auto_delay(2'd3, 8'sd0, 32'd25000, 16'd6237);

        // 1 kHz: P=50000, L=40.
        force dut.task1_loop_latency = 16'd40;
        check_auto_delay(2'd0, 8'sd0, 32'd50000, 16'd49968);
        check_auto_delay(2'd1, 8'sd0, 32'd50000, 16'd12467);
        check_auto_delay(2'd2, 8'sd0, 32'd50000, 16'd12423);
        if (dut.eight_peak_window_length !== 17'd100000) begin
            $display("FAIL: 1 kHz Task3 peak window=%0d expected 100000",
                     dut.eight_peak_window_length);
            failures = failures + 1;
        end
        check_auto_delay(2'd3, 8'sd0, 32'd50000, 16'd12467);

        // Task3 can become negative at high loop latency; it must wrap by one
        // complete input period instead of being clamped to zero.
        force dut.task1_loop_latency = 16'd100;
        check_auto_delay(2'd2, 8'sd0, 32'd500, 16'd428);

        // Task4 retains its four amplitude choices while the other tasks use
        // full scale regardless of the stored amplitude byte.
        @(negedge clk);
        lissajous_mode = 2'd3;
        amplitude_index = 2'd0;
        #1;
        if (dut.selected_amp !== 2'd0) begin
            $display("FAIL: Task4 25-percent amplitude was not selected");
            failures = failures + 1;
        end
        @(negedge clk);
        amplitude_index = 2'd3;
        #1;
        if (dut.selected_amp !== 2'd3) begin
            $display("FAIL: Task4 100-percent amplitude was not selected");
            failures = failures + 1;
        end
        @(negedge clk);
        lissajous_mode = 2'd1;
        amplitude_index = 2'd0;
        #1;
        if (dut.selected_amp !== 2'd3) begin
            $display("FAIL: Task2 did not remain at full amplitude");
            failures = failures + 1;
        end

        // The 1.25 gain correction maps the 4 Vpp converter operating point
        // back to full X amplitude without restoring the old clipping gain.
        force dut.product_without_dc = 25'sd16384;
        #1;
        if (dut.double_scaled_wide !== -25'sd160) begin
            $display("FAIL: Task3 unity-amplitude gain=%0d expected -160",
                     dut.double_scaled_wide);
            failures = failures + 1;
        end
        release dut.product_without_dc;

        // Return to the original 100 kHz Task3 operating point for the shape
        // and peak-balance regressions below.
        force dut.task1_loop_latency = 16'd12;
        check_auto_delay(2'd2, 8'sd0, 32'd500, 16'd104);
        ad_ch1_data = 10'd540;

        // Use a 100 kHz sine deliberately offset from code 512. Let both Q16
        // estimators settle, then compare all four lobe extents.
        right_max = 0;
        right_min = 1024;
        left_max = 0;
        left_min = 1024;
        global_max = 0;
        global_min = 1024;
        x_max = 0;
        x_min = 1024;
        unknown_y_count = 0;

        // Allow the decimated Task3 DC estimators and gain-servo warmup to
        // settle before comparing the four lobe extents.
        for (index = 0; index < 6000000; index = index + 1) begin
            @(posedge clk);
            angle = 6.283185307179586 * (index % 500) / 500.0;
            sample_code = 540 + $rtoi(205.0 * $sin(angle));
            ad_ch1_data = sample_code;
            @(negedge clk);
            #1;

            if (index >= 399000) begin
                if (ad_ch1_sample > x_max)
                    x_max = ad_ch1_sample;
                if (ad_ch1_sample < x_min)
                    x_min = ad_ch1_sample;
                if (^dut.lissajous_code === 1'bx) begin
                    if (unknown_y_count == 0)
                        $display("FAIL: Task3 Y is unknown; delayed=%h current=%h product=%h mean=%h",
                                 dut.delayed_sample_safe,
                                 dut.current_centered,
                                 dut.double_product,
                                 dut.product_mean_estimate);
                    unknown_y_count = unknown_y_count + 1;
                end else begin
                    if (dut.lissajous_code > global_max)
                        global_max = dut.lissajous_code;
                    if (dut.lissajous_code < global_min)
                        global_min = dut.lissajous_code;

                    if (ad_ch1_sample > 10'd540) begin
                        if (dut.lissajous_code > right_max)
                            right_max = dut.lissajous_code;
                        if (dut.lissajous_code < right_min)
                            right_min = dut.lissajous_code;
                    end else if (ad_ch1_sample < 10'd540) begin
                        if (dut.lissajous_code > left_max)
                            left_max = dut.lissajous_code;
                        if (dut.lissajous_code < left_min)
                            left_min = dut.lissajous_code;
                    end
                end
            end
        end

        if (unknown_y_count != 0) begin
            $display("FAIL: Task3 produced %0d unknown Y samples",
                     unknown_y_count);
            failures = failures + 1;
        end

        if (absolute_difference(dut.adc_center_estimate, 540) > 1) begin
            $display("FAIL: ADC center estimate=%0d expected about 540",
                     dut.adc_center_estimate);
            failures = failures + 1;
        end

        if (absolute_difference(x_max - 540, 540 - x_min) > 1) begin
            $display("FAIL: horizontal extents are asymmetric (%0d/%0d)",
                     x_max - 540, 540 - x_min);
            failures = failures + 1;
        end

        if (absolute_difference(right_max, left_max) > 4 ||
            absolute_difference(right_min, left_min) > 4) begin
            $display("FAIL: left/right Task3 extents differ R=%0d..%0d L=%0d..%0d",
                     right_min, right_max, left_min, left_max);
            failures = failures + 1;
        end

        up_extent = global_max - 512;
        down_extent = 512 - global_min;
        if (absolute_difference(up_extent, down_extent) > 4) begin
            $display("FAIL: up/down Task3 extents differ +%0d/-%0d",
                     up_extent, down_extent);
            failures = failures + 1;
        end

        x_amplitude = (x_max - x_min) / 2;
        y_amplitude = (global_max - global_min) / 2;
        if (global_min <= 1 || global_max >= 1022) begin
            $display("FAIL: Task3 Y clipped at DAC limit (%0d..%0d)",
                     global_min, global_max);
            failures = failures + 1;
        end
        if (absolute_difference(x_amplitude, y_amplitude) > 32) begin
            $display("FAIL: Task3 changed amplitude X=%0d Y=%0d",
                     x_amplitude, y_amplitude);
            failures = failures + 1;
        end

        $display("INFO: center=%0d X=%0d..%0d Y=%0d..%0d amp=%0d/%0d R=%0d..%0d L=%0d..%0d",
                 dut.adc_center_estimate, x_min, x_max,
                 global_min, global_max, x_amplitude, y_amplitude,
                 right_min, right_max,
                 left_min, left_max);

        // A continuous phase correction must not blank the DAC pipeline. The
        // RAM is fully populated by this point, so validity must stay asserted
        // while the automatic tap moves in either direction.
        force dut.task1_loop_latency = 16'd13;
        repeat (12) begin
            @(negedge clk);
            #1;
            if (!dut.delay_pipeline_valid) begin
                $display("FAIL: tracking update blanked the delay pipeline");
                failures = failures + 1;
            end
        end
        force dut.task1_loop_latency = 16'd12;
        repeat (12) begin
            @(negedge clk);
            #1;
            if (!dut.delay_pipeline_valid) begin
                $display("FAIL: reverse tracking update blanked the delay pipeline");
                failures = failures + 1;
            end
        end

        // Hardware-like stress test: unequal positive/negative input gain,
        // DC offset, and deterministic sample noise. Hold both sign gains at
        // unity to establish the raw pre-limiter mismatch, then release them
        // and verify that each independently converges to the +/-195 target.
        @(negedge clk);
        lissajous_mode = 2'd1;
        ad_ch1_data = 10'd540;
        repeat (8) @(negedge clk);
        lissajous_mode = 2'd2;
        force dut.eight_positive_gain_q12 = 14'sd4096;
        force dut.eight_negative_gain_q12 = 14'sd4096;

        for (index = 0; index < 6000000; index = index + 1) begin
            @(posedge clk);
            angle = 6.283185307179586 * (index % 500) / 500.0;
            sine_value = $sin(angle);
            if (sine_value >= 0.0)
                sample_code = 540 + $rtoi(198.0 * sine_value);
            else
                sample_code = 540 + $rtoi(166.0 * sine_value);
            sample_code = sample_code +
                          $rtoi(21.0 * $sin(2.0 * angle));
            sample_code = sample_code + ((index * 17) % 7) - 3;
            ad_ch1_data = sample_code;
        end

        global_max = -4096;
        global_min = 4096;
        for (index = 0; index < 5000; index = index + 1) begin
            @(posedge clk);
            angle = 6.283185307179586 * (index % 500) / 500.0;
            sine_value = $sin(angle);
            if (sine_value >= 0.0)
                sample_code = 540 + $rtoi(198.0 * sine_value);
            else
                sample_code = 540 + $rtoi(166.0 * sine_value);
            sample_code = sample_code +
                          $rtoi(21.0 * $sin(2.0 * angle));
            sample_code = sample_code + ((index * 17) % 7) - 3;
            ad_ch1_data = sample_code;
            @(negedge clk);
            #1;
            internal_y_sample = $signed(dut.eight_output_centered);
            if (internal_y_sample > global_max)
                global_max = internal_y_sample;
            if (internal_y_sample < global_min)
                global_min = internal_y_sample;
        end
        unbalanced_up_extent = global_max;
        unbalanced_down_extent = -global_min;

        release dut.eight_positive_gain_q12;
        release dut.eight_negative_gain_q12;
        // Cross the 83.9 ms warmup and leave enough complete peak windows for
        // both sign gains to converge.
        for (index = 0; index < 6000000; index = index + 1) begin
            @(posedge clk);
            angle = 6.283185307179586 * (index % 500) / 500.0;
            sine_value = $sin(angle);
            if (sine_value >= 0.0)
                sample_code = 540 + $rtoi(198.0 * sine_value);
            else
                sample_code = 540 + $rtoi(166.0 * sine_value);
            sample_code = sample_code +
                          $rtoi(21.0 * $sin(2.0 * angle));
            sample_code = sample_code + ((index * 17) % 7) - 3;
            ad_ch1_data = sample_code;
        end

        global_max = -4096;
        global_min = 4096;
        right_max = 0;
        right_min = 1024;
        for (index = 0; index < 5000; index = index + 1) begin
            @(posedge clk);
            angle = 6.283185307179586 * (index % 500) / 500.0;
            sine_value = $sin(angle);
            if (sine_value >= 0.0)
                sample_code = 540 + $rtoi(198.0 * sine_value);
            else
                sample_code = 540 + $rtoi(166.0 * sine_value);
            sample_code = sample_code +
                          $rtoi(21.0 * $sin(2.0 * angle));
            sample_code = sample_code + ((index * 17) % 7) - 3;
            ad_ch1_data = sample_code;
            @(negedge clk);
            #1;
            internal_y_sample = $signed(dut.eight_output_centered);
            if (internal_y_sample > global_max)
                global_max = internal_y_sample;
            if (internal_y_sample < global_min)
                global_min = internal_y_sample;
            if (dut.lissajous_code > right_max)
                right_max = dut.lissajous_code;
            if (dut.lissajous_code < right_min)
                right_min = dut.lissajous_code;
        end
        balanced_up_extent = global_max;
        balanced_down_extent = -global_min;

        $display("INFO: distorted Task3 raw before +%0d/-%0d after +%0d/-%0d gains=%0d/%0d output=%0d..%0d",
                 unbalanced_up_extent, unbalanced_down_extent,
                 balanced_up_extent, balanced_down_extent,
                 dut.eight_positive_gain_q12,
                 dut.eight_negative_gain_q12, right_min, right_max);
        if (absolute_difference(balanced_up_extent,
                                balanced_down_extent) > 4) begin
            $display("FAIL: Task3 peak servo did not balance distorted input");
            failures = failures + 1;
        end
        if (absolute_difference(balanced_up_extent,
                                balanced_down_extent) >=
            absolute_difference(unbalanced_up_extent,
                                unbalanced_down_extent)) begin
            $display("FAIL: Task3 peak servo did not improve distorted input");
            failures = failures + 1;
        end
        if ((absolute_difference(balanced_up_extent, 207) > 4) ||
            (absolute_difference(balanced_down_extent, 207) > 4)) begin
            $display("FAIL: Task3 amplitude servo missed +/-207 raw target (+%0d/-%0d gains=%0d/%0d)",
                     balanced_up_extent, balanced_down_extent,
                     dut.eight_positive_gain_q12,
                     dut.eight_negative_gain_q12);
            failures = failures + 1;
        end
        if (right_min < 305 || right_max > 719) begin
            $display("FAIL: Task3 +/-207 protection range violated (%0d..%0d)",
                     right_min, right_max);
            failures = failures + 1;
        end

        if (failures == 0)
            $display("PASS: Tasks1-4 auto phase taps and Task3 balance verified");
        else
            $display("FAIL: %0d self-check(s) failed", failures);

        $finish;
    end

endmodule
