`timescale 1ns / 1ps

module tb_task1_phase_calibrator;

    localparam integer ENVELOPE_CYCLES = 50000;
    localparam integer HISTORY_DEPTH = 128;

    reg clk = 1'b0;
    reg rst_n = 1'b0;
    reg enable = 1'b1;
    reg signal_present = 1'b1;
    reg feedback_connected = 1'b1;
    reg feedback_inverted = 1'b0;
    reg [9:0] ref_sample = 10'd300;
    reg [9:0] feedback_sample = 10'd430;
    reg [31:0] period_cycles = 32'd500;

    wire [15:0] latency_ticks;
    wire latency_valid;
    wire locked;
    wire measured_feedback_inverted;
    wire [3:0] hold_reason;

    reg [9:0] reference_history [0:HISTORY_DEPTH-1];
    integer history_index;
    integer phase_index;
    integer feedback_latency;
    integer delayed_index;
    integer delayed_reference;
    integer cycle_count;
    integer failures = 0;
    integer init_index;

    always #10 clk = ~clk;

    task1_phase_calibrator #(
        .CLK_FREQ_HZ      (50_000_000),
        .ENVELOPE_CYCLES  (ENVELOPE_CYCLES),
        .MIN_SIGNAL_RANGE (32)
    ) dut (
        .clk               (clk),
        .rst_n             (rst_n),
        .enable_i          (enable),
        .ref_sample_i      (ref_sample),
        .feedback_sample_i (feedback_sample),
        .period_cycles_i   (period_cycles),
        .signal_present_i  (signal_present),
        .latency_ticks_o   (latency_ticks),
        .latency_valid_o   (latency_valid),
        .locked_o          (locked),
        .feedback_inverted_o(measured_feedback_inverted),
        .hold_reason_o     (hold_reason)
    );

    always @(negedge clk) begin
        if (rst_n) begin
            ref_sample = (phase_index < (period_cycles >> 1)) ?
                         10'd300 : 10'd700;

            if (feedback_latency == 0) begin
                delayed_reference = ref_sample;
            end else begin
                delayed_index = history_index - feedback_latency;
                if (delayed_index < 0)
                    delayed_index = delayed_index + HISTORY_DEPTH;
                delayed_reference = reference_history[delayed_index];
            end

            if (feedback_connected) begin
                // Deliberately use a different offset and gain on AD2. Its
                // independent envelope thresholds and dual-edge detector
                // must still find the delay with either analog polarity.
                if (feedback_inverted)
                    feedback_sample = (delayed_reference > 500) ?
                                      10'd430 : 10'd760;
                else
                    feedback_sample = (delayed_reference > 500) ?
                                      10'd760 : 10'd430;
            end else begin
                feedback_sample = 10'd512;
            end

            reference_history[history_index] = ref_sample;
            if (history_index == HISTORY_DEPTH-1)
                history_index = 0;
            else
                history_index = history_index + 1;

            if (phase_index == period_cycles-1)
                phase_index = 0;
            else
                phase_index = phase_index + 1;
        end
    end

    task reset_case;
        input [31:0] requested_period;
        input integer requested_latency;
        input integer requested_inverted;
        begin
            rst_n = 1'b0;
            period_cycles = requested_period;
            feedback_latency = requested_latency;
            feedback_connected = 1'b1;
            feedback_inverted = requested_inverted != 0;
            enable = 1'b1;
            signal_present = 1'b1;
            phase_index = 0;
            history_index = 0;
            ref_sample = 10'd300;
            feedback_sample = 10'd430;
            for (init_index = 0; init_index < HISTORY_DEPTH;
                 init_index = init_index + 1)
                reference_history[init_index] = 10'd300;
            repeat (5) @(posedge clk);
            @(negedge clk);
            rst_n = 1'b1;
        end
    endtask

    task wait_for_lock;
        input integer expected_latency;
        input integer maximum_cycles;
        begin
            cycle_count = 0;
            while (!latency_valid && cycle_count < maximum_cycles) begin
                @(posedge clk);
                #1;
                cycle_count = cycle_count + 1;
            end

            if (!latency_valid) begin
                $display("FAIL: period %0d did not lock within %0d clocks",
                         period_cycles, maximum_cycles);
                failures = failures + 1;
            end else begin
                if (latency_ticks > expected_latency+1 ||
                    (expected_latency > 0 &&
                     latency_ticks+1 < expected_latency)) begin
                    $display("FAIL: period %0d latency=%0d expected %0d",
                             period_cycles, latency_ticks,
                             expected_latency);
                    failures = failures + 1;
                end
                if (!locked) begin
                    $display("FAIL: period %0d valid without lock",
                             period_cycles);
                    failures = failures + 1;
                end
                if (measured_feedback_inverted !== feedback_inverted) begin
                    $display("FAIL: period %0d feedback polarity=%0d expected %0d",
                             period_cycles, measured_feedback_inverted,
                             feedback_inverted);
                    failures = failures + 1;
                end
            end
        end
    endtask

    task wait_for_continuous_tracking;
        input integer expected_latency;
        input integer maximum_cycles;
        integer lock_drop_count;
        begin
            cycle_count = 0;
            lock_drop_count = 0;
            while (latency_ticks != expected_latency &&
                   cycle_count < maximum_cycles) begin
                @(posedge clk);
                #1;
                cycle_count = cycle_count + 1;
                if (!locked)
                    lock_drop_count = lock_drop_count + 1;
            end

            if (latency_ticks != expected_latency) begin
                $display("FAIL: continuous tracker stayed at %0d, expected %0d",
                         latency_ticks, expected_latency);
                failures = failures + 1;
            end
            if (lock_drop_count != 0) begin
                $display("FAIL: small phase drift dropped lock for %0d clocks",
                         lock_drop_count);
                failures = failures + 1;
            end
        end
    endtask

    initial begin
        // The physical loop in the video crosses around zero ticks at 10 kHz.
        // Cover the exact same-clock case and the neighboring 1/2-tick cases
        // over the full 1 kHz to 100 kHz operating range.
        reset_case(32'd500, 0, 0);
        wait_for_lock(0, ENVELOPE_CYCLES + 500*12);

        reset_case(32'd500, 0, 1);
        wait_for_lock(0, ENVELOPE_CYCLES + 500*12);

        reset_case(32'd1000, 1, 0);
        wait_for_lock(1, ENVELOPE_CYCLES + 1000*12);

        reset_case(32'd1000, 1, 1);
        wait_for_lock(1, ENVELOPE_CYCLES + 1000*12);

        reset_case(32'd5000, 0, 0);
        wait_for_lock(0, ENVELOPE_CYCLES + 5000*12);

        reset_case(32'd5000, 0, 1);
        wait_for_lock(0, ENVELOPE_CYCLES + 5000*12);

        reset_case(32'd25000, 1, 0);
        wait_for_lock(1, ENVELOPE_CYCLES + 25000*12);

        reset_case(32'd25000, 1, 1);
        wait_for_lock(1, ENVELOPE_CYCLES + 25000*12);

        reset_case(32'd50000, 2, 0);
        wait_for_lock(2, ENVELOPE_CYCLES + 50000*12);

        reset_case(32'd50000, 2, 1);
        wait_for_lock(2, ENVELOPE_CYCLES + 50000*12);

        reset_case(32'd500, 12, 0);
        wait_for_lock(12, ENVELOPE_CYCLES + 500*12);

        reset_case(32'd500, 12, 1);
        wait_for_lock(12, ENVELOPE_CYCLES + 500*12);

        reset_case(32'd25000, 20, 0);
        wait_for_lock(20, ENVELOPE_CYCLES + 25000*10);

        reset_case(32'd25000, 20, 1);
        wait_for_lock(20, ENVELOPE_CYCLES + 25000*10);

        reset_case(32'd50000, 40, 0);
        wait_for_lock(40, ENVELOPE_CYCLES + 50000*10);

        reset_case(32'd50000, 40, 1);
        wait_for_lock(40, ENVELOPE_CYCLES + 50000*10);

        // One bad edge is clipped to half a tick at the estimator input and
        // must not move the integer delay tap or drop lock.
        force dut.feedback_edge = 1'b1;
        force dut.feedback_candidate_inverted = feedback_inverted;
        force dut.reference_seen = 1'b1;
        force dut.feedback_candidate = 32'd60;
        @(posedge clk);
        #1;
        if (!locked || latency_ticks != 16'd40) begin
            $display("FAIL: one phase outlier changed lock/tap (%0d/%0d)",
                     locked, latency_ticks);
            failures = failures + 1;
        end
        release dut.feedback_edge;
        release dut.feedback_candidate_inverted;
        release dut.reference_seen;
        release dut.feedback_candidate;

        force dut.feedback_edge = 1'b1;
        force dut.feedback_candidate_inverted = ~feedback_inverted;
        force dut.reference_seen = 1'b1;
        force dut.feedback_candidate = 32'd60;
        @(posedge clk);
        #1;
        if (!locked || latency_ticks != 16'd40 ||
            measured_feedback_inverted !== feedback_inverted) begin
            $display("FAIL: opposite-edge glitch changed lock/tap/polarity (%0d/%0d/%0d)",
                     locked, latency_ticks, measured_feedback_inverted);
            failures = failures + 1;
        end
        release dut.feedback_edge;
        release dut.feedback_candidate_inverted;
        release dut.reference_seen;
        release dut.feedback_candidate;

        // Move the AD2 feedback path after lock. The continuous estimator must
        // follow it without returning to acquisition or waiting for a new
        // eight-sample batch before beginning to correct the output.
        feedback_latency = 44;
        wait_for_continuous_tracking(44, 50000*32);

        feedback_connected = 1'b0;
        // Loss detection intentionally allows four input periods so a noisy
        // or clipped cycle cannot drop a valid calibration immediately.
        repeat (50000*4 + 100) @(posedge clk);
        #1;
        if (locked) begin
            $display("FAIL: feedback disconnect did not clear lock");
            failures = failures + 1;
        end
        if (!latency_valid || latency_ticks < 16'd43 ||
            latency_ticks > 16'd45) begin
            $display("FAIL: disconnect lost last calibration (%0d/%0d)",
                     latency_valid, latency_ticks);
            failures = failures + 1;
        end
        if (hold_reason != 4'h5) begin
            $display("FAIL: disconnect reason=%0h expected FLOW", hold_reason);
            failures = failures + 1;
        end

        reset_case(32'd500, 2, 0);
        wait_for_lock(2, ENVELOPE_CYCLES + 500*12);
        feedback_latency = 1;
        wait_for_continuous_tracking(1, 500*32);
        feedback_latency = 0;
        wait_for_continuous_tracking(0, 500*32);
        feedback_latency = 1;
        wait_for_continuous_tracking(1, 500*32);
        feedback_latency = 2;
        wait_for_continuous_tracking(2, 500*32);

        if (failures == 0)
            $display("PASS: auto phase tracking verified from 1-100 kHz, zero/one/two ticks, both polarities, drift and disconnect reasons");
        else
            $display("FAIL: %0d Task1 self-lock check(s) failed", failures);
        $finish;
    end

endmodule
