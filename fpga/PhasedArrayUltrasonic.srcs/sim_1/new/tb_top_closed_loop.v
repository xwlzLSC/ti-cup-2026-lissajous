`timescale 1ns / 1ps

module tb_top_closed_loop;

    reg         clk_50m;
    reg         task5_dds_10khz_n;
    reg         task5_width_100us_n;
    reg         task5_width_500us_n;
    reg         task5_width_2000us_n;
    reg  [9:0]  ad_ch1_data;
    reg  [9:0]  ad_ch2_data;
    reg         uart_rx;
    wire        ad_clk1;
    wire        ad_oe1;
    wire        ad_clk2;
    wire        ad_oe2;
    wire [9:0]  da_ch1_data;
    wire        da_clk1;
    wire [9:0]  da_ch2_data;
    wire        da_clk2;
    wire        uart_tx;
    wire [3:0]  led;

    reg [9:0] forced_manual_da1;
    reg [9:0] forced_manual_da2;
    reg [9:0] forced_auto_code;
    integer failures;

    top_ad_da_uart #(
        .CLK_FREQ_HZ           (50_000_000),
        .BAUD_RATE             (5_000_000),
        .FREQ_GATE_CYCLES      (1_000),
        .FRAME_INTERVAL_CYCLES (512),
        .ZERO_WAIT_CYCLES      (64)
    ) dut (
        .clk_50m    (clk_50m),
        .task5_dds_10khz_n(task5_dds_10khz_n),
        .task5_width_100us_n(task5_width_100us_n),
        .task5_width_500us_n(task5_width_500us_n),
        .task5_width_2000us_n(task5_width_2000us_n),
        .ad_ch1_data(ad_ch1_data),
        .ad_clk1    (ad_clk1),
        .ad_oe1     (ad_oe1),
        .ad_ch2_data(ad_ch2_data),
        .ad_clk2    (ad_clk2),
        .ad_oe2     (ad_oe2),
        .da_ch1_data(da_ch1_data),
        .da_clk1    (da_clk1),
        .da_ch2_data(da_ch2_data),
        .da_clk2    (da_clk2),
        .uart_rx    (uart_rx),
        .uart_tx    (uart_tx),
        .led        (led)
    );

    always #10 clk_50m = ~clk_50m;

    initial begin
        clk_50m = 1'b0;
        task5_dds_10khz_n = 1'b1;
        task5_width_100us_n = 1'b1;
        task5_width_500us_n = 1'b1;
        task5_width_2000us_n = 1'b1;
        ad_ch1_data = 10'd512;
        ad_ch2_data = 10'd512;
        uart_rx = 1'b1;
        forced_manual_da1 = 10'h123;
        forced_manual_da2 = 10'h2d5;
        forced_auto_code = 10'h071;
        failures = 0;

        repeat (20) @(posedge clk_50m);
        #1;
        if (dut.core_rst_n !== 1'b1) begin
            $display("FAIL: internal power-on reset did not release");
            failures = failures + 1;
        end

        force dut.manual_da_ch1_data = forced_manual_da1;
        force dut.manual_da_ch2_data = forced_manual_da2;
        force dut.auto_enable = 1'b0;
        force dut.manual_dds_10khz_enable = 1'b0;
        #1;
        if (da_ch1_data !== forced_manual_da1 ||
            da_ch2_data !== forced_manual_da2) begin
            $display("FAIL: Tasks1-4 DAC routing DA1/DA2=%03x/%03x expected=%03x/%03x",
                     da_ch1_data, da_ch2_data,
                     forced_manual_da1, forced_manual_da2);
            failures = failures + 1;
        end

        force dut.auto_enable = 1'b1;
        force dut.auto_dac_code = forced_auto_code;
        #1;
        if (da_ch1_data !== ~forced_auto_code ||
            da_ch2_data !== forced_manual_da2) begin
            $display("FAIL: Task5 DAC routing DA1/DA2=%03x/%03x",
                     da_ch1_data, da_ch2_data);
            failures = failures + 1;
        end

        // During Task5 standby the active-low LEDs give visible feedback for
        // the fixed duration: D6/D7/D8 correspond to 0.1/0.5/2 ms.
        force dut.auto_kind = 2'd3; // KIND_STANDBY; width code 3 is now a 5 ms probe
        force dut.auto_probe_width = 2'd3;
        force dut.auto_standby_width_index = 2'd0;
        #1;
        if (led !== 4'b1110) begin
            $display("FAIL: 0.1 ms standby LED code=%b expected=1110", led);
            failures = failures + 1;
        end
        force dut.auto_standby_width_index = 2'd1;
        #1;
        if (led !== 4'b1101) begin
            $display("FAIL: 0.5 ms standby LED code=%b expected=1101", led);
            failures = failures + 1;
        end
        force dut.auto_standby_width_index = 2'd2;
        #1;
        if (led !== 4'b1011) begin
            $display("FAIL: 2 ms standby LED code=%b expected=1011", led);
            failures = failures + 1;
        end
        release dut.auto_kind;
        release dut.auto_probe_width;
        release dut.auto_standby_width_index;
        force dut.auto_enable = 1'b0;

        // K4's manual DDS owns DA1 even without an STM32 Task5 command. D9 is
        // the active-low manual DDS indicator while D6/D7/D8 remain off.
        force dut.manual_dds_10khz_enable = 1'b1;
        #1;
        if (da_ch1_data !== ~forced_auto_code ||
            da_ch2_data !== forced_manual_da2) begin
            $display("FAIL: manual K4 DDS did not own DA1");
            failures = failures + 1;
        end
        if (led !== 4'b0111) begin
            $display("FAIL: manual K4 DDS LED code=%b expected=0111", led);
            failures = failures + 1;
        end
        force dut.manual_dds_10khz_enable = 1'b0;

        force dut.signal_present = 1'b1;
        force dut.last_period_cycles = 32'd500;
        force dut.u_adda_data_path.task1_loop_latency = 16'd12;
        force dut.u_adda_data_path.task1_loop_latency_valid = 1'b1;
        force dut.u_adda_data_path.task1_phase_locked = 1'b1;
        force dut.u_adda_data_path.task1_feedback_inverted = 1'b0;
        force dut.u_adda_data_path.task1_hold_reason = 4'h0;
        force dut.u_adda_data_path.active_delay_latched = 16'd112;
        #1;
        if (dut.phase_delta_ticks !== 32'sd12 ||
            dut.applied_delay_ticks !== 32'd112 ||
            dut.phase_calibrated !== 1'b1 || dut.phase_locked !== 1'b1) begin
            $display("FAIL: closed-loop telemetry delta/delay/valid/locked=%0d/%0d/%0d/%0d",
                     dut.phase_delta_ticks, dut.applied_delay_ticks,
                     dut.phase_calibrated, dut.phase_locked);
            failures = failures + 1;
        end

        @(posedge dut.frame_valid);
        #1;
        if (dut.frame_phase_delta_ticks !== 32'sd12 ||
            dut.frame_applied_delay_ticks !== 32'd112 ||
            dut.frame_flags[2:1] !== 2'b11) begin
            $display("FAIL: UART phase frame delta/delay/flags=%0d/%0d/%02x",
                     dut.frame_phase_delta_ticks,
                     dut.frame_applied_delay_ticks, dut.frame_flags);
            failures = failures + 1;
        end

        if (failures == 0)
            $display("PASS: closed-loop routing, Task5 mux/duration LEDs, applied delay and phase telemetry verified");
        else
            $display("FAIL: %0d closed-loop top-level check(s) failed", failures);

        release dut.manual_da_ch1_data;
        release dut.manual_da_ch2_data;
        release dut.auto_enable;
        release dut.manual_dds_10khz_enable;
        release dut.auto_dac_code;
        release dut.signal_present;
        release dut.last_period_cycles;
        release dut.u_adda_data_path.task1_loop_latency;
        release dut.u_adda_data_path.task1_loop_latency_valid;
        release dut.u_adda_data_path.task1_phase_locked;
        release dut.u_adda_data_path.task1_feedback_inverted;
        release dut.u_adda_data_path.task1_hold_reason;
        release dut.u_adda_data_path.active_delay_latched;
        $finish;
    end

    initial begin
        #200_000;
        $display("FAIL: closed-loop top-level simulation timeout");
        $finish;
    end

endmodule
