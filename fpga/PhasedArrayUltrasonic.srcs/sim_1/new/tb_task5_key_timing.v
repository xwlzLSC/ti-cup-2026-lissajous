`timescale 1ns / 1ps

module tb_task5_key_timing;

    localparam [31:0] WIDTH_100US  = 32'd5000;
    localparam [31:0] WIDTH_500US  = 32'd25000;
    localparam [31:0] WIDTH_2000US = 32'd100000;

    reg clk = 1'b0;
    reg rst_n = 1'b0;
    reg dds_10khz_n = 1'b1;
    reg width_100us_n = 1'b1;
    reg width_500us_n = 1'b1;
    reg width_2000us_n = 1'b1;
    reg auto_enable = 1'b0;
    reg [1:0] auto_kind = 2'd3;
    reg [1:0] probe_width = 2'd3;
    reg command_toggle = 1'b0;

    wire [31:0] width_cycles;
    wire [1:0] width_index;
    wire manual_dds_10khz_enable;
    wire [9:0] dac_code;

    always #10 clk = ~clk;

    lissajous_auto_wave dut (
        .clk                     (clk),
        .rst_n                   (rst_n),
        .manual_dds_10khz_n_i    (dds_10khz_n),
        .standby_width_100us_n_i (width_100us_n),
        .standby_width_500us_n_i (width_500us_n),
        .standby_width_2000us_n_i(width_2000us_n),
        .auto_enable_i           (auto_enable),
        .auto_kind_i             (auto_kind),
        .probe_width_i           (probe_width),
        .dual_offset_7ms_i       (1'b1),
        .target_shape_i          (2'd1),
        .target_amplitude_i      (8'hff),
        .target_phase_i          (8'd0),
        .target_tuning_word_i    (32'd1),
        .command_toggle_i        (command_toggle),
        .standby_width_cycles_o  (width_cycles),
        .standby_width_index_o   (width_index),
        .manual_dds_10khz_enable_o(manual_dds_10khz_enable),
        .dac_code_o              (dac_code)
    );

    task press_k4;
        begin
            dds_10khz_n = 1'b0;
            repeat (600000) @(posedge clk);
            dds_10khz_n = 1'b1;
            repeat (600000) @(posedge clk);
        end
    endtask

    task press_k5;
        begin
            width_100us_n = 1'b0;
            repeat (600000) @(posedge clk);
            width_100us_n = 1'b1;
            repeat (600000) @(posedge clk);
        end
    endtask

    task press_k6;
        begin
            width_500us_n = 1'b0;
            repeat (600000) @(posedge clk);
            width_500us_n = 1'b1;
            repeat (600000) @(posedge clk);
        end
    endtask

    task press_k7;
        begin
            width_2000us_n = 1'b0;
            repeat (600000) @(posedge clk);
            width_2000us_n = 1'b1;
            repeat (600000) @(posedge clk);
        end
    endtask

    initial begin
        repeat (5) @(posedge clk);
        rst_n = 1'b1;
        repeat (5) @(posedge clk);

        if (width_index !== 2'd0 || width_cycles !== WIDTH_100US) begin
            $display("FAIL: default duration is not 0.1 ms");
            $finish;
        end

        if (manual_dds_10khz_enable !== 1'b0) begin
            $display("FAIL: manual DDS enabled at reset");
            $finish;
        end

        // K4 is no longer reset. It selects a persistent, FPGA-local 10 kHz
        // sine with the rounded 50 MHz/32-bit DDS tuning word.
        press_k4();
        if (manual_dds_10khz_enable !== 1'b1) begin
            $display("FAIL: K4 did not enable manual 10 kHz DDS");
            $finish;
        end
        if (dut.dds_tuning_word !== 32'd858993) begin
            $display("FAIL: 50 MHz 10 kHz tuning word=%0d expected=858993",
                     dut.dds_tuning_word);
            $finish;
        end

        // Exercise production 10 ms debounce at the real 50 MHz clock.
        press_k7();
        if (manual_dds_10khz_enable !== 1'b0 ||
            width_index !== 2'd2 || width_cycles !== WIDTH_2000US) begin
            $display("FAIL: K7 did not exit DDS and select 2 ms");
            $finish;
        end

        auto_enable = 1'b1;
        command_toggle = ~command_toggle;
        repeat (8) @(posedge clk);
        if (width_cycles !== WIDTH_2000US || width_index !== 2'd2) begin
            $display("FAIL: K7 2 ms duration did not persist into standby");
            $finish;
        end

        press_k5();
        if (manual_dds_10khz_enable !== 1'b0 ||
            width_index !== 2'd0 || width_cycles !== WIDTH_100US) begin
            $display("FAIL: K5 did not exit DDS and select 0.1 ms");
            $finish;
        end

        press_k6();
        if (manual_dds_10khz_enable !== 1'b0 ||
            width_index !== 2'd1 || width_cycles !== WIDTH_500US) begin
            $display("FAIL: K6 did not exit DDS and select 0.5 ms");
            $finish;
        end

        $display("PASS: production 50 MHz K4 10 kHz DDS and K5/K6/K7 fixed duration selection verified");
        $finish;
    end

endmodule
