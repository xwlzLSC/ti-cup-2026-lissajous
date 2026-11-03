`timescale 1ns / 1ps

module tb_task5_probe_timing;

    localparam integer PERIOD_CYCLES = 500000;

    reg clk = 1'b0;
    reg rst_n = 1'b0;
    reg [1:0] auto_kind = 2'd0;
    reg [1:0] probe_width = 2'd0;
    reg dual_offset_7ms = 1'b0;
    reg command_toggle = 1'b0;
    wire [9:0] dac_code;

    integer active_count;
    integer active_a_count;
    integer active_b_count;
    integer first_a;
    integer first_b;
    integer index;
    integer minimum_active_code;
    integer maximum_active_code;
    integer idle_high_count;
    integer idle_low_count;

    always #10 clk = ~clk;

    lissajous_auto_wave dut (
        .clk(clk),
        .rst_n(rst_n),
        .manual_dds_10khz_n_i(1'b1),
        .standby_width_100us_n_i(1'b1),
        .standby_width_500us_n_i(1'b1),
        .standby_width_2000us_n_i(1'b1),
        .auto_enable_i(1'b1),
        .auto_kind_i(auto_kind),
        .probe_width_i(probe_width),
        .dual_offset_7ms_i(dual_offset_7ms),
        .target_shape_i(2'd1),
        .target_amplitude_i(8'hff),
        .target_phase_i(8'd0),
        .target_tuning_word_i(32'd858993),
        .command_toggle_i(command_toggle),
        .standby_width_cycles_o(),
        .standby_width_index_o(),
        .manual_dds_10khz_enable_o(),
        .dac_code_o(dac_code)
    );

    task check_single_width;
        input [1:0] code;
        input integer expected_cycles;
        begin
            auto_kind = 2'd0;
            probe_width = code;
            @(negedge clk);
            command_toggle = ~command_toggle;
            @(posedge clk);
            #1;
            active_count = 0;
            minimum_active_code = 1023;
            maximum_active_code = 0;
            idle_high_count = 0;
            idle_low_count = 0;
            for (index = 0; index < PERIOD_CYCLES; index = index + 1) begin
                if (dut.single_active) begin
                    active_count = active_count + 1;
                    if (dac_code < minimum_active_code)
                        minimum_active_code = dac_code;
                    if (dac_code > maximum_active_code)
                        maximum_active_code = dac_code;
                end else begin
                    if (dac_code == 10'd819)
                        idle_high_count = idle_high_count + 1;
                    else if (dac_code == 10'd205)
                        idle_low_count = idle_low_count + 1;
                    else begin
                        $display("FAIL: width code %0d invalid idle code=%0d",
                                 code, dac_code);
                        $finish;
                    end
                end
                @(posedge clk);
                #1;
            end
            if (active_count !== expected_cycles) begin
                $display("FAIL: width code %0d active=%0d expected=%0d",
                         code, active_count, expected_cycles);
                $finish;
            end
            if (minimum_active_code !== 307 || maximum_active_code !== 717 ||
                idle_high_count == 0 || idle_low_count == 0) begin
                $display("FAIL: width code %0d ramp=%0d..%0d idle=%0d/%0d",
                         code, minimum_active_code, maximum_active_code,
                         idle_high_count, idle_low_count);
                $finish;
            end
        end
    endtask

    task check_dual_offset;
        input offset_7ms;
        input integer expected_offset;
        begin
            auto_kind = 2'd1;
            probe_width = 2'd0;
            dual_offset_7ms = offset_7ms;
            @(negedge clk);
            command_toggle = ~command_toggle;
            @(posedge clk);
            #1;
            active_a_count = 0;
            active_b_count = 0;
            first_a = -1;
            first_b = -1;
            for (index = 0; index < PERIOD_CYCLES; index = index + 1) begin
                if (dut.dual_a_active) begin
                    active_a_count = active_a_count + 1;
                    if (first_a < 0)
                        first_a = index;
                end
                if (dut.dual_b_active) begin
                    active_b_count = active_b_count + 1;
                    if (first_b < 0)
                        first_b = index;
                end
                @(posedge clk);
                #1;
            end
            if (active_a_count !== 5000 || active_b_count !== 5000 ||
                first_b - first_a !== expected_offset) begin
                $display("FAIL: dual %0dms A/B=%0d/%0d offset=%0d expected=%0d",
                         offset_7ms ? 7 : 3, active_a_count, active_b_count,
                         first_b - first_a, expected_offset);
                $finish;
            end
        end
    endtask

    initial begin
        repeat (5) @(posedge clk);
        rst_n = 1'b1;
        repeat (5) @(posedge clk);

        check_single_width(2'd0, 5000);
        check_single_width(2'd1, 25000);
        check_single_width(2'd2, 100000);
        check_single_width(2'd3, 250000);
        check_dual_offset(1'b0, 150000);
        check_dual_offset(1'b1, 350000);

        $display("PASS: 100/500/2000/5000 us widths and 3/7 ms offsets exact");
        $finish;
    end

endmodule
