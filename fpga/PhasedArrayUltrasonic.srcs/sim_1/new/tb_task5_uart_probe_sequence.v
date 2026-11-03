`timescale 1ns / 1ps

module tb_task5_uart_probe_sequence;

    localparam integer CLK_FREQ_HZ   = 50_000_000;
    localparam integer BAUD_RATE     = 115200;
    localparam integer CLOCKS_PER_BIT = CLK_FREQ_HZ / BAUD_RATE;

    reg clk = 1'b0;
    reg rst_n = 1'b0;
    reg uart_serial = 1'b1;

    wire [7:0] raw_uart_data;
    wire raw_uart_valid;
    wire [7:0] legacy_uart_data;
    wire legacy_uart_valid;
    wire [7:0] task5_uart_data;
    wire task5_uart_valid;
    wire auto_enable;
    wire [1:0] auto_kind;
    wire [1:0] probe_width;
    wire dual_offset_7ms;
    wire [1:0] target_shape;
    wire [7:0] target_amplitude;
    wire [7:0] target_phase;
    wire [31:0] target_tuning_word;
    wire [7:0] sequence;
    wire command_toggle;
    wire reply_request;
    wire [7:0] reply_flags;
    wire [7:0] reply_sequence;
    wire [7:0] reply_opcode;
    wire [63:0] reply_payload;
    wire [9:0] dac_code;

    integer active_cycles;
    integer index;
    reg toggle_before;

    always #10 clk = ~clk;

    uart_rx #(
        .CLK_FREQ_HZ (CLK_FREQ_HZ),
        .BAUD_RATE   (BAUD_RATE)
    ) u_uart_rx (
        .clk        (clk),
        .rst_n      (rst_n),
        .rx         (uart_serial),
        .data_out   (raw_uart_data),
        .data_valid (raw_uart_valid)
    );

    uart_frame_dispatch #(
        .CLK_FREQ_HZ (CLK_FREQ_HZ)
    ) u_dispatch (
        .clk            (clk),
        .rst_n          (rst_n),
        .rx_data_i      (raw_uart_data),
        .rx_valid_i     (raw_uart_valid),
        .legacy_data_o  (legacy_uart_data),
        .legacy_valid_o (legacy_uart_valid),
        .task5_data_o   (task5_uart_data),
        .task5_valid_o  (task5_uart_valid)
    );

    lissajous_auto_uart_cmd u_command (
        .clk                   (clk),
        .rst_n                 (rst_n),
        .rx_data_i             (task5_uart_data),
        .rx_valid_i            (task5_uart_valid),
        .manual_dds_active_i   (1'b0),
        .auto_enable_o         (auto_enable),
        .auto_kind_o           (auto_kind),
        .probe_width_o         (probe_width),
        .dual_offset_7ms_o     (dual_offset_7ms),
        .target_shape_o        (target_shape),
        .target_amplitude_o    (target_amplitude),
        .target_phase_o        (target_phase),
        .target_tuning_word_o  (target_tuning_word),
        .sequence_o            (sequence),
        .command_toggle_o      (command_toggle),
        .reply_request_o       (reply_request),
        .reply_flags_o         (reply_flags),
        .reply_sequence_o      (reply_sequence),
        .reply_opcode_o        (reply_opcode),
        .reply_payload_o       (reply_payload)
    );

    lissajous_auto_wave #(
        .CLK_FREQ_HZ (CLK_FREQ_HZ)
    ) u_wave (
        .clk                       (clk),
        .rst_n                     (rst_n),
        .manual_dds_10khz_n_i      (1'b1),
        .standby_width_100us_n_i   (1'b1),
        .standby_width_500us_n_i   (1'b1),
        .standby_width_2000us_n_i  (1'b1),
        .auto_enable_i             (auto_enable),
        .auto_kind_i               (auto_kind),
        .probe_width_i             (probe_width),
        .dual_offset_7ms_i         (dual_offset_7ms),
        .target_shape_i            (target_shape),
        .target_amplitude_i        (target_amplitude),
        .target_phase_i            (target_phase),
        .target_tuning_word_i      (target_tuning_word),
        .command_toggle_i          (command_toggle),
        .standby_width_cycles_o    (),
        .standby_width_index_o     (),
        .manual_dds_10khz_enable_o (),
        .dac_code_o                (dac_code)
    );

    task send_uart_byte;
        input [7:0] value;
        integer bit_index;
        begin
            @(negedge clk);
            uart_serial = 1'b0;
            repeat (CLOCKS_PER_BIT) @(negedge clk);
            for (bit_index = 0; bit_index < 8; bit_index = bit_index + 1) begin
                uart_serial = value[bit_index];
                repeat (CLOCKS_PER_BIT) @(negedge clk);
            end
            uart_serial = 1'b1;
            repeat (CLOCKS_PER_BIT) @(negedge clk);
        end
    endtask

    function [15:0] crc16_ccitt_next;
        input [15:0] crc_in;
        input [7:0] data_in;
        integer bit_number;
        reg [15:0] crc_work;
        begin
            crc_work = crc_in ^ {data_in, 8'h00};
            for (bit_number = 0; bit_number < 8;
                 bit_number = bit_number + 1) begin
                if (crc_work[15])
                    crc_work = (crc_work << 1) ^ 16'h1021;
                else
                    crc_work = crc_work << 1;
            end
            crc16_ccitt_next = crc_work;
        end
    endfunction

    task send_task5_frame;
        input [7:0] seq_value;
        input [7:0] opcode_value;
        input [63:0] payload_value;
        reg [15:0] crc_value;
        integer payload_byte;
        begin
            crc_value = 16'hffff;
            send_uart_byte(8'hA5);
            crc_value = crc16_ccitt_next(crc_value, 8'hA5);
            send_uart_byte(8'h5A);
            crc_value = crc16_ccitt_next(crc_value, 8'h5A);
            send_uart_byte(8'h51);
            crc_value = crc16_ccitt_next(crc_value, 8'h51);
            send_uart_byte(8'h01);
            crc_value = crc16_ccitt_next(crc_value, 8'h01);
            send_uart_byte(seq_value);
            crc_value = crc16_ccitt_next(crc_value, seq_value);
            send_uart_byte(opcode_value);
            crc_value = crc16_ccitt_next(crc_value, opcode_value);
            for (index = 0; index < 8; index = index + 1) begin
                send_uart_byte(payload_value[index*8 +: 8]);
                crc_value = crc16_ccitt_next(
                    crc_value, payload_value[index*8 +: 8]);
            end
            send_uart_byte(crc_value[7:0]);
            send_uart_byte(crc_value[15:8]);
        end
    endtask

    task send_probe_and_check;
        input [7:0] seq_value;
        input [1:0] width_code;
        input integer expected_cycles;
        begin
            toggle_before = command_toggle;
            fork
                send_task5_frame(seq_value, 8'h10,
                                 {62'd0, width_code});
                begin
                    wait (command_toggle != toggle_before);
                    if (probe_width !== width_code || auto_kind !== 2'd0 ||
                        auto_enable !== 1'b1) begin
                        $display("FAIL: SEQ=%02x accepted state kind=%0d width=%0d enable=%0d",
                                 seq_value, auto_kind, probe_width, auto_enable);
                        $finish;
                    end

                    // The wave generator observes the new toggle on the next
                    // clock and starts the new width at period_counter zero.
                    @(posedge clk);
                    #1;
                    active_cycles = 0;
                    while (u_wave.single_active) begin
                        if (dac_code < 10'd307 || dac_code > 10'd717) begin
                            $display("FAIL: SEQ=%02x active DAC code=%0d",
                                     seq_value, dac_code);
                            $finish;
                        end
                        active_cycles = active_cycles + 1;
                        @(posedge clk);
                        #1;
                    end
                    if (active_cycles !== expected_cycles) begin
                        $display("FAIL: SEQ=%02x W%0d active=%0d expected=%0d",
                                 seq_value, width_code, active_cycles,
                                 expected_cycles);
                        $finish;
                    end
                    if (dac_code !== 10'd819) begin
                        $display("FAIL: SEQ=%02x W%0d did not enter +3 V idle, DAC=%0d",
                                 seq_value, width_code, dac_code);
                        $finish;
                    end
                    $display("PASS: SEQ=%02x PROBE_SINGLE W%0d applied immediately, active=%0d clocks",
                             seq_value, width_code, active_cycles);
                end
            join
        end
    endtask

    initial begin
        repeat (16) @(posedge clk);
        rst_n = 1'b1;
        repeat (8) @(posedge clk);

        send_task5_frame(8'h20, 8'h01, 64'd0);
        repeat (8) @(posedge clk);
        if (!auto_enable || auto_kind !== 2'd3 || probe_width !== 2'd0) begin
            $display("FAIL: ARM/default W0 state invalid");
            $finish;
        end

        send_probe_and_check(8'h21, 2'd0, 5000);
        send_probe_and_check(8'h22, 2'd1, 25000);
        send_probe_and_check(8'h23, 2'd2, 100000);

        $display("PASS: full UART W0->W1->W2 sequence has no one-step lag");
        $finish;
    end

    initial begin
        repeat (2_000_000) @(posedge clk);
        $display("FAIL: UART probe-sequence simulation timeout");
        $finish;
    end

endmodule
