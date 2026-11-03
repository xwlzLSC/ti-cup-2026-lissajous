`timescale 1ns / 1ps

module tb_task5_standby;

    localparam integer CLOCKS_PER_BIT = 10;
    localparam [31:0] STANDBY_PERIOD = 32'd100000;
    localparam [31:0] WIDTH_100US  = 32'd1000;
    localparam [31:0] WIDTH_500US  = 32'd5000;
    localparam [31:0] WIDTH_2000US = 32'd20000;
    localparam [9:0]  RAMP_LOW_CODE  = 10'd307;
    localparam [9:0]  RAMP_HIGH_CODE = 10'd717;
    localparam [9:0]  IDLE_LOW_CODE  = 10'd205;
    localparam [9:0]  IDLE_HIGH_CODE = 10'd819;

    reg clk = 1'b0;
    reg rst_n = 1'b0;
    reg uart_rx = 1'b1;
    reg [7:0] request_flags = 8'h01;
    reg manual_dds_10khz_n = 1'b1;
    reg standby_width_100us_n = 1'b1;
    reg standby_width_500us_n = 1'b1;
    reg standby_width_2000us_n = 1'b1;
    wire [7:0] raw_uart_data;
    wire raw_uart_valid;
    wire [7:0] legacy_uart_data;
    wire legacy_uart_valid;
    wire [7:0] task5_uart_data;
    wire task5_uart_valid;

    wire        auto_enable;
    wire [1:0]  auto_kind;
    wire [1:0]  probe_width;
    wire        dual_offset_7ms;
    wire [1:0]  target_shape;
    wire [7:0]  target_amplitude;
    wire [7:0]  target_phase;
    wire [31:0] target_tuning_word;
    wire [7:0]  sequence;
    wire        command_toggle;
    wire [31:0] standby_width_cycles;
    wire [1:0]  standby_width_index;
    wire        manual_dds_10khz_enable;
    wire [9:0]  dac_code;
    wire        reply_request;
    wire [7:0]  reply_flags;
    wire [7:0]  reply_sequence;
    wire [7:0]  reply_opcode;
    wire [63:0] reply_payload;
    reg standby_shape_failed;
    reg toggle_before_invalid;
    integer reply_count;
    integer reply_count_before;
    reg [7:0] last_reply_flags;
    reg [7:0] last_reply_sequence;
    reg [7:0] last_reply_opcode;
    reg [63:0] last_reply_payload;
    integer dds_min_code;
    integer dds_max_code;
    integer dds_sample_index;

    always #50 clk = ~clk;

    always @(posedge clk) begin
        if (!rst_n) begin
            reply_count <= 0;
            last_reply_flags <= 8'd0;
            last_reply_sequence <= 8'd0;
            last_reply_opcode <= 8'd0;
            last_reply_payload <= 64'd0;
        end else if (reply_request) begin
            reply_count <= reply_count + 1;
            last_reply_flags <= reply_flags;
            last_reply_sequence <= reply_sequence;
            last_reply_opcode <= reply_opcode;
            last_reply_payload <= reply_payload;
        end
    end

    uart_rx #(
        .CLK_FREQ_HZ (10_000_000),
        .BAUD_RATE   (1_000_000)
    ) u_uart_rx (
        .clk        (clk),
        .rst_n      (rst_n),
        .rx         (uart_rx),
        .data_out   (raw_uart_data),
        .data_valid (raw_uart_valid)
    );

    uart_frame_dispatch #(
        .CLK_FREQ_HZ (10_000_000)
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
        .manual_dds_active_i   (manual_dds_10khz_enable),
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
        .CLK_FREQ_HZ         (10_000_000),
        .KEY_DEBOUNCE_CYCLES (4)
    ) u_wave (
        .clk                      (clk),
        .rst_n                    (rst_n),
        .manual_dds_10khz_n_i     (manual_dds_10khz_n),
        .standby_width_100us_n_i  (standby_width_100us_n),
        .standby_width_500us_n_i  (standby_width_500us_n),
        .standby_width_2000us_n_i (standby_width_2000us_n),
        .auto_enable_i            (auto_enable),
        .auto_kind_i              (auto_kind),
        .probe_width_i            (probe_width),
        .dual_offset_7ms_i        (dual_offset_7ms),
        .target_shape_i           (target_shape),
        .target_amplitude_i       (target_amplitude),
        .target_phase_i           (target_phase),
        .target_tuning_word_i     (target_tuning_word),
        .command_toggle_i         (command_toggle),
        .standby_width_cycles_o   (standby_width_cycles),
        .standby_width_index_o    (standby_width_index),
        .manual_dds_10khz_enable_o(manual_dds_10khz_enable),
        .dac_code_o               (dac_code)
    );

    // The ramp remains inside +/-2 V and inactive samples use +/-3 V.
    always @(posedge clk) begin
        if (!manual_dds_10khz_enable && auto_enable &&
            auto_kind == 2'd3) begin
            if (u_wave.single_active &&
                (dac_code < RAMP_LOW_CODE || dac_code > RAMP_HIGH_CODE)) begin
                if (!standby_shape_failed)
                    $display("FAIL: active ramp escaped 307..717: %0d",
                             dac_code);
                standby_shape_failed <= 1'b1;
            end else if (!u_wave.single_active &&
                         !u_wave.command_changed &&
                         !u_wave.standby_width_changed &&
                         dac_code != IDLE_HIGH_CODE &&
                         dac_code != IDLE_LOW_CODE) begin
                if (!standby_shape_failed)
                    $display("FAIL: invalid +/-3 V idle code: %0d",
                             dac_code);
                standby_shape_failed <= 1'b1;
            end
        end
    end

    task send_uart_byte;
        input [7:0] value;
        integer bit_index;
        begin
            @(negedge clk);
            uart_rx = 1'b0;
            repeat (CLOCKS_PER_BIT) @(negedge clk);
            for (bit_index = 0; bit_index < 8; bit_index = bit_index + 1) begin
                uart_rx = value[bit_index];
                repeat (CLOCKS_PER_BIT) @(negedge clk);
            end
            uart_rx = 1'b1;
            repeat (CLOCKS_PER_BIT) @(negedge clk);
        end
    endtask

    task tap_k4;
        begin
            manual_dds_10khz_n = 1'b0;
            repeat (8) @(posedge clk);
            manual_dds_10khz_n = 1'b1;
            repeat (8) @(posedge clk);
        end
    endtask

    function [15:0] crc16_ccitt_next;
        input [15:0] crc_in;
        input [7:0]  data_in;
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
            send_uart_byte(request_flags); // ACK_REQUEST, optionally RETRY
            crc_value = crc16_ccitt_next(crc_value, request_flags);
            send_uart_byte(seq_value);
            crc_value = crc16_ccitt_next(crc_value, seq_value);
            send_uart_byte(opcode_value);
            crc_value = crc16_ccitt_next(crc_value, opcode_value);
            for (payload_byte = 0; payload_byte < 8;
                 payload_byte = payload_byte + 1) begin
                send_uart_byte(payload_value[payload_byte*8 +: 8]);
                crc_value = crc16_ccitt_next(
                    crc_value, payload_value[payload_byte*8 +: 8]);
            end
            send_uart_byte(crc_value[7:0]);
            send_uart_byte(crc_value[15:8]);
        end
    endtask

    task send_bad_crc_probe;
        reg [15:0] crc_value;
        reg [63:0] payload_value;
        integer payload_byte;
        begin
            payload_value = 64'h0000000000000001;
            crc_value = 16'hffff;
            send_uart_byte(8'hA5);
            crc_value = crc16_ccitt_next(crc_value, 8'hA5);
            send_uart_byte(8'h5A);
            crc_value = crc16_ccitt_next(crc_value, 8'h5A);
            send_uart_byte(8'h51);
            crc_value = crc16_ccitt_next(crc_value, 8'h51);
            send_uart_byte(8'h01);
            crc_value = crc16_ccitt_next(crc_value, 8'h01);
            send_uart_byte(8'h7E);
            crc_value = crc16_ccitt_next(crc_value, 8'h7E);
            send_uart_byte(8'h10);
            crc_value = crc16_ccitt_next(crc_value, 8'h10);
            for (payload_byte = 0; payload_byte < 8;
                 payload_byte = payload_byte + 1) begin
                send_uart_byte(payload_value[payload_byte*8 +: 8]);
                crc_value = crc16_ccitt_next(
                    crc_value, payload_value[payload_byte*8 +: 8]);
            end
            send_uart_byte(crc_value[7:0] ^ 8'h01);
            send_uart_byte(crc_value[15:8]);
        end
    endtask

    task send_standby;
        begin
            send_task5_frame(8'h00, 8'h01, 64'd0);
        end
    endtask

    // Valid CRC and model/amplitude, but TW=0: not a confirmation.
    task send_invalid_target;
        begin
            send_task5_frame(8'h01, 8'h20, 64'h000000000000ff01);
        end
    endtask

    // Model 1, full amplitude, phase 0, legal 10 kHz TW=858993.
    task send_valid_target;
        begin
            send_task5_frame(8'h02, 8'h20, 64'h000d1b710000ff01);
        end
    endtask

    task send_disable;
        begin
            send_task5_frame(8'h03, 8'h00, 64'd0);
        end
    endtask

    task send_probe_5ms;
        begin
            send_task5_frame(8'h04, 8'h10, 64'h0000000000000003);
        end
    endtask

    task tap_k5;
        begin
            standby_width_100us_n = 1'b0;
            repeat (8) @(posedge clk);
            standby_width_100us_n = 1'b1;
            repeat (8) @(posedge clk);
        end
    endtask

    task tap_k6;
        begin
            standby_width_500us_n = 1'b0;
            repeat (8) @(posedge clk);
            standby_width_500us_n = 1'b1;
            repeat (8) @(posedge clk);
        end
    endtask

    task tap_k7;
        begin
            standby_width_2000us_n = 1'b0;
            repeat (8) @(posedge clk);
            standby_width_2000us_n = 1'b1;
            repeat (8) @(posedge clk);
        end
    endtask

    initial begin
        standby_shape_failed = 1'b0;
        toggle_before_invalid = 1'b0;
        dds_min_code = 1023;
        dds_max_code = 0;
        repeat (5) @(posedge clk);
        rst_n = 1'b1;
        repeat (5) @(posedge clk);

        if (auto_enable !== 1'b0) begin
            $display("FAIL: Task5 enabled before STANDBY");
            $finish;
        end

        if (standby_width_index !== 2'd0 ||
            standby_width_cycles !== WIDTH_100US) begin
            $display("FAIL: default fixed duration is not 0.1 ms");
            $finish;
        end

        // K7 selects 2 ms before Task5 and the choice persists into standby.
        tap_k7();
        if (standby_width_index !== 2'd2 ||
            standby_width_cycles !== WIDTH_2000US) begin
            $display("FAIL: K7 did not directly select 2 ms");
            $finish;
        end

        // A valid TARGET cannot take DA1 before STM32 sends ARM, and it must
        // return a protocol-visible NACK rather than failing silently.
        reply_count_before = reply_count;
        send_valid_target();
        repeat (8) @(posedge clk);
        if (auto_enable !== 1'b0 || auto_kind !== 2'd0 ||
            command_toggle !== 1'b0) begin
            $display("FAIL: TARGET was accepted before STANDBY");
            $finish;
        end
        if (reply_count !== reply_count_before + 1 ||
            last_reply_flags !== 8'h40 || last_reply_opcode !== 8'h71 ||
            last_reply_sequence !== 8'h02 ||
            last_reply_payload[23:16] !== 8'd2) begin
            $display("FAIL: unarmed TARGET did not return NACK/BAD_ARGUMENT");
            $finish;
        end

        reply_count_before = reply_count;
        send_standby();
        repeat (8) @(posedge clk);
        if (auto_enable !== 1'b1 || auto_kind !== 2'd3) begin
            $display("FAIL: STANDBY did not select the local ramp");
            $finish;
        end
        if (reply_count !== reply_count_before + 1 ||
            last_reply_flags !== 8'h80 || last_reply_opcode !== 8'h70 ||
            last_reply_sequence !== 8'h00 ||
            last_reply_payload[23:16] !== 8'd0) begin
            $display("FAIL: ARM did not return ACK/OK");
            $finish;
        end
        if (standby_width_cycles !== WIDTH_2000US ||
            standby_width_index !== 2'd2) begin
            $display("FAIL: preselected K7 2 ms duration did not persist");
            $finish;
        end

        // A CRC-corrupted request must not alter the accepted command state.
        reply_count_before = reply_count;
        toggle_before_invalid = command_toggle;
        send_bad_crc_probe();
        repeat (8) @(posedge clk);
        if (command_toggle !== toggle_before_invalid ||
            reply_count !== reply_count_before + 1 ||
            last_reply_flags !== 8'h40 || last_reply_opcode !== 8'h71 ||
            last_reply_sequence !== 8'h7E ||
            last_reply_payload[23:16] !== 8'd2) begin
            $display("FAIL: CRC-corrupted PROBE was not rejected cleanly");
            $finish;
        end

        // Width code 3 is a real 5 ms protocol probe, no longer STANDBY.
        send_probe_5ms();
        repeat (8) @(posedge clk);
        if (auto_kind !== 2'd0 || probe_width !== 2'd3 ||
            u_wave.width_cycles !== 32'd50000) begin
            $display("FAIL: PROBE_SINGLE code 3 is not a 5 ms ramp");
            $finish;
        end
        send_standby();
        repeat (8) @(posedge clk);
        if (auto_kind !== 2'd3) begin
            $display("FAIL: STANDBY did not restore independent kind 3");
            $finish;
        end

        // A remote ARM owns DA1. K4 may still latch locally, but it must not
        // replace the commanded standby ramp while auto_enable is asserted.
        tap_k4();
        if (manual_dds_10khz_enable !== 1'b1) begin
            $display("FAIL: K4 latch did not set for diagnostic coverage");
            $finish;
        end
        if (auto_enable !== 1'b1 || auto_kind !== 2'd3 ||
            u_wave.dds_active !== 1'b0) begin
            $display("FAIL: remote ARM did not preempt K4 DDS");
            $finish;
        end
        tap_k5();
        if (manual_dds_10khz_enable !== 1'b0 ||
            standby_width_cycles !== WIDTH_100US ||
            standby_width_index !== 2'd0) begin
            $display("FAIL: K5 did not return local DDS to 0.1 ms ramp");
            $finish;
        end

        // The selected 2 ms pulse is a complete -2 V to +2 V ramp.
        tap_k7();
        wait (u_wave.period_counter == WIDTH_2000US - 1);
        #1;
        if (dac_code < 10'd713 || dac_code > RAMP_HIGH_CODE) begin
            $display("FAIL: 2 ms ramp did not reach +2 V: %0d", dac_code);
            $finish;
        end
        @(posedge clk);
        #1;
        if (dac_code !== IDLE_HIGH_CODE) begin
            $display("FAIL: idle did not start at +3 V: %0d", dac_code);
            $finish;
        end
        wait (u_wave.period_counter == 32'd59999);
        #1;
        if (dac_code !== IDLE_HIGH_CODE) begin
            $display("FAIL: +3 V idle half ended early");
            $finish;
        end
        wait (u_wave.period_counter == 32'd60000);
        #1;
        if (dac_code !== IDLE_LOW_CODE) begin
            $display("FAIL: second idle half is not -3 V: %0d", dac_code);
            $finish;
        end

        tap_k5();
        if (standby_width_cycles !== WIDTH_100US ||
            standby_width_index !== 2'd0) begin
            $display("FAIL: K5 did not directly select 0.1 ms");
            $finish;
        end
        wait (u_wave.period_counter == WIDTH_100US - 1);
        #1;
        if (dac_code < 10'd713 || dac_code > RAMP_HIGH_CODE) begin
            $display("FAIL: 0.1 ms ramp did not reach +2 V: %0d", dac_code);
            $finish;
        end
        @(posedge clk);
        #1;
        if (dac_code !== IDLE_HIGH_CODE) begin
            $display("FAIL: 0.1 ms ramp did not enter +3 V idle");
            $finish;
        end
        tap_k6();
        if (standby_width_cycles !== WIDTH_500US ||
            standby_width_index !== 2'd1) begin
            $display("FAIL: K6 did not directly select 0.5 ms");
            $finish;
        end
        wait (u_wave.period_counter == WIDTH_500US - 1);
        #1;
        if (dac_code < 10'd713 || dac_code > RAMP_HIGH_CODE) begin
            $display("FAIL: 0.5 ms ramp did not reach +2 V: %0d", dac_code);
            $finish;
        end
        @(posedge clk);
        #1;
        if (dac_code !== IDLE_HIGH_CODE) begin
            $display("FAIL: 0.5 ms ramp did not enter +3 V idle");
            $finish;
        end
        tap_k7();
        if (standby_width_cycles !== WIDTH_2000US ||
            standby_width_index !== 2'd2) begin
            $display("FAIL: K7 did not directly select 2 ms");
            $finish;
        end

        // A malformed confirmation leaves the ramp active.
        toggle_before_invalid = command_toggle;
        send_invalid_target();
        repeat (8) @(posedge clk);
        if (auto_kind !== 2'd3 || command_toggle !== toggle_before_invalid) begin
            $display("FAIL: zero-TW TARGET incorrectly started DDS");
            $finish;
        end

        send_valid_target();
        repeat (8) @(posedge clk);
        if (auto_enable !== 1'b1 || auto_kind !== 2'd2 ||
            target_shape !== 2'd1 || target_amplitude !== 8'hff ||
            target_tuning_word !== 32'd858993) begin
            $display("FAIL: valid model confirmation did not start DDS");
            $finish;
        end

        toggle_before_invalid = command_toggle;
        request_flags = 8'h03; // ACK_REQUEST | RETRY, same SEQ and payload
        reply_count_before = reply_count;
        send_valid_target();
        request_flags = 8'h01;
        repeat (8) @(posedge clk);
        if (command_toggle !== toggle_before_invalid ||
            reply_count !== reply_count_before + 1 ||
            last_reply_opcode !== 8'h70 ||
            last_reply_payload[23:16] !== 8'd1) begin
            $display("FAIL: duplicate TARGET was not idempotent");
            $finish;
        end

        if (standby_width_cycles !== WIDTH_2000US ||
            standby_width_index !== 2'd2) begin
            $display("FAIL: DDS did not preserve the selected 2 ms duration");
            $finish;
        end
        tap_k5();
        if (standby_width_cycles !== WIDTH_100US ||
            standby_width_index !== 2'd0) begin
            $display("FAIL: K5 did not select 0.1 ms during DDS");
            $finish;
        end

        send_standby();
        repeat (8) @(posedge clk);
        if (auto_kind !== 2'd3 || standby_width_cycles !== WIDTH_100US ||
            standby_width_index !== 2'd0) begin
            $display("FAIL: K5 0.1 ms duration did not persist into STANDBY");
            $finish;
        end

        send_disable();
        repeat (8) @(posedge clk);
        if (auto_enable !== 1'b0) begin
            $display("FAIL: DISABLE did not restore Tasks1-4 path");
            $finish;
        end
        if (standby_shape_failed) begin
            $display("FAIL: ramp or +/-3 V idle levels were invalid");
            $finish;
        end

        $display("PASS: CRC Task5 ARM/probe/TARGET, K4 preemption, durations, +/-3 V idle and gating verified");
        $finish;
    end

endmodule
