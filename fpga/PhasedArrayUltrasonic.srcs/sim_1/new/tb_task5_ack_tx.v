`timescale 1ns / 1ps

module tb_task5_ack_tx;

    reg clk = 1'b0;
    reg rst_n = 1'b0;
    reg reply_valid = 1'b0;
    reg [7:0] reply_flags = 8'h80;
    reg [7:0] reply_sequence = 8'h2A;
    reg [7:0] reply_opcode = 8'h70;
    reg [63:0] reply_payload = 64'h0000000000032002;
    wire uart_tx;
    wire frame_done;
    wire frame_busy;
    wire debug_byte_valid;
    wire [7:0] debug_byte;
    wire [7:0] debug_byte_index;
    integer count;
    integer failures;
    reg [15:0] expected_crc;

    always #50 clk = ~clk;

    wave_uart_frame_tx #(
        .CLK_FREQ_HZ (10_000_000),
        .BAUD_RATE   (1_000_000)
    ) dut (
        .clk                     (clk),
        .rst_n                   (rst_n),
        .frame_valid             (1'b0),
        .frame_frequency_hz      (32'd0),
        .frame_sample_div        (32'd0),
        .frame_period_cycles     (32'd0),
        .frame_flags             (8'd0),
        .frame_phase_delta_ticks (32'sd0),
        .frame_applied_delay_ticks(32'd0),
        .frame_samples           (1816'd0),
        .task5_reply_valid       (reply_valid),
        .task5_reply_flags       (reply_flags),
        .task5_reply_sequence    (reply_sequence),
        .task5_reply_opcode      (reply_opcode),
        .task5_reply_payload     (reply_payload),
        .uart_tx_o               (uart_tx),
        .frame_done              (frame_done),
        .frame_busy              (frame_busy),
        .debug_byte_valid        (debug_byte_valid),
        .debug_byte              (debug_byte),
        .debug_byte_index        (debug_byte_index)
    );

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

    function [7:0] expected_byte;
        input [7:0] index;
        begin
            case (index)
                8'd0: expected_byte = 8'hA5;
                8'd1: expected_byte = 8'h5A;
                8'd2: expected_byte = 8'h51;
                8'd3: expected_byte = reply_flags;
                8'd4: expected_byte = reply_sequence;
                8'd5: expected_byte = reply_opcode;
                8'd6: expected_byte = reply_payload[7:0];
                8'd7: expected_byte = reply_payload[15:8];
                8'd8: expected_byte = reply_payload[23:16];
                8'd9: expected_byte = reply_payload[31:24];
                8'd10: expected_byte = reply_payload[39:32];
                8'd11: expected_byte = reply_payload[47:40];
                8'd12: expected_byte = reply_payload[55:48];
                8'd13: expected_byte = reply_payload[63:56];
                8'd14: expected_byte = expected_crc[7:0];
                8'd15: expected_byte = expected_crc[15:8];
                default: expected_byte = 8'd0;
            endcase
        end
    endfunction

    always @(posedge clk) begin
        if (!rst_n) begin
            count <= 0;
            failures <= 0;
            expected_crc <= 16'hffff;
        end else if (debug_byte_valid) begin
            if (debug_byte_index !== count[7:0] ||
                debug_byte !== expected_byte(count[7:0])) begin
                $display("FAIL: reply byte %0d=%02x expected %02x",
                         debug_byte_index, debug_byte,
                         expected_byte(count[7:0]));
                failures <= failures + 1;
            end
            if (count < 14)
                expected_crc <= crc16_ccitt_next(expected_crc, debug_byte);
            count <= count + 1;
        end
    end

    initial begin
        repeat (5) @(posedge clk);
        rst_n = 1'b1;
        @(posedge clk);
        reply_valid = 1'b1;
        @(posedge clk);
        reply_valid = 1'b0;
        wait (count == 16);
        wait (frame_busy == 1'b0);
        repeat (2) @(posedge clk);
        if (failures != 0 || frame_done !== 1'b0 || frame_busy !== 1'b0) begin
            $display("FAIL: Task5 ACK/NACK serializer check failed");
            $finish;
        end
        $display("PASS: Task5 16-byte CRC ACK frame serialized without telemetry collision");
        $finish;
    end

    initial begin
        repeat (5000) @(posedge clk);
        $display("FAIL: ACK serializer simulation timeout");
        $finish;
    end

endmodule
