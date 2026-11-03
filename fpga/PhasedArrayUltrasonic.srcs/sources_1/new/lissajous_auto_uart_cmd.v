`timescale 1ns / 1ps

// Task5 control protocol, carried by uart_frame_dispatch:
// A5 5A 51 FLAGS SEQ OPCODE P0..P7 CRC16_LO CRC16_HI
// CRC-16/CCITT-FALSE, init=FFFF, covers bytes 0..13.
module lissajous_auto_uart_cmd (
    input  wire        clk,
    input  wire        rst_n,
    input  wire [7:0]  rx_data_i,
    input  wire        rx_valid_i,
    input  wire        manual_dds_active_i,
    output reg         auto_enable_o,
    output reg  [1:0]  auto_kind_o,
    output reg  [1:0]  probe_width_o,
    output reg         dual_offset_7ms_o,
    output reg  [1:0]  target_shape_o,
    output reg  [7:0]  target_amplitude_o,
    output reg  [7:0]  target_phase_o,
    output reg  [31:0] target_tuning_word_o,
    output reg  [7:0]  sequence_o,
    output reg         command_toggle_o,
    output reg         reply_request_o,
    output reg  [7:0]  reply_flags_o,
    output reg  [7:0]  reply_sequence_o,
    output reg  [7:0]  reply_opcode_o,
    output reg  [63:0] reply_payload_o
);

    localparam [7:0] SYNC0   = 8'hA5;
    localparam [7:0] SYNC1   = 8'h5A;
    localparam [7:0] VERSION = 8'h51;

    localparam [7:0] FLAG_ACK_REQUEST = 8'h01;
    localparam [7:0] FLAG_RETRY       = 8'h02;
    localparam [7:0] FLAG_ACK         = 8'h80;
    localparam [7:0] FLAG_NACK        = 8'h40;

    localparam [7:0] CMD_STOP         = 8'h00;
    localparam [7:0] CMD_ARM          = 8'h01;
    localparam [7:0] CMD_PROBE_SINGLE = 8'h10;
    localparam [7:0] CMD_PROBE_DUAL   = 8'h11;
    localparam [7:0] CMD_TARGET       = 8'h20;
    localparam [7:0] CMD_ACK          = 8'h70;
    localparam [7:0] CMD_NACK         = 8'h71;

    localparam [7:0] RESULT_OK           = 8'd0;
    localparam [7:0] RESULT_DUPLICATE    = 8'd1;
    // P2 is shared with the STM32 protocol document. The detailed source of
    // a bad argument is intentionally kept internal to avoid version skew.
    localparam [7:0] RESULT_BAD_ARGUMENT = 8'd2;
    localparam [7:0] RESULT_UNSUPPORTED  = 8'd3;
    localparam [7:0] RESULT_BUSY         = 8'd4;

    localparam [1:0] KIND_SINGLE  = 2'd0;
    localparam [1:0] KIND_DUAL    = 2'd1;
    localparam [1:0] KIND_TARGET  = 2'd2;
    localparam [1:0] KIND_STANDBY = 2'd3;

    localparam [31:0] TARGET_TW_MIN = 32'd85899;
    localparam [31:0] TARGET_TW_MAX = 32'd8589935;

    localparam [3:0] S_SYNC0   = 4'd0;
    localparam [3:0] S_SYNC1   = 4'd1;
    localparam [3:0] S_VERSION = 4'd2;
    localparam [3:0] S_FLAGS   = 4'd3;
    localparam [3:0] S_SEQ     = 4'd4;
    localparam [3:0] S_COMMAND = 4'd5;
    localparam [3:0] S_PAYLOAD = 4'd6;
    localparam [3:0] S_CRC_LO  = 4'd7;
    localparam [3:0] S_CRC_HI  = 4'd8;

    reg [3:0]  state;
    reg [15:0] crc_reg;
    reg [7:0]  next_flags;
    reg [7:0]  next_sequence;
    reg [7:0]  next_command;
    reg [63:0] payload_shift;
    reg [2:0]  payload_index;
    reg [7:0]  received_crc_lo;
    reg        task5_armed;
    reg        last_frame_valid;
    reg [7:0]  last_sequence;
    reg [7:0]  last_command;
    reg [63:0] last_payload;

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

    function [63:0] make_reply_payload;
        input [7:0] req_sequence;
        input [7:0] req_opcode;
        input [7:0] result;
        input [1:0] active_mode;
        input [1:0] active_width;
        input       manual_dds;
        begin
            // P0=req SEQ, P1=req OPCODE, P2=result, P3=mode,
            // P4=width, P5=manual-DDS diagnostic, P6/P7=0.
            make_reply_payload = {
                8'd0, 8'd0, {7'd0, manual_dds},
                {6'd0, active_width}, {6'd0, active_mode},
                result, req_opcode, req_sequence
            };
        end
    endfunction

    wire target_payload_valid =
        payload_shift[7:0] >= 8'd1 && payload_shift[7:0] <= 8'd3 &&
        payload_shift[15:8] != 8'd0 && payload_shift[31:24] == 8'd0 &&
        payload_shift[63:32] >= TARGET_TW_MIN &&
        payload_shift[63:32] <= TARGET_TW_MAX;
    wire probe_single_payload_valid =
        payload_shift[7:0] <= 8'd3 && payload_shift[63:8] == 56'd0;
    wire probe_dual_payload_valid =
        payload_shift[7:0] <= 8'd3 && payload_shift[15:8] <= 8'd1 &&
        payload_shift[63:16] == 48'd0;
    wire simple_payload_valid = payload_shift == 64'd0;
    wire known_command =
        next_command == CMD_STOP || next_command == CMD_ARM ||
        next_command == CMD_PROBE_SINGLE || next_command == CMD_PROBE_DUAL ||
        next_command == CMD_TARGET;
    wire command_requires_arm =
        next_command == CMD_PROBE_SINGLE || next_command == CMD_PROBE_DUAL ||
        next_command == CMD_TARGET;
    wire command_payload_valid =
        ((next_command == CMD_STOP || next_command == CMD_ARM) &&
         simple_payload_valid) ||
        (next_command == CMD_PROBE_SINGLE && probe_single_payload_valid) ||
        (next_command == CMD_PROBE_DUAL && probe_dual_payload_valid) ||
        (next_command == CMD_TARGET && target_payload_valid);
    wire request_flags_valid =
        next_flags[0] && next_flags[7:2] == 6'd0;
    // Only an explicit retry may be treated as a duplicate.  STM32 or the
    // Pi may restart while the FPGA stays configured, and 8-bit sequence
    // numbers also wrap during repeated testing; a fresh frame that happens
    // to reuse the previous SEQ must still be accepted.
    wire retry_request = (next_flags & FLAG_RETRY) != 8'd0;
    wire duplicate_frame = retry_request && last_frame_valid &&
        next_sequence == last_sequence && next_command == last_command &&
        payload_shift == last_payload;
    wire sequence_conflict = retry_request && last_frame_valid &&
        next_sequence == last_sequence && !duplicate_frame;
    wire [1:0] accepted_mode =
        (next_command == CMD_ARM)          ? KIND_STANDBY :
        (next_command == CMD_PROBE_SINGLE) ? KIND_SINGLE  :
        (next_command == CMD_PROBE_DUAL)   ? KIND_DUAL    :
        (next_command == CMD_TARGET)       ? KIND_TARGET  : KIND_SINGLE;
    wire [1:0] accepted_width =
        (next_command == CMD_PROBE_SINGLE || next_command == CMD_PROBE_DUAL) ?
        payload_shift[1:0] : probe_width_o;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state                <= S_SYNC0;
            crc_reg              <= 16'hffff;
            next_flags           <= 8'd0;
            next_sequence        <= 8'd0;
            next_command         <= CMD_STOP;
            payload_shift        <= 64'd0;
            payload_index        <= 3'd0;
            received_crc_lo      <= 8'd0;
            task5_armed          <= 1'b0;
            last_frame_valid     <= 1'b0;
            last_sequence        <= 8'd0;
            last_command         <= CMD_STOP;
            last_payload         <= 64'd0;
            auto_enable_o        <= 1'b0;
            auto_kind_o          <= KIND_SINGLE;
            probe_width_o        <= 2'd0;
            dual_offset_7ms_o    <= 1'b0;
            target_shape_o       <= 2'd1;
            target_amplitude_o   <= 8'hff;
            target_phase_o       <= 8'd0;
            target_tuning_word_o <= 32'd8589935;
            sequence_o           <= 8'd0;
            command_toggle_o     <= 1'b0;
            reply_request_o      <= 1'b0;
            reply_flags_o        <= 8'd0;
            reply_sequence_o     <= 8'd0;
            reply_opcode_o       <= 8'd0;
            reply_payload_o      <= 64'd0;
        end else begin
            reply_request_o <= 1'b0;

            if (rx_valid_i) begin
                case (state)
                    S_SYNC0: begin
                        if (rx_data_i == SYNC0) begin
                            crc_reg <= crc16_ccitt_next(16'hffff, SYNC0);
                            state <= S_SYNC1;
                        end
                    end

                    S_SYNC1: begin
                        if (rx_data_i == SYNC1) begin
                            crc_reg <= crc16_ccitt_next(crc_reg, SYNC1);
                            state <= S_VERSION;
                        end else if (rx_data_i == SYNC0) begin
                            crc_reg <= crc16_ccitt_next(16'hffff, SYNC0);
                        end else begin
                            state <= S_SYNC0;
                        end
                    end

                    S_VERSION: begin
                        if (rx_data_i == VERSION) begin
                            crc_reg <= crc16_ccitt_next(crc_reg, rx_data_i);
                            state <= S_FLAGS;
                        end else begin
                            state <= S_SYNC0;
                        end
                    end

                    S_FLAGS: begin
                        next_flags <= rx_data_i;
                        crc_reg <= crc16_ccitt_next(crc_reg, rx_data_i);
                        state <= S_SEQ;
                    end

                    S_SEQ: begin
                        next_sequence <= rx_data_i;
                        crc_reg <= crc16_ccitt_next(crc_reg, rx_data_i);
                        state <= S_COMMAND;
                    end

                    S_COMMAND: begin
                        next_command <= rx_data_i;
                        crc_reg <= crc16_ccitt_next(crc_reg, rx_data_i);
                        payload_shift <= 64'd0;
                        payload_index <= 3'd0;
                        state <= S_PAYLOAD;
                    end

                    S_PAYLOAD: begin
                        payload_shift <= {rx_data_i, payload_shift[63:8]};
                        crc_reg <= crc16_ccitt_next(crc_reg, rx_data_i);
                        if (payload_index == 3'd7)
                            state <= S_CRC_LO;
                        else
                            payload_index <= payload_index + 1'b1;
                    end

                    S_CRC_LO: begin
                        received_crc_lo <= rx_data_i;
                        state <= S_CRC_HI;
                    end

                    S_CRC_HI: begin
                        reply_request_o <= 1'b1;
                        reply_sequence_o <= next_sequence;

                        if ({rx_data_i, received_crc_lo} != crc_reg) begin
                            reply_flags_o <= FLAG_NACK;
                            reply_opcode_o <= CMD_NACK;
                            reply_payload_o <= make_reply_payload(
                                next_sequence, next_command, RESULT_BAD_ARGUMENT,
                                auto_kind_o, probe_width_o,
                                manual_dds_active_i);
                        end else if (!request_flags_valid) begin
                            reply_flags_o <= FLAG_NACK;
                            reply_opcode_o <= CMD_NACK;
                            reply_payload_o <= make_reply_payload(
                                next_sequence, next_command, RESULT_BAD_ARGUMENT,
                                auto_kind_o, probe_width_o,
                                manual_dds_active_i);
                        end else if (!known_command) begin
                            reply_flags_o <= FLAG_NACK;
                            reply_opcode_o <= CMD_NACK;
                            reply_payload_o <= make_reply_payload(
                                next_sequence, next_command, RESULT_UNSUPPORTED,
                                auto_kind_o, probe_width_o,
                                manual_dds_active_i);
                        end else if (command_requires_arm && !task5_armed) begin
                            reply_flags_o <= FLAG_NACK;
                            reply_opcode_o <= CMD_NACK;
                            reply_payload_o <= make_reply_payload(
                                next_sequence, next_command, RESULT_BAD_ARGUMENT,
                                auto_kind_o, probe_width_o,
                                manual_dds_active_i);
                        end else if (!command_payload_valid) begin
                            reply_flags_o <= FLAG_NACK;
                            reply_opcode_o <= CMD_NACK;
                            reply_payload_o <= make_reply_payload(
                                next_sequence, next_command, RESULT_BAD_ARGUMENT,
                                auto_kind_o, probe_width_o,
                                manual_dds_active_i);
                        end else if (sequence_conflict) begin
                            reply_flags_o <= FLAG_NACK;
                            reply_opcode_o <= CMD_NACK;
                            reply_payload_o <= make_reply_payload(
                                next_sequence, next_command,
                                RESULT_BUSY, auto_kind_o,
                                probe_width_o, manual_dds_active_i);
                        end else if (duplicate_frame) begin
                            // A retry is acknowledged again but never changes
                            // the waveform or command-toggle state.
                            reply_flags_o <= FLAG_ACK;
                            reply_opcode_o <= CMD_ACK;
                            reply_payload_o <= make_reply_payload(
                                next_sequence, next_command,
                                RESULT_DUPLICATE, auto_kind_o,
                                probe_width_o, manual_dds_active_i);
                        end else begin
                            case (next_command)
                                CMD_STOP: begin
                                    auto_enable_o <= 1'b0;
                                    task5_armed <= 1'b0;
                                end

                                CMD_ARM: begin
                                    auto_enable_o <= 1'b1;
                                    auto_kind_o <= KIND_STANDBY;
                                    task5_armed <= 1'b1;
                                end

                                CMD_PROBE_SINGLE: begin
                                    auto_enable_o <= 1'b1;
                                    auto_kind_o <= KIND_SINGLE;
                                    probe_width_o <= payload_shift[1:0];
                                end

                                CMD_PROBE_DUAL: begin
                                    auto_enable_o <= 1'b1;
                                    auto_kind_o <= KIND_DUAL;
                                    probe_width_o <= payload_shift[1:0];
                                    dual_offset_7ms_o <= payload_shift[8];
                                end

                                CMD_TARGET: begin
                                    auto_enable_o <= 1'b1;
                                    auto_kind_o <= KIND_TARGET;
                                    target_shape_o <= payload_shift[1:0];
                                    target_amplitude_o <= payload_shift[15:8];
                                    target_phase_o <= payload_shift[23:16];
                                    target_tuning_word_o <= payload_shift[63:32];
                                end

                                default: begin
                                    auto_enable_o <= auto_enable_o;
                                end
                            endcase

                            sequence_o <= next_sequence;
                            command_toggle_o <= ~command_toggle_o;
                            last_frame_valid <= 1'b1;
                            last_sequence <= next_sequence;
                            last_command <= next_command;
                            last_payload <= payload_shift;
                            reply_flags_o <= FLAG_ACK;
                            reply_opcode_o <= CMD_ACK;
                            reply_payload_o <= make_reply_payload(
                                next_sequence, next_command, RESULT_OK,
                                accepted_mode, accepted_width, 1'b0);
                        end
                        state <= S_SYNC0;
                    end

                    default: state <= S_SYNC0;
                endcase
            end
        end
    end

endmodule

// The physical UART is decoded exactly once in top.v. This dispatcher owns
// the byte stream while it is inside a recognized frame, preventing Task5
// payload bytes from accidentally forming the legacy 55 AA control header.
module uart_frame_dispatch #(
    parameter integer CLK_FREQ_HZ = 50_000_000,
    parameter integer FRAME_TIMEOUT_CYCLES = CLK_FREQ_HZ / 1000
) (
    input  wire       clk,
    input  wire       rst_n,
    input  wire [7:0] rx_data_i,
    input  wire       rx_valid_i,
    output reg  [7:0] legacy_data_o,
    output reg        legacy_valid_o,
    output reg  [7:0] task5_data_o,
    output reg        task5_valid_o
);

    localparam [7:0] LEGACY_SYNC0 = 8'h55;
    localparam [7:0] LEGACY_SYNC1 = 8'hAA;
    localparam [7:0] TASK5_SYNC0  = 8'hA5;
    localparam [7:0] TASK5_SYNC1  = 8'h5A;
    localparam [2:0] S_IDLE        = 3'd0;
    localparam [2:0] S_LEGACY_SYNC = 3'd1;
    localparam [2:0] S_LEGACY_DATA = 3'd2;
    localparam [2:0] S_TASK5_SYNC  = 3'd3;
    localparam [2:0] S_TASK5_DATA  = 3'd4;

    reg [2:0] state;
    reg [2:0] legacy_remaining;
    reg [4:0] task5_remaining;
    reg [31:0] timeout_counter;
    reg legacy_second_pending;
    reg task5_second_pending;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state <= S_IDLE;
            legacy_remaining <= 3'd0;
            task5_remaining <= 5'd0;
            timeout_counter <= 32'd0;
            legacy_second_pending <= 1'b0;
            task5_second_pending <= 1'b0;
            legacy_data_o <= 8'd0;
            legacy_valid_o <= 1'b0;
            task5_data_o <= 8'd0;
            task5_valid_o <= 1'b0;
        end else begin
            legacy_valid_o <= 1'b0;
            task5_valid_o <= 1'b0;

            if (legacy_second_pending) begin
                legacy_data_o <= LEGACY_SYNC1;
                legacy_valid_o <= 1'b1;
                legacy_second_pending <= 1'b0;
            end
            if (task5_second_pending) begin
                task5_data_o <= TASK5_SYNC1;
                task5_valid_o <= 1'b1;
                task5_second_pending <= 1'b0;
            end

            if (state == S_IDLE || rx_valid_i) begin
                timeout_counter <= 32'd0;
            end else if (timeout_counter >= FRAME_TIMEOUT_CYCLES - 1) begin
                state <= S_IDLE;
                timeout_counter <= 32'd0;
                legacy_second_pending <= 1'b0;
                task5_second_pending <= 1'b0;
            end else begin
                timeout_counter <= timeout_counter + 1'b1;
            end

            if (rx_valid_i) begin
                case (state)
                    S_IDLE: begin
                        if (rx_data_i == LEGACY_SYNC0)
                            state <= S_LEGACY_SYNC;
                        else if (rx_data_i == TASK5_SYNC0)
                            state <= S_TASK5_SYNC;
                    end

                    S_LEGACY_SYNC: begin
                        if (rx_data_i == LEGACY_SYNC1) begin
                            legacy_data_o <= LEGACY_SYNC0;
                            legacy_valid_o <= 1'b1;
                            legacy_second_pending <= 1'b1;
                            legacy_remaining <= 3'd5;
                            state <= S_LEGACY_DATA;
                        end else if (rx_data_i == LEGACY_SYNC0) begin
                            state <= S_LEGACY_SYNC;
                        end else if (rx_data_i == TASK5_SYNC0) begin
                            state <= S_TASK5_SYNC;
                        end else begin
                            state <= S_IDLE;
                        end
                    end

                    S_LEGACY_DATA: begin
                        legacy_data_o <= rx_data_i;
                        legacy_valid_o <= 1'b1;
                        if (legacy_remaining == 3'd1)
                            state <= S_IDLE;
                        else
                            legacy_remaining <= legacy_remaining - 1'b1;
                    end

                    S_TASK5_SYNC: begin
                        if (rx_data_i == TASK5_SYNC1) begin
                            task5_data_o <= TASK5_SYNC0;
                            task5_valid_o <= 1'b1;
                            task5_second_pending <= 1'b1;
                            // VERSION..CRC_HI: 14 bytes remain after A5 5A.
                            task5_remaining <= 5'd14;
                            state <= S_TASK5_DATA;
                        end else if (rx_data_i == TASK5_SYNC0) begin
                            state <= S_TASK5_SYNC;
                        end else if (rx_data_i == LEGACY_SYNC0) begin
                            state <= S_LEGACY_SYNC;
                        end else begin
                            state <= S_IDLE;
                        end
                    end

                    S_TASK5_DATA: begin
                        task5_data_o <= rx_data_i;
                        task5_valid_o <= 1'b1;
                        if (task5_remaining == 5'd1)
                            state <= S_IDLE;
                        else
                            task5_remaining <= task5_remaining - 1'b1;
                    end

                    default: state <= S_IDLE;
                endcase
            end
        end
    end

endmodule
