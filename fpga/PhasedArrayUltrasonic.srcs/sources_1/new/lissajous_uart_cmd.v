`timescale 1ns / 1ps

module lissajous_uart_cmd #(
    parameter integer CLK_FREQ_HZ = 50_000_000,
    parameter integer BAUD_RATE   = 115200
) (
    input  wire       clk,
    input  wire       rst_n,
    input  wire [7:0] rx_data_i,
    input  wire       rx_valid_i,
    output reg  [1:0] mode_o,
    output reg  signed [7:0] phase_trim_o,
    output reg  [1:0] amplitude_o,
    output reg  [7:0] sequence_o,
    output reg        activity_toggle_o
);

    localparam [7:0] SYNC0 = 8'h55;
    localparam [7:0] SYNC1 = 8'haa;

    localparam [2:0] S_SYNC0 = 3'd0;
    localparam [2:0] S_SYNC1 = 3'd1;
    localparam [2:0] S_SEQ   = 3'd2;
    localparam [2:0] S_MODE  = 3'd3;
    localparam [2:0] S_PHASE = 3'd4;
    localparam [2:0] S_AMP   = 3'd5;
    localparam [2:0] S_CHECK = 3'd6;

    reg [2:0] state;
    reg [7:0] checksum_sum;
    reg [7:0] next_sequence;
    reg [7:0] next_mode;
    reg [7:0] next_phase;
    reg [7:0] next_amplitude;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state             <= S_SYNC0;
            checksum_sum      <= 8'd0;
            next_sequence     <= 8'd0;
            next_mode         <= 8'd1;
            next_phase        <= 8'd0;
            next_amplitude    <= 8'd3;
            mode_o            <= 2'd1;
            phase_trim_o      <= 8'sd0;
            amplitude_o       <= 2'd3;
            sequence_o        <= 8'd0;
            activity_toggle_o <= 1'b0;
        end else if (rx_valid_i) begin
            case (state)
                S_SYNC0: begin
                    if (rx_data_i == SYNC0) begin
                        checksum_sum <= SYNC0;
                        state <= S_SYNC1;
                    end
                end

                S_SYNC1: begin
                    if (rx_data_i == SYNC1) begin
                        checksum_sum <= checksum_sum + SYNC1;
                        state <= S_SEQ;
                    end else if (rx_data_i == SYNC0) begin
                        checksum_sum <= SYNC0;
                        state <= S_SYNC1;
                    end else begin
                        state <= S_SYNC0;
                    end
                end

                S_SEQ: begin
                    next_sequence <= rx_data_i;
                    checksum_sum <= checksum_sum + rx_data_i;
                    state <= S_MODE;
                end

                S_MODE: begin
                    next_mode <= rx_data_i;
                    checksum_sum <= checksum_sum + rx_data_i;
                    state <= S_PHASE;
                end

                S_PHASE: begin
                    next_phase <= rx_data_i;
                    checksum_sum <= checksum_sum + rx_data_i;
                    state <= S_AMP;
                end

                S_AMP: begin
                    next_amplitude <= rx_data_i;
                    checksum_sum <= checksum_sum + rx_data_i;
                    state <= S_CHECK;
                end

                S_CHECK: begin
                    if ((checksum_sum + rx_data_i) == 8'd0) begin
                        sequence_o <= next_sequence;
                        mode_o <= (next_mode[1:0] <= 2'd3) ? next_mode[1:0] : 2'd1;
                        phase_trim_o <= next_phase;
                        amplitude_o <= next_amplitude[1:0];
                        activity_toggle_o <= ~activity_toggle_o;
                    end
                    checksum_sum <= 8'd0;
                    state <= S_SYNC0;
                end

                default: begin
                    checksum_sum <= 8'd0;
                    state <= S_SYNC0;
                end
            endcase
        end
    end

endmodule
