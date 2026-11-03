`timescale 1ns / 1ps

module lissajous_sine_lut (
    input  wire [7:0] phase_i,
    output reg signed [9:0] sample_o
);

    reg [6:0] magnitude_index;
    reg       negative;
    reg [9:0] magnitude;

    always @* begin
        if (phase_i <= 8'd64) begin
            magnitude_index = phase_i[6:0];
            negative = 1'b0;
        end else if (phase_i <= 8'd128) begin
            magnitude_index = 8'd128 - phase_i;
            negative = 1'b0;
        end else if (phase_i <= 8'd192) begin
            magnitude_index = phase_i - 8'd128;
            negative = 1'b1;
        end else begin
            magnitude_index = 9'd256 - {1'b0, phase_i};
            negative = 1'b1;
        end

        magnitude = sine_magnitude(magnitude_index);
        if (negative)
            sample_o = -$signed(magnitude);
        else
            sample_o = $signed(magnitude);
    end

    function [9:0] sine_magnitude;
        input [6:0] index;
        begin
            case (index)
                7'd0: sine_magnitude = 10'd0;
                7'd1: sine_magnitude = 10'd13;
                7'd2: sine_magnitude = 10'd25;
                7'd3: sine_magnitude = 10'd38;
                7'd4: sine_magnitude = 10'd50;
                7'd5: sine_magnitude = 10'd63;
                7'd6: sine_magnitude = 10'd75;
                7'd7: sine_magnitude = 10'd87;
                7'd8: sine_magnitude = 10'd100;
                7'd9: sine_magnitude = 10'd112;
                7'd10: sine_magnitude = 10'd124;
                7'd11: sine_magnitude = 10'd136;
                7'd12: sine_magnitude = 10'd148;
                7'd13: sine_magnitude = 10'd160;
                7'd14: sine_magnitude = 10'd172;
                7'd15: sine_magnitude = 10'd184;
                7'd16: sine_magnitude = 10'd196;
                7'd17: sine_magnitude = 10'd207;
                7'd18: sine_magnitude = 10'd218;
                7'd19: sine_magnitude = 10'd230;
                7'd20: sine_magnitude = 10'd241;
                7'd21: sine_magnitude = 10'd252;
                7'd22: sine_magnitude = 10'd263;
                7'd23: sine_magnitude = 10'd273;
                7'd24: sine_magnitude = 10'd284;
                7'd25: sine_magnitude = 10'd294;
                7'd26: sine_magnitude = 10'd304;
                7'd27: sine_magnitude = 10'd314;
                7'd28: sine_magnitude = 10'd324;
                7'd29: sine_magnitude = 10'd334;
                7'd30: sine_magnitude = 10'd343;
                7'd31: sine_magnitude = 10'd352;
                7'd32: sine_magnitude = 10'd361;
                7'd33: sine_magnitude = 10'd370;
                7'd34: sine_magnitude = 10'd379;
                7'd35: sine_magnitude = 10'd387;
                7'd36: sine_magnitude = 10'd395;
                7'd37: sine_magnitude = 10'd403;
                7'd38: sine_magnitude = 10'd410;
                7'd39: sine_magnitude = 10'd418;
                7'd40: sine_magnitude = 10'd425;
                7'd41: sine_magnitude = 10'd432;
                7'd42: sine_magnitude = 10'd438;
                7'd43: sine_magnitude = 10'd445;
                7'd44: sine_magnitude = 10'd451;
                7'd45: sine_magnitude = 10'd456;
                7'd46: sine_magnitude = 10'd462;
                7'd47: sine_magnitude = 10'd467;
                7'd48: sine_magnitude = 10'd472;
                7'd49: sine_magnitude = 10'd477;
                7'd50: sine_magnitude = 10'd481;
                7'd51: sine_magnitude = 10'd485;
                7'd52: sine_magnitude = 10'd489;
                7'd53: sine_magnitude = 10'd492;
                7'd54: sine_magnitude = 10'd496;
                7'd55: sine_magnitude = 10'd499;
                7'd56: sine_magnitude = 10'd501;
                7'd57: sine_magnitude = 10'd503;
                7'd58: sine_magnitude = 10'd505;
                7'd59: sine_magnitude = 10'd507;
                7'd60: sine_magnitude = 10'd509;
                7'd61: sine_magnitude = 10'd510;
                7'd62: sine_magnitude = 10'd510;
                7'd63: sine_magnitude = 10'd511;
                default: sine_magnitude = 10'd511;
            endcase
        end
    endfunction

endmodule
