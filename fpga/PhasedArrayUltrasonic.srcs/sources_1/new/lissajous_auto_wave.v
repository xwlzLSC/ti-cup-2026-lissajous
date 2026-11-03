`timescale 1ns / 1ps

module lissajous_auto_wave #(
    parameter integer CLK_FREQ_HZ         = 50_000_000,
    parameter integer KEY_DEBOUNCE_CYCLES = CLK_FREQ_HZ / 100
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        manual_dds_10khz_n_i,
    input  wire        standby_width_100us_n_i,
    input  wire        standby_width_500us_n_i,
    input  wire        standby_width_2000us_n_i,
    input  wire        auto_enable_i,
    input  wire [1:0]  auto_kind_i,
    input  wire [1:0]  probe_width_i,
    input  wire        dual_offset_7ms_i,
    input  wire [1:0]  target_shape_i,
    input  wire [7:0]  target_amplitude_i,
    input  wire [7:0]  target_phase_i,
    input  wire [31:0] target_tuning_word_i,
    input  wire        command_toggle_i,
    output wire [31:0] standby_width_cycles_o,
    output wire [1:0]  standby_width_index_o,
    output wire        manual_dds_10khz_enable_o,
    output wire [9:0]  dac_code_o
);

    localparam [1:0] KIND_SINGLE = 2'd0;
    localparam [1:0] KIND_DUAL   = 2'd1;
    localparam [1:0] KIND_TARGET = 2'd2;
    localparam [1:0] KIND_STANDBY = 2'd3;

    localparam [31:0] PERIOD_CYCLES      = CLK_FREQ_HZ / 100;
    localparam [31:0] WIDTH_100US        = CLK_FREQ_HZ / 10_000;
    localparam [31:0] WIDTH_500US        = CLK_FREQ_HZ / 2_000;
    localparam [31:0] WIDTH_2000US       = CLK_FREQ_HZ / 500;
    localparam [31:0] WIDTH_5000US       = CLK_FREQ_HZ / 200;
    localparam [31:0] OFFSET_3MS         = (CLK_FREQ_HZ / 1_000) * 3;
    localparam [31:0] OFFSET_7MS         = (CLK_FREQ_HZ / 1_000) * 7;
    localparam [63:0] DDS_10KHZ_TUNING_WORD_64 =
        (64'd42949672960000 + (CLK_FREQ_HZ / 2)) / CLK_FREQ_HZ;
    localparam [31:0] DDS_10KHZ_TUNING_WORD =
        DDS_10KHZ_TUNING_WORD_64[31:0];

    localparam [9:0] SINGLE_LOW  = 10'd64;
    localparam [9:0] DUAL_A_LOW  = 10'd64;
    localparam [9:0] DUAL_B_LOW  = 10'd576;
    localparam [10:0] SINGLE_SPAN = 11'd896;
    localparam [10:0] DUAL_SPAN   = 11'd384;

    // Task5 standby amplitude for the existing 10-bit, +/-5 V DAC path.
    // One code is approximately 10 V / 1024 = 9.766 mV, so the visible ramp
    // remains at +/-2 V: center code 512 +/- 205 = 307..717.
    localparam [9:0] STANDBY_LOW_CODE        = 10'd307;
    localparam [9:0] STANDBY_HIGH_CODE       = 10'd717;
    localparam [10:0] STANDBY_SPAN           = 11'd410;

    // The fixed camera calibration no longer needs the +/-2 V ramp endpoints
    // as visible reference lines. Keep the active ramp at 307..717, but move
    // the two equal idle dwells outside that window. Internal codes 205 and
    // 819 are approximately -3.0 V and +3.0 V on the existing +/-5 V path.
    localparam [9:0] STANDBY_IDLE_LOW_CODE  = 10'd205;
    localparam [9:0] STANDBY_IDLE_HIGH_CODE = 10'd819;

    // Counter limits are clamped to one so reduced-clock simulations can
    // override the timing parameters without creating an underflow.
    localparam [31:0] KEY_DEBOUNCE_LIMIT =
        (KEY_DEBOUNCE_CYCLES < 1) ? 32'd1 : KEY_DEBOUNCE_CYCLES;
    reg [31:0] period_counter;
    reg [31:0] ramp_error;
    reg [9:0]  ramp_code;
    reg [31:0] phase_accumulator;
    reg [9:0]  target_code;
    reg        previous_command_toggle;
    reg        previous_dds_active;

    // K4 selects manual 10 kHz DDS. K5/K6/K7 directly select 0.1/0.5/2 ms
    // and return to the ramp. All keys generate one event per physical press.
    (* ASYNC_REG = "TRUE" *) reg [1:0] manual_dds_sync;
    (* ASYNC_REG = "TRUE" *) reg [1:0] standby_100us_sync;
    (* ASYNC_REG = "TRUE" *) reg [1:0] standby_500us_sync;
    (* ASYNC_REG = "TRUE" *) reg [1:0] standby_2000us_sync;
    reg        manual_dds_pressed;
    reg        standby_100us_pressed;
    reg        standby_500us_pressed;
    reg        standby_2000us_pressed;
    reg [31:0] manual_dds_debounce_counter;
    reg [31:0] standby_100us_debounce_counter;
    reg [31:0] standby_500us_debounce_counter;
    reg [31:0] standby_2000us_debounce_counter;
    reg        manual_dds_select;
    reg        standby_100us_select;
    reg        standby_500us_select;
    reg        standby_2000us_select;
    reg [31:0] standby_width_cycles;
    // 0=0.1 ms, 1=0.5 ms, 2=2 ms fixed duration. Default is 0.1 ms.
    reg [1:0]  standby_width_index;
    reg        standby_width_changed;
    reg        manual_dds_10khz_enable;

    wire standby_ramp = auto_kind_i == KIND_STANDBY;
    // Automatic single probes use the same calibrated voltage path as the
    // standby ramp. Only their width comes from the protocol command.
    wire calibrated_single_ramp =
        auto_kind_i == KIND_SINGLE || standby_ramp;
    wire [31:0] programmed_width_cycles =
        (probe_width_i == 2'd0) ? WIDTH_100US :
        (probe_width_i == 2'd1) ? WIDTH_500US :
        (probe_width_i == 2'd2) ? WIDTH_2000US : WIDTH_5000US;
    wire [31:0] width_cycles =
        standby_ramp ? standby_width_cycles : programmed_width_cycles;
    wire [31:0] dual_offset_cycles =
        dual_offset_7ms_i ? OFFSET_7MS : OFFSET_3MS;
    wire command_changed = command_toggle_i != previous_command_toggle;
    wire [9:0] single_low =
        calibrated_single_ramp ? STANDBY_LOW_CODE : SINGLE_LOW;
    wire [9:0] single_high =
        calibrated_single_ramp ? STANDBY_HIGH_CODE : 10'd960;
    wire [10:0] single_span =
        calibrated_single_ramp ? STANDBY_SPAN : SINGLE_SPAN;
    wire [31:0] single_divisor =
        calibrated_single_ramp ? (width_cycles - 1'b1) : width_cycles;
    wire [31:0] calibrated_idle_midpoint =
        width_cycles + ((PERIOD_CYCLES - width_cycles) >> 1);
    wire [9:0] calibrated_idle_code =
        (period_counter < calibrated_idle_midpoint) ?
        STANDBY_IDLE_HIGH_CODE : STANDBY_IDLE_LOW_CODE;

    assign standby_width_cycles_o = standby_width_cycles;
    assign standby_width_index_o = standby_width_index;
    assign manual_dds_10khz_enable_o = manual_dds_10khz_enable;

    wire single_active =
        auto_enable_i &&
        (auto_kind_i == KIND_SINGLE || auto_kind_i == KIND_STANDBY) &&
        period_counter < width_cycles;
    wire dual_a_active =
        auto_enable_i && auto_kind_i == KIND_DUAL &&
        period_counter < width_cycles;
    wire dual_b_active =
        auto_enable_i && auto_kind_i == KIND_DUAL &&
        period_counter >= dual_offset_cycles &&
        period_counter < (dual_offset_cycles + width_cycles);

    wire [7:0] base_phase = phase_accumulator[31:24];
    wire [7:0] double_phase = phase_accumulator[30:23];
    // A validated remote command owns Task5 immediately. This also covers
    // the one clock before the command-toggle logic clears a previous K4
    // manual DDS selection.
    wire remote_target_active = auto_enable_i && auto_kind_i == KIND_TARGET;
    wire dds_active = remote_target_active ||
        (manual_dds_10khz_enable && !auto_enable_i);
    wire [31:0] dds_tuning_word = remote_target_active ?
        target_tuning_word_i : DDS_10KHZ_TUNING_WORD;
    wire [1:0] dds_shape = remote_target_active ?
        target_shape_i : 2'd1;
    // 103/256 of the 511-code sine peak gives 205 codes, matching the
    // existing calibrated -2 V..+2 V ramp range (307..717).
    wire [7:0] dds_amplitude = remote_target_active ?
        target_amplitude_i : 8'd103;
    wire [7:0] dds_phase = remote_target_active ?
        target_phase_i : 8'd0;
    wire [7:0] lookup_phase =
        ((dds_shape == 2'd3) ? double_phase : base_phase) + dds_phase;
    wire signed [9:0] sine_sample;
    wire signed [17:0] amplitude_product =
        sine_sample * $signed({1'b0, dds_amplitude});
    // Arithmetic right shift rounds a negative product downward. Correct
    // only the manual DDS path toward zero so both peaks are exactly 205
    // codes; STM32-programmed target DDS arithmetic remains unchanged.
    wire signed [17:0] rounded_amplitude_product =
        (!remote_target_active && amplitude_product < 18'sd0) ?
        amplitude_product + 18'sd255 : amplitude_product;
    wire signed [10:0] scaled_sample =
        rounded_amplitude_product >>> 8;
    wire signed [11:0] shifted_target =
        $signed({scaled_sample[10], scaled_sample}) + 12'sd512;

    // Outside a shortened standby pulse, dwell symmetrically at +/-3.0 V.
    // These levels stay outside the fixed +/-2 V calibration window while the
    // normal SINGLE/DUAL probe protocol keeps its original zero idle code.
    // command_changed/standby_width_changed also mask the one-cycle interval
    // before the sequential ramp state is restarted.
    wire [9:0] probe_code = calibrated_single_ramp ?
        ((command_changed || standby_width_changed) ? single_low :
         (single_active ? ramp_code : calibrated_idle_code)) :
        ((single_active || dual_a_active || dual_b_active) ?
         ramp_code : 10'd0);
    assign dac_code_o =
        dds_active ? target_code : probe_code;

    lissajous_sine_lut u_sine_lut (
        .phase_i  (lookup_phase),
        .sample_o (sine_sample)
    );

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            manual_dds_sync <= 2'b11;
            standby_100us_sync <= 2'b11;
            standby_500us_sync <= 2'b11;
            standby_2000us_sync <= 2'b11;
        end else begin
            manual_dds_sync <= {manual_dds_sync[0],
                                manual_dds_10khz_n_i};
            standby_100us_sync <= {standby_100us_sync[0],
                                   standby_width_100us_n_i};
            standby_500us_sync <= {standby_500us_sync[0],
                                   standby_width_500us_n_i};
            standby_2000us_sync <= {standby_2000us_sync[0],
                                    standby_width_2000us_n_i};
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            manual_dds_pressed <= 1'b0;
            standby_100us_pressed <= 1'b0;
            standby_500us_pressed <= 1'b0;
            standby_2000us_pressed <= 1'b0;
            manual_dds_debounce_counter <= 32'd0;
            standby_100us_debounce_counter <= 32'd0;
            standby_500us_debounce_counter <= 32'd0;
            standby_2000us_debounce_counter <= 32'd0;
            manual_dds_select <= 1'b0;
            standby_100us_select <= 1'b0;
            standby_500us_select <= 1'b0;
            standby_2000us_select <= 1'b0;
        end else begin
            manual_dds_select <= 1'b0;
            standby_100us_select <= 1'b0;
            standby_500us_select <= 1'b0;
            standby_2000us_select <= 1'b0;

            if (manual_dds_sync[1] == ~manual_dds_pressed) begin
                manual_dds_debounce_counter <= 32'd0;
            end else if (manual_dds_debounce_counter >=
                         KEY_DEBOUNCE_LIMIT - 1'b1) begin
                manual_dds_debounce_counter <= 32'd0;
                manual_dds_pressed <= ~manual_dds_sync[1];
                if (!manual_dds_sync[1])
                    manual_dds_select <= 1'b1;
            end else begin
                manual_dds_debounce_counter <=
                    manual_dds_debounce_counter + 1'b1;
            end

            if (standby_100us_sync[1] == ~standby_100us_pressed) begin
                standby_100us_debounce_counter <= 32'd0;
            end else if (standby_100us_debounce_counter >=
                         KEY_DEBOUNCE_LIMIT - 1'b1) begin
                standby_100us_debounce_counter <= 32'd0;
                standby_100us_pressed <= ~standby_100us_sync[1];
                if (!standby_100us_sync[1])
                    standby_100us_select <= 1'b1;
            end else begin
                standby_100us_debounce_counter <=
                    standby_100us_debounce_counter + 1'b1;
            end

            if (standby_500us_sync[1] == ~standby_500us_pressed) begin
                standby_500us_debounce_counter <= 32'd0;
            end else if (standby_500us_debounce_counter >=
                         KEY_DEBOUNCE_LIMIT - 1'b1) begin
                standby_500us_debounce_counter <= 32'd0;
                standby_500us_pressed <= ~standby_500us_sync[1];
                if (!standby_500us_sync[1])
                    standby_500us_select <= 1'b1;
            end else begin
                standby_500us_debounce_counter <=
                    standby_500us_debounce_counter + 1'b1;
            end

            if (standby_2000us_sync[1] == ~standby_2000us_pressed) begin
                standby_2000us_debounce_counter <= 32'd0;
            end else if (standby_2000us_debounce_counter >=
                         KEY_DEBOUNCE_LIMIT - 1'b1) begin
                standby_2000us_debounce_counter <= 32'd0;
                standby_2000us_pressed <= ~standby_2000us_sync[1];
                if (!standby_2000us_sync[1])
                    standby_2000us_select <= 1'b1;
            end else begin
                standby_2000us_debounce_counter <=
                    standby_2000us_debounce_counter + 1'b1;
            end
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            standby_width_cycles <= WIDTH_100US;
            standby_width_index <= 2'd0;
            standby_width_changed <= 1'b0;
            manual_dds_10khz_enable <= 1'b0;
        end else begin
            standby_width_changed <= 1'b0;

            // Remote ARM/PROBE/TARGET/STOP commands always take ownership of
            // DA1 and clear a stale K4 DDS latch. Local K5/K6/K7 retain their
            // existing direct-duration behavior when no remote command lands.
            if (command_changed) begin
                manual_dds_10khz_enable <= 1'b0;
            end else if (manual_dds_select) begin
                manual_dds_10khz_enable <= 1'b1;
            end else if (standby_100us_select) begin
                standby_width_cycles <= WIDTH_100US;
                standby_width_index <= 2'd0;
                standby_width_changed <= 1'b1;
                manual_dds_10khz_enable <= 1'b0;
            end else if (standby_500us_select) begin
                standby_width_cycles <= WIDTH_500US;
                standby_width_index <= 2'd1;
                standby_width_changed <= 1'b1;
                manual_dds_10khz_enable <= 1'b0;
            end else if (standby_2000us_select) begin
                standby_width_cycles <= WIDTH_2000US;
                standby_width_index <= 2'd2;
                standby_width_changed <= 1'b1;
                manual_dds_10khz_enable <= 1'b0;
            end
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            period_counter <= 32'd0;
            ramp_error <= 32'd0;
            ramp_code <= SINGLE_LOW;
            phase_accumulator <= 32'd0;
            target_code <= 10'd512;
            previous_command_toggle <= 1'b0;
            previous_dds_active <= 1'b0;
        end else begin
            previous_command_toggle <= command_toggle_i;
            previous_dds_active <= dds_active;

            if (!auto_enable_i || command_changed ||
                standby_width_changed) begin
                period_counter <= 32'd0;
                ramp_error <= 32'd0;
                ramp_code <= (auto_kind_i == KIND_DUAL) ?
                             DUAL_A_LOW : single_low;
            end else if (period_counter >= PERIOD_CYCLES - 1) begin
                period_counter <= 32'd0;
                ramp_error <= 32'd0;
                ramp_code <= (auto_kind_i == KIND_DUAL) ?
                             DUAL_A_LOW : single_low;
            end else begin
                period_counter <= period_counter + 1'b1;

                if ((auto_kind_i == KIND_SINGLE ||
                     auto_kind_i == KIND_STANDBY) &&
                    period_counter < width_cycles - 1) begin
                    if ((ramp_error + single_span) >= single_divisor) begin
                        ramp_error <= ramp_error + single_span - single_divisor;
                        if (ramp_code < single_high)
                            ramp_code <= ramp_code + 1'b1;
                    end else begin
                        ramp_error <= ramp_error + single_span;
                    end
                end else if (auto_kind_i == KIND_DUAL &&
                             period_counter < width_cycles - 1) begin
                    if ((ramp_error + DUAL_SPAN) >= width_cycles) begin
                        ramp_error <= ramp_error + DUAL_SPAN - width_cycles;
                        if (ramp_code < 10'd448)
                            ramp_code <= ramp_code + 1'b1;
                    end else begin
                        ramp_error <= ramp_error + DUAL_SPAN;
                    end
                end else if (auto_kind_i == KIND_DUAL &&
                             period_counter == dual_offset_cycles - 1) begin
                    ramp_error <= 32'd0;
                    ramp_code <= DUAL_B_LOW;
                end else if (auto_kind_i == KIND_DUAL &&
                             period_counter >= dual_offset_cycles &&
                             period_counter <
                                 dual_offset_cycles + width_cycles - 1) begin
                    if ((ramp_error + DUAL_SPAN) >= width_cycles) begin
                        ramp_error <= ramp_error + DUAL_SPAN - width_cycles;
                        if (ramp_code < 10'd960)
                            ramp_code <= ramp_code + 1'b1;
                    end else begin
                        ramp_error <= ramp_error + DUAL_SPAN;
                    end
                end
            end

            if (!dds_active) begin
                phase_accumulator <= 32'd0;
                target_code <= 10'd512;
            end else begin
                if (!previous_dds_active)
                    phase_accumulator <= 32'd0;
                else
                    phase_accumulator <=
                        phase_accumulator + dds_tuning_word;

                if (shifted_target < 12'sd0)
                    target_code <= 10'd0;
                else if (shifted_target > 12'sd1023)
                    target_code <= 10'd1023;
                else
                    target_code <= shifted_target[9:0];
            end
        end
    end

endmodule
