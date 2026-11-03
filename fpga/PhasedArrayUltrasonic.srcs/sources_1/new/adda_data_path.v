`timescale 1ns / 1ps

module adda_data_path #(
    parameter integer CLK_FREQ_HZ = 50_000_000
) (
    input  wire       clk,
    input  wire       rst_n,
    input  wire [9:0] ad_ch1_data,
    input  wire [9:0] ad_ch2_data,
    input  wire [1:0] lissajous_mode,
    input  wire signed [7:0] phase_trim,
    input  wire [1:0] amplitude_index,
    input  wire [31:0] period_cycles,
    input  wire       signal_present,
    output wire [9:0] ad_ch1_sample,
    output wire [9:0] ad_ch2_sample,
    output wire [9:0] da_ch1_data,
    output wire [9:0] da_ch2_data,
    output wire       phase_calibrated_o,
    output wire       phase_locked_o,
    output wire signed [31:0] phase_delta_ticks_o,
    output wire [31:0] applied_delay_ticks_o,
    output wire       phase_feedback_inverted_o,
    output wire [3:0] phase_reason_o
);

    localparam [1:0] MODE_DIRECT = 2'd0;
    localparam [1:0] MODE_CIRCLE = 2'd1;
    localparam [1:0] MODE_EIGHT  = 2'd2;
    localparam [1:0] MODE_AMP    = 2'd3;

    localparam integer DELAY_ADDR_BITS = 16;
    localparam integer DELAY_DEPTH     = 1 << DELAY_ADDR_BITS;
    localparam integer DC_FILTER_BITS  = 16;
    // At 50 MHz a Q16 average updated every clock has a 1.31 ms time
    // constant.  That is too close to a 1 kHz input period and makes the
    // supposed DC estimator follow the waveform, visibly moving the Task3
    // crossing.  Decimate only the Task3 mean updates by 16 so their effective
    // time constant is 20.97 ms without widening the existing accumulators.
    localparam integer TASK3_DC_UPDATE_DIV_BITS = 4;
    // Task3 uses one independently controlled Q12 gain for each output sign.
    // This lets the same multiplier correct both total amplitude and unequal
    // upper/lower lobes; no extra DSP or pipeline stage is required.
    localparam [11:0] EIGHT_TARGET_PEAK_CODE = 12'd207;
    localparam [11:0] EIGHT_RESTART_PEAK_CODE = 12'd205;
    localparam [11:0] EIGHT_COARSE_ERROR_CODE = 12'd16;
    localparam [11:0] EIGHT_MIN_VALID_PEAK = 12'd32;
    localparam [16:0] EIGHT_MIN_PEAK_WINDOW = 17'd4096;
    localparam integer EIGHT_SERVO_WARMUP_BITS = 22;
    // 3935/4096 is the nominal 195/207 correction for the ideal 4 Vpp
    // simulation.  Wide positive bounds let the servo recover from practical
    // generator/ADC gain error without allowing signed-Q12 wraparound.
    localparam signed [13:0] EIGHT_GAIN_INITIAL_Q12 = 14'sd3935;
    localparam signed [13:0] EIGHT_GAIN_MIN_Q12 = 14'sd512;
    localparam signed [13:0] EIGHT_GAIN_MAX_Q12 = 14'sd8128;
    localparam signed [13:0] EIGHT_GAIN_FINE_STEP_Q12 = 14'sd16;
    localparam signed [13:0] EIGHT_GAIN_COARSE_STEP_Q12 = 14'sd128;
    // The registered Task3 multiplier contributes six input-phase ticks. The
    // latest fixed-camera measurement still showed a 49-51 ns Y-path delay
    // after the 8-tick build: -0.19 div at 75 kHz and -0.25 div at 100 kHz.
    // Task3 multiplies the current and delayed input, so its Y waveform runs
    // at twice the input frequency. A 50 ns Y-path delay therefore requires
    // about five 20 ns input-phase ticks of advance. The frequency-dependent
    // error is removed without changing the low-frequency DC centering loop.
    localparam signed [17:0] TASK3_PIPELINE_PHASE_TICKS = 18'sd13;
    // The loaded DA2 -> AD2 calibration loop measures about 160 ns more
    // latency than the actual DA1 -> oscilloscope-Y path. Remove that fixed
    // loopback bias automatically. Eight 50 MHz clocks equal 160 ns.
    localparam signed [17:0] LOOPBACK_EXCESS_LATENCY_TICKS = 18'sd8;
    // One tick at 100 kHz is 0.72 degrees; larger minimum deadbands leave a
    // visible high-frequency phase history even after the loop has locked.
    localparam [31:0] MIN_DELAY_PERIOD_TOLERANCE = 32'd1;
    localparam [DELAY_ADDR_BITS:0] DELAY_FILL_MAX =
        {1'b1, {DELAY_ADDR_BITS{1'b0}}};
    localparam signed [17:0] DELAY_MAX_SIGNED = 18'sd65535;

    function signed [17:0] wrap_periodic_delay;
        input signed [17:0] value;
        input signed [17:0] period;
        begin
            // Keep zero phase on the periodic RAM path once calibration is
            // active. This avoids switching between bypass and P-1 samples.
            if (value <= 0)
                wrap_periodic_delay = value + period;
            else if (value > period)
                wrap_periodic_delay = value - period;
            else
                wrap_periodic_delay = value;
        end
    endfunction

    // Keep the 50 MHz capture registers beside the JP2 input pins. This is
    // required to preserve the small source-synchronous setup window.
    (* IOB = "TRUE" *) reg [9:0] ad_ch1_sample_iob;
    (* IOB = "TRUE" *) reg [9:0] ad_ch2_sample_iob;

    (* ram_style = "block" *) reg [9:0] delay_ram [0:DELAY_DEPTH-1];
    reg [DELAY_ADDR_BITS-1:0] delay_wr_addr;
    reg [DELAY_ADDR_BITS:0] delay_fill_count;
    reg [9:0] delay_ram_output;
    reg [9:0] delayed_sample;
    reg [9:0] previous_input_sample;
    reg [DELAY_ADDR_BITS-1:0] active_delay_latched;
    reg [31:0] delay_period_latched;
    reg [31:0] delay_period_candidate;
    reg [1:0] delay_period_confirm_count;
    reg [1:0] previous_mode;
    reg previous_signal_present;
    reg [15:0] previous_task1_loop_latency;
    reg previous_task1_loop_latency_valid;
    reg previous_task1_feedback_inverted;
    reg delay_reconfigure_pending;
    reg delay_sample_valid_d1;
    reg delay_pipeline_valid;
    reg [TASK3_DC_UPDATE_DIV_BITS-1:0] task3_dc_update_counter;

    // Q16 slow averages remove the ADC offset before Task3 multiplication and
    // the residual DC term after sign-dependent gain correction.  Positive and
    // negative Q12 gains are adjusted separately so both lobes settle at the
    // requested magnitude even when the real input waveform is asymmetric.
    reg signed [26:0] adc_center_accumulator;
    reg signed [40:0] product_mean_accumulator;
    reg signed [23:0] double_product_reg;
    reg signed [13:0] eight_positive_gain_q12;
    reg signed [13:0] eight_negative_gain_q12;
    reg signed [25:0] eight_balance_product_reg;
    reg signed [28:0] eight_output_mean_accumulator;
    reg [11:0] eight_positive_peak;
    reg [11:0] eight_negative_peak;
    reg [16:0] eight_peak_window_counter;
    reg [EIGHT_SERVO_WARMUP_BITS-1:0] eight_servo_warmup_counter;
    reg [9:0] circle_code_reg;
    reg [9:0] eight_code_reg;

    wire [15:0] task1_loop_latency;
    wire        task1_loop_latency_valid;
    wire        task1_phase_locked;
    wire        task1_feedback_inverted;
    wire [3:0]  task1_hold_reason;

    assign ad_ch1_sample = ad_ch1_sample_iob;
    assign ad_ch2_sample = ad_ch2_sample_iob;
    assign phase_calibrated_o = task1_loop_latency_valid;
    assign phase_locked_o = task1_phase_locked;
    assign phase_feedback_inverted_o = task1_feedback_inverted;
    assign phase_reason_o = task1_hold_reason;
    assign applied_delay_ticks_o =
        {{(32-DELAY_ADDR_BITS){1'b0}}, active_delay_latched};

    wire [31:0] safe_period =
        (signal_present && period_cycles >= 32'd64 &&
         period_cycles <= 32'd65535) ? period_cycles : 32'd500;
    wire [31:0] delay_period_delta =
        (safe_period >= delay_period_latched) ?
        (safe_period - delay_period_latched) :
        (delay_period_latched - safe_period);
    wire [31:0] delay_candidate_delta =
        (safe_period >= delay_period_candidate) ?
        (safe_period - delay_period_candidate) :
        (delay_period_candidate - safe_period);
    wire [31:0] scaled_delay_period_tolerance =
        delay_period_latched >> 9;
    wire [31:0] delay_period_tolerance =
        (scaled_delay_period_tolerance < MIN_DELAY_PERIOD_TOLERANCE) ?
        MIN_DELAY_PERIOD_TOLERANCE : scaled_delay_period_tolerance;
    wire delay_period_outside =
        signal_present && (delay_period_delta > delay_period_tolerance);
    wire delay_candidate_consistent =
        delay_candidate_delta <= delay_period_tolerance;
    wire delay_period_acquire =
        signal_present &&
        ((!previous_signal_present) ||
         (task1_loop_latency_valid &&
          !previous_task1_loop_latency_valid));
    wire delay_period_confirmed =
        delay_period_outside && delay_candidate_consistent &&
        (delay_period_confirm_count == 2'd2);
    wire delay_period_changed =
        delay_period_acquire || delay_period_confirmed;
    // All usable periods and RAM taps are at most 65535 clocks. Keeping the
    // phase arithmetic at 18 signed bits avoids unnecessary 41-bit carry
    // chains while retaining a full extra sign/range bit for wrapped results.
    wire signed [17:0] period_signed =
        $signed({2'b00, delay_period_latched[15:0]});
    wire signed [17:0] task1_loop_latency_signed =
        task1_loop_latency_valid ?
        $signed({2'b00, task1_loop_latency}) : 18'sd0;
    wire signed [17:0] half_delay_signed =
        $signed({3'b000, delay_period_latched[15:1]});
    wire signed [17:0] measured_phase_delta_signed =
        task1_feedback_inverted ?
        (task1_loop_latency_signed - half_delay_signed) :
        task1_loop_latency_signed;
    wire signed [32:0] phase_latency_signed =
        $signed({17'd0, task1_loop_latency});
    wire signed [32:0] half_period_signed =
        $signed({1'b0, safe_period}) >>> 1;
    // Positive ticks mean that AD2 lags AD1. If the feedback path is
    // inverted, the equivalent shortest sine-wave displacement is L-P/2.
    wire signed [32:0] phase_delta_ticks_wide =
        task1_feedback_inverted ?
        (phase_latency_signed - half_period_signed) :
        phase_latency_signed;
    assign phase_delta_ticks_o = task1_loop_latency_valid ?
        phase_delta_ticks_wide[31:0] : 32'sd0;
    wire signed [17:0] quarter_delay_signed =
        $signed({4'b0000, delay_period_latched[15:2]});
    // phase_trim remains in the UART-compatible module interface, but Tasks
    // 1-4 deliberately ignore it: competition operation is fully automatic.
    // The effective DA1 latency is the measured loaded-loop latency minus the
    // fixed eight-clock loopback bias. Task3 doubles both physical time terms.
    // If the analog loop is inverted, a separate P/2 input delay restores the
    // polarity of the 2x output. Task3's complete measured correction is kept
    // in TASK3_PIPELINE_PHASE_TICKS above.
    wire signed [17:0] task1_delay_unwrapped =
        -measured_phase_delta_signed + LOOPBACK_EXCESS_LATENCY_TICKS;
    wire signed [17:0] task90_delay_unwrapped =
        quarter_delay_signed - measured_phase_delta_signed - 18'sd1 +
        LOOPBACK_EXCESS_LATENCY_TICKS;
    wire signed [17:0] task3_delay_unwrapped =
        quarter_delay_signed -
        (task1_loop_latency_signed <<< 1) -
        TASK3_PIPELINE_PHASE_TICKS +
        (LOOPBACK_EXCESS_LATENCY_TICKS <<< 1) +
        (task1_feedback_inverted ? half_delay_signed : 18'sd0);

    // The calibrated and clamped terms stay within one period on either side,
    // so one add/subtract is sufficient. P-L is the causal equivalent of
    // advancing a periodic signal by L.
    wire signed [17:0] task1_delay_signed =
        !task1_loop_latency_valid ? 18'sd0 :
        wrap_periodic_delay(task1_delay_unwrapped, period_signed);
    wire signed [17:0] task90_delay_signed =
        wrap_periodic_delay(task90_delay_unwrapped, period_signed);
    wire signed [17:0] task3_delay_signed =
        wrap_periodic_delay(task3_delay_unwrapped, period_signed);

    wire [DELAY_ADDR_BITS-1:0] task90_delay =
        (task90_delay_signed < 0) ? {DELAY_ADDR_BITS{1'b0}} :
        (task90_delay_signed > DELAY_MAX_SIGNED) ? {DELAY_ADDR_BITS{1'b1}} :
        task90_delay_signed[DELAY_ADDR_BITS-1:0];
    wire [DELAY_ADDR_BITS-1:0] task3_delay =
        (task3_delay_signed < 0) ? {DELAY_ADDR_BITS{1'b0}} :
        (task3_delay_signed > DELAY_MAX_SIGNED) ? {DELAY_ADDR_BITS{1'b1}} :
        task3_delay_signed[DELAY_ADDR_BITS-1:0];
    wire [DELAY_ADDR_BITS-1:0] task1_delay =
        (task1_delay_signed < 0) ? {DELAY_ADDR_BITS{1'b0}} :
        (task1_delay_signed > DELAY_MAX_SIGNED) ? {DELAY_ADDR_BITS{1'b1}} :
        task1_delay_signed[DELAY_ADDR_BITS-1:0];
    wire [DELAY_ADDR_BITS-1:0] requested_delay =
        (lissajous_mode == MODE_DIRECT) ? task1_delay :
        (lissajous_mode == MODE_EIGHT)  ? task3_delay : task90_delay;
    wire delay_control_changed =
        (lissajous_mode != previous_mode);
    wire task1_calibration_changed =
        ((task1_loop_latency != previous_task1_loop_latency) ||
         (task1_loop_latency_valid != previous_task1_loop_latency_valid) ||
         (task1_feedback_inverted !=
          previous_task1_feedback_inverted));
    wire delay_reconfigure =
        delay_control_changed ||
        delay_period_changed || task1_calibration_changed;
    // The explicit register after the BRAM removes the RAM-to-DAC half-cycle
    // timing path. Read one address newer to keep the externally observed
    // delay unchanged despite that added register. Delay 0 bypasses the RAM;
    // delay 1 uses the previous input sample to avoid a same-address collision.
    wire [DELAY_ADDR_BITS-1:0] ram_delay_offset =
        (active_delay_latched > {{(DELAY_ADDR_BITS-1){1'b0}}, 1'b1}) ?
        (active_delay_latched - 1'b1) :
        {{(DELAY_ADDR_BITS-1){1'b0}}, 1'b1};
    wire [DELAY_ADDR_BITS-1:0] delay_rd_addr =
        delay_wr_addr - ram_delay_offset;
    wire delay_sample_valid =
        delay_fill_count > {1'b0, active_delay_latched};
    wire [9:0] selected_delayed_sample =
        (active_delay_latched ==
         {{(DELAY_ADDR_BITS-1){1'b0}}, 1'b1}) ?
        previous_input_sample : delayed_sample;
    // delay_pipeline_valid is the registered form of delay_sample_valid and is
    // cleared whenever the active tap changes. Using it alone here keeps the
    // wide fill-count comparator out of the half-cycle DAC output path.
    wire [9:0] delayed_sample_safe =
        delay_pipeline_valid ? selected_delayed_sample : 10'd512;
    wire [9:0] direct_trim_code =
        (active_delay_latched == {DELAY_ADDR_BITS{1'b0}}) ?
        ad_ch1_sample_iob : delayed_sample_safe;

    wire signed [10:0] adc_center_estimate =
        adc_center_accumulator >>> DC_FILTER_BITS;
    wire signed [11:0] adc_center_estimate_extended =
        {adc_center_estimate[10], adc_center_estimate};
    wire signed [11:0] current_centered =
        $signed({2'b00, ad_ch1_sample_iob}) -
        adc_center_estimate_extended;
    wire signed [11:0] delayed_centered =
        $signed({2'b00, delayed_sample_safe}) -
        adc_center_estimate_extended;
    wire signed [11:0] adc_center_error = current_centered;
    wire signed [23:0] double_product = current_centered * delayed_centered;
    wire signed [24:0] product_mean_estimate =
        product_mean_accumulator >>> DC_FILTER_BITS;
    wire signed [40:0] product_mean_error =
        {{17{double_product_reg[23]}}, double_product_reg} -
        {{16{product_mean_estimate[24]}}, product_mean_estimate};
    wire signed [24:0] product_without_dc =
        $signed({double_product_reg[23], double_product_reg}) -
        product_mean_estimate;
    // A 4 Vpp input spans about 205 peak codes on the +/-5 V converter.  The
    // fixed 1.25 factor keeps the raw second-harmonic product near that useful
    // range; the sign-dependent servo below then removes real hardware gain
    // error and sets the final peak to 195 codes.
    wire signed [24:0] double_unity_base =
        -(product_without_dc >>> 7);
    wire signed [24:0] double_scaled_wide =
        double_unity_base + (double_unity_base >>> 2);
    wire signed [11:0] double_centered =
        saturate_to_12bit(double_scaled_wide);

    // Multiplication makes Task3 amplitude proportional to AD1 amplitude
    // squared.  It also converts small positive/negative half-cycle errors into
    // visibly unequal infinity lobes.  Selecting one stored gain by sign lets
    // this single multiplier solve both problems without another DSP stage.
    wire signed [13:0] eight_selected_gain_q12 =
        double_centered[11] ? eight_negative_gain_q12 :
                              eight_positive_gain_q12;
    wire signed [25:0] eight_balance_product =
        double_centered * eight_selected_gain_q12;
    wire signed [13:0] eight_balanced_wide =
        eight_balance_product_reg >>> 12;
    wire signed [11:0] eight_balanced_sample =
        saturate_to_12bit({{11{eight_balanced_wide[13]}},
                           eight_balanced_wide});
    wire signed [12:0] eight_output_mean_estimate =
        eight_output_mean_accumulator >>> DC_FILTER_BITS;
    wire signed [13:0] eight_output_mean_error =
        $signed({eight_balanced_sample[11], eight_balanced_sample}) -
        eight_output_mean_estimate;
    wire task3_dc_update_enable = &task3_dc_update_counter;
    wire signed [13:0] eight_output_centered_wide =
        $signed({eight_balanced_sample[11], eight_balanced_sample}) -
        eight_output_mean_estimate;
    wire signed [11:0] eight_output_centered =
        saturate_to_12bit({{11{eight_output_centered_wide[13]}},
                           eight_output_centered_wide});

    // The servo measures the value before protection limiting.  Therefore it
    // must truly reduce excessive gain instead of being fooled by the limiter.
    // The final +/-195 clamp is only a transient/abnormal-input guard; in
    // settled operation the measured peaks remain in the 193..195 band and the
    // clamp no longer changes any sample.
    wire signed [11:0] eight_limited_sample =
        clamp_task3_peak(eight_output_centered);
    wire [11:0] eight_positive_magnitude =
        eight_output_centered[11] ? 12'd0 :
                                    {1'b0, eight_output_centered[10:0]};
    wire [11:0] eight_negative_magnitude =
        eight_output_centered[11] ? (~eight_output_centered + 1'b1) :
                                    12'd0;
    // Include the sample that closes the measurement window.  Otherwise a
    // peak on the final counter value would be lost to nonblocking assignment
    // ordering and could bias the gain one step too high.
    wire [11:0] eight_positive_peak_with_sample =
        (eight_positive_magnitude > eight_positive_peak) ?
        eight_positive_magnitude : eight_positive_peak;
    wire [11:0] eight_negative_peak_with_sample =
        (eight_negative_magnitude > eight_negative_peak) ?
        eight_negative_magnitude : eight_negative_peak;

    // Use at least 4096 samples at high frequency to average converter noise,
    // but at low frequency extend the window to two complete AD1 periods.
    // The 17-bit width holds 2*65535 and the >= terminal comparison remains
    // safe if the measured period changes while a window is in progress.
    wire [16:0] eight_two_period_samples =
        {delay_period_latched[15:0], 1'b0};
    wire [16:0] eight_peak_window_length =
        (eight_two_period_samples < EIGHT_MIN_PEAK_WINDOW) ?
        EIGHT_MIN_PEAK_WINDOW : eight_two_period_samples;
    wire [16:0] eight_peak_window_last =
        eight_peak_window_length - 1'b1;
    wire [1:0] selected_amp =
        (lissajous_mode == MODE_AMP) ? amplitude_index : 2'd3;

    wire signed [11:0] circle_scaled =
        scale_by_amp(delayed_centered, selected_amp);
    reg [9:0] lissajous_code;

    task1_phase_calibrator #(
        .CLK_FREQ_HZ (CLK_FREQ_HZ)
    ) u_task1_phase_calibrator (
        .clk                 (clk),
        .rst_n               (rst_n),
        .enable_i            (1'b1),
        .ref_sample_i        (ad_ch1_sample_iob),
        .feedback_sample_i   (ad_ch2_sample_iob),
        .period_cycles_i     (safe_period),
        .signal_present_i    (signal_present),
        .latency_ticks_o     (task1_loop_latency),
        .latency_valid_o     (task1_loop_latency_valid),
        .locked_o            (task1_phase_locked),
        .feedback_inverted_o (task1_feedback_inverted),
        .hold_reason_o       (task1_hold_reason)
    );

    // The period monitor and UART controls are rising-edge registers. Latch
    // the requested RAM tap on the same edge so the multiplier gets a full
    // 20 ns cycle instead of a rising-to-falling 10 ns half cycle.
    // These registers feed the BRAM read address. Use synchronous reset so a
    // reset assertion cannot asynchronously disturb an active memory access.
    always @(posedge clk) begin
        if (!rst_n) begin
            active_delay_latched <= {DELAY_ADDR_BITS{1'b0}};
            delay_period_latched <= 32'd500;
            delay_period_candidate <= 32'd500;
            delay_period_confirm_count <= 2'd0;
            previous_mode <= MODE_DIRECT;
            previous_signal_present <= 1'b0;
            previous_task1_loop_latency <= 16'd0;
            previous_task1_loop_latency_valid <= 1'b0;
            previous_task1_feedback_inverted <= 1'b0;
            delay_reconfigure_pending <= 1'b0;
        end else begin
            previous_mode <= lissajous_mode;
            previous_signal_present <= signal_present;
            previous_task1_loop_latency <= task1_loop_latency;
            previous_task1_loop_latency_valid <=
                task1_loop_latency_valid;
            previous_task1_feedback_inverted <=
                task1_feedback_inverted;
            delay_reconfigure_pending <= delay_reconfigure;

            // A period measurement is accepted immediately when the signal or
            // calibration appears. Later changes must remain outside the
            // frequency-scaled deadband for three consecutive measurements.
            // This keeps low-frequency threshold jitter out of the BRAM tap.
            if (!signal_present || delay_period_changed ||
                !delay_period_outside) begin
                delay_period_candidate <= safe_period;
                delay_period_confirm_count <= 2'd0;
            end else if ((delay_period_confirm_count == 2'd0) ||
                         !delay_candidate_consistent) begin
                delay_period_candidate <= safe_period;
                delay_period_confirm_count <= 2'd1;
            end else begin
                delay_period_candidate <= safe_period;
                if (delay_period_confirm_count != 2'd2)
                    delay_period_confirm_count <=
                        delay_period_confirm_count + 1'b1;
            end

            if (delay_period_changed)
                delay_period_latched <= safe_period;

            // Period and calibration sources settle into registers first; the
            // following cycle updates the BRAM tap from those stable values.
            if (delay_reconfigure_pending) begin
                active_delay_latched <= requested_delay;
            end
        end
    end

    // Keep the RAM itself out of the reset block so Vivado can infer
    // block RAM instead of trying to dissolve the 16K x 10 memory into FFs.
    always @(negedge clk) begin
        delay_ram[delay_wr_addr] <= ad_ch1_data;
        delay_ram_output <= delay_ram[delay_rd_addr];
        delayed_sample <= delay_ram_output;
    end

    // Capture each ADC bus halfway through its output clock period.
    // Keep the ADC capture registers in the input IOBs. The BRAM write address
    // has its own synchronous-reset block below.
    always @(negedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ad_ch1_sample_iob <= 10'd512;
            ad_ch2_sample_iob <= 10'd512;
            previous_input_sample <= 10'd512;
            delay_fill_count  <= {(DELAY_ADDR_BITS+1){1'b0}};
            delay_sample_valid_d1 <= 1'b0;
            delay_pipeline_valid <= 1'b0;
            task3_dc_update_counter <=
                {TASK3_DC_UPDATE_DIV_BITS{1'b0}};
            adc_center_accumulator <= 27'sd33554432;
            product_mean_accumulator <= 41'sd0;
            double_product_reg <= 24'sd0;
            eight_positive_gain_q12 <= EIGHT_GAIN_INITIAL_Q12;
            eight_negative_gain_q12 <= EIGHT_GAIN_INITIAL_Q12;
            eight_balance_product_reg <= 26'sd0;
            eight_output_mean_accumulator <= 29'sd0;
            eight_positive_peak <= 12'd0;
            eight_negative_peak <= 12'd0;
            eight_peak_window_counter <= 17'd0;
            eight_servo_warmup_counter <=
                {EIGHT_SERVO_WARMUP_BITS{1'b0}};
            circle_code_reg <= 10'd512;
            eight_code_reg <= 10'd512;
        end else begin
            ad_ch1_sample_iob <= ad_ch1_data;
            ad_ch2_sample_iob <= ad_ch2_data;
            previous_input_sample <= ad_ch1_sample_iob;
            if (delay_fill_count != DELAY_FILL_MAX)
                delay_fill_count <= delay_fill_count + 1'b1;

            // Align validity with delay_ram_output -> delayed_sample. Both
            // stages retain valid data across an ordinary tracking tap move,
            // so continuous one-tick corrections do not blank the DAC.
            delay_sample_valid_d1 <= delay_sample_valid;
            delay_pipeline_valid <= delay_sample_valid_d1;

            if (lissajous_mode != MODE_EIGHT) begin
                task3_dc_update_counter <=
                    {TASK3_DC_UPDATE_DIV_BITS{1'b0}};
            end else begin
                task3_dc_update_counter <= task3_dc_update_counter + 1'b1;
            end

            // Preserve the original full-rate offset tracking in Tasks1, 2
            // and 4.  Only Task3 needs the slower update because its
            // multiplier turns low-frequency estimator ripple into a vertical
            // crossing error.
            if (lissajous_mode != MODE_EIGHT || task3_dc_update_enable) begin
                adc_center_accumulator <=
                    adc_center_accumulator + adc_center_error;
            end
            circle_code_reg <= centered_to_code(circle_scaled);

            if (lissajous_mode == MODE_DIRECT ||
                !delay_pipeline_valid) begin
                product_mean_accumulator <= 41'sd0;
                double_product_reg <= 24'sd0;
            end else begin
                if (lissajous_mode != MODE_EIGHT ||
                    task3_dc_update_enable) begin
                    product_mean_accumulator <=
                        product_mean_accumulator + product_mean_error;
                end
                double_product_reg <= double_product;
            end

            if (lissajous_mode != MODE_EIGHT ||
                previous_mode != MODE_EIGHT ||
                !delay_pipeline_valid) begin
                eight_positive_gain_q12 <= EIGHT_GAIN_INITIAL_Q12;
                eight_negative_gain_q12 <= EIGHT_GAIN_INITIAL_Q12;
                eight_balance_product_reg <= 26'sd0;
                eight_output_mean_accumulator <= 29'sd0;
                eight_positive_peak <= 12'd0;
                eight_negative_peak <= 12'd0;
                eight_peak_window_counter <= 17'd0;
                eight_servo_warmup_counter <=
                    {EIGHT_SERVO_WARMUP_BITS{1'b0}};
                eight_code_reg <= 10'd512;
            end else begin
                eight_balance_product_reg <= eight_balance_product;
                if (task3_dc_update_enable) begin
                    eight_output_mean_accumulator <=
                        eight_output_mean_accumulator +
                        eight_output_mean_error;
                end
                eight_code_reg <= centered_to_code(eight_limited_sample);

                // Wait about 83.9 ms after entering Task3 before changing the
                // gains.  Four decimated Q16 time constants allow the
                // input-center, product-mean, and output-mean estimators to
                // settle, so their startup transient is not mistaken for
                // excessive amplitude.
                // During warmup the +/-195 protection limiter is already live.
                if (!signal_present) begin
                    eight_servo_warmup_counter <=
                        {EIGHT_SERVO_WARMUP_BITS{1'b0}};
                    eight_peak_window_counter <= 17'd0;
                    eight_positive_peak <= 12'd0;
                    eight_negative_peak <= 12'd0;
                end else if (!(&eight_servo_warmup_counter)) begin
                    eight_servo_warmup_counter <=
                        eight_servo_warmup_counter + 1'b1;
                    eight_peak_window_counter <= 17'd0;
                    eight_positive_peak <= 12'd0;
                    eight_negative_peak <= 12'd0;
                end else if (eight_peak_window_counter >=
                             eight_peak_window_last) begin
                    eight_peak_window_counter <= 17'd0;
                    eight_positive_peak <= 12'd0;
                    eight_negative_peak <= 12'd0;

                    // Each sign is controlled independently.  Large errors
                    // use a coarse 128/4096 gain step for quick recovery;
                    // errors near the 193..195 target band use 16/4096 to
                    // prevent visible gain hunting on the analog trace.
                    if (eight_positive_peak_with_sample >
                        (EIGHT_TARGET_PEAK_CODE +
                         EIGHT_COARSE_ERROR_CODE)) begin
                        if (eight_positive_gain_q12 >
                            (EIGHT_GAIN_MIN_Q12 +
                             EIGHT_GAIN_COARSE_STEP_Q12))
                            eight_positive_gain_q12 <=
                                eight_positive_gain_q12 -
                                EIGHT_GAIN_COARSE_STEP_Q12;
                        else
                            eight_positive_gain_q12 <= EIGHT_GAIN_MIN_Q12;
                    end else if (eight_positive_peak_with_sample >
                                 EIGHT_TARGET_PEAK_CODE) begin
                        if (eight_positive_gain_q12 >
                            (EIGHT_GAIN_MIN_Q12 +
                             EIGHT_GAIN_FINE_STEP_Q12))
                            eight_positive_gain_q12 <=
                                eight_positive_gain_q12 -
                                EIGHT_GAIN_FINE_STEP_Q12;
                        else
                            eight_positive_gain_q12 <= EIGHT_GAIN_MIN_Q12;
                    end else if ((eight_positive_peak_with_sample >=
                                  EIGHT_MIN_VALID_PEAK) &&
                                 ((eight_positive_peak_with_sample +
                                   EIGHT_COARSE_ERROR_CODE) <
                                  EIGHT_RESTART_PEAK_CODE)) begin
                        if (eight_positive_gain_q12 <
                            (EIGHT_GAIN_MAX_Q12 -
                             EIGHT_GAIN_COARSE_STEP_Q12))
                            eight_positive_gain_q12 <=
                                eight_positive_gain_q12 +
                                EIGHT_GAIN_COARSE_STEP_Q12;
                        else
                            eight_positive_gain_q12 <= EIGHT_GAIN_MAX_Q12;
                    end else if ((eight_positive_peak_with_sample >=
                                  EIGHT_MIN_VALID_PEAK) &&
                                 (eight_positive_peak_with_sample <
                                  EIGHT_RESTART_PEAK_CODE)) begin
                        if (eight_positive_gain_q12 <
                            (EIGHT_GAIN_MAX_Q12 -
                             EIGHT_GAIN_FINE_STEP_Q12))
                            eight_positive_gain_q12 <=
                                eight_positive_gain_q12 +
                                EIGHT_GAIN_FINE_STEP_Q12;
                        else
                            eight_positive_gain_q12 <= EIGHT_GAIN_MAX_Q12;
                    end

                    if (eight_negative_peak_with_sample >
                        (EIGHT_TARGET_PEAK_CODE +
                         EIGHT_COARSE_ERROR_CODE)) begin
                        if (eight_negative_gain_q12 >
                            (EIGHT_GAIN_MIN_Q12 +
                             EIGHT_GAIN_COARSE_STEP_Q12))
                            eight_negative_gain_q12 <=
                                eight_negative_gain_q12 -
                                EIGHT_GAIN_COARSE_STEP_Q12;
                        else
                            eight_negative_gain_q12 <= EIGHT_GAIN_MIN_Q12;
                    end else if (eight_negative_peak_with_sample >
                                 EIGHT_TARGET_PEAK_CODE) begin
                        if (eight_negative_gain_q12 >
                            (EIGHT_GAIN_MIN_Q12 +
                             EIGHT_GAIN_FINE_STEP_Q12))
                            eight_negative_gain_q12 <=
                                eight_negative_gain_q12 -
                                EIGHT_GAIN_FINE_STEP_Q12;
                        else
                            eight_negative_gain_q12 <= EIGHT_GAIN_MIN_Q12;
                    end else if ((eight_negative_peak_with_sample >=
                                  EIGHT_MIN_VALID_PEAK) &&
                                 ((eight_negative_peak_with_sample +
                                   EIGHT_COARSE_ERROR_CODE) <
                                  EIGHT_RESTART_PEAK_CODE)) begin
                        if (eight_negative_gain_q12 <
                            (EIGHT_GAIN_MAX_Q12 -
                             EIGHT_GAIN_COARSE_STEP_Q12))
                            eight_negative_gain_q12 <=
                                eight_negative_gain_q12 +
                                EIGHT_GAIN_COARSE_STEP_Q12;
                        else
                            eight_negative_gain_q12 <= EIGHT_GAIN_MAX_Q12;
                    end else if ((eight_negative_peak_with_sample >=
                                  EIGHT_MIN_VALID_PEAK) &&
                                 (eight_negative_peak_with_sample <
                                  EIGHT_RESTART_PEAK_CODE)) begin
                        if (eight_negative_gain_q12 <
                            (EIGHT_GAIN_MAX_Q12 -
                             EIGHT_GAIN_FINE_STEP_Q12))
                            eight_negative_gain_q12 <=
                                eight_negative_gain_q12 +
                                EIGHT_GAIN_FINE_STEP_Q12;
                        else
                            eight_negative_gain_q12 <= EIGHT_GAIN_MAX_Q12;
                    end
                end else begin
                    eight_peak_window_counter <=
                        eight_peak_window_counter + 1'b1;
                    eight_positive_peak <= eight_positive_peak_with_sample;
                    eight_negative_peak <= eight_negative_peak_with_sample;
                end
            end
        end
    end

    // This register directly drives the BRAM write address. A synchronous
    // reset prevents reset assertion from corrupting an active RAM access.
    always @(negedge clk) begin
        if (!rst_n)
            delay_wr_addr <= {DELAY_ADDR_BITS{1'b0}};
        else
            delay_wr_addr <= delay_wr_addr + 1'b1;
    end

    always @* begin
        case (lissajous_mode)
            MODE_CIRCLE: lissajous_code = circle_code_reg;
            MODE_EIGHT:  lissajous_code = eight_code_reg;
            MODE_AMP:    lissajous_code = circle_code_reg;
            MODE_DIRECT: lissajous_code = direct_trim_code;
            default:     lissajous_code = direct_trim_code;
        endcase
    end

    // Data changes just after the falling edge and is stable for about half a
    // cycle before the externally forwarded DAC clock rises.
    assign da_ch1_data = ~lissajous_code;
    assign da_ch2_data = ~ad_ch1_sample_iob;

    function signed [11:0] saturate_to_12bit;
        input signed [24:0] value;
        begin
            if (value > 25'sd2047)
                saturate_to_12bit = 12'sd2047;
            else if (value < -25'sd2048)
                saturate_to_12bit = -12'sd2048;
            else
                saturate_to_12bit = value[11:0];
        end
    endfunction

    // Absolute Task3 safety boundary.  A 195-code peak on a nominal +/-5 V,
    // 10-bit DAC is about 1.904 V peak (3.81 Vpp), leaving roughly 0.38 of a
    // division at the top and bottom of an eight-division 0.5 V/div display.
    // The adaptive gains are measured before this function and converge until
    // the limiter is inactive, so normal infinity tips remain rounded rather
    // than being permanently flattened by clipping.
    function signed [11:0] clamp_task3_peak;
        input signed [11:0] value;
        begin
            if (value > 12'sd207)
                clamp_task3_peak = 12'sd207;
            else if (value < -12'sd207)
                clamp_task3_peak = -12'sd207;
            else
                clamp_task3_peak = value;
        end
    endfunction

    function signed [11:0] scale_by_amp;
        input signed [11:0] value;
        input [1:0] amp;
        begin
            case (amp)
                2'd0: scale_by_amp = value >>> 2;             // 25%
                2'd1: scale_by_amp = value >>> 1;             // 50%
                2'd2: scale_by_amp = (value + (value <<< 1)) >>> 2; // 75%
                default: scale_by_amp = value;                // 100%
            endcase
        end
    endfunction

    function [9:0] centered_to_code;
        input signed [11:0] centered;
        reg signed [12:0] shifted;
        begin
            shifted = {centered[11], centered} + 13'sd512;
            if (shifted < 13'sd0)
                centered_to_code = 10'd0;
            else if (shifted > 13'sd1023)
                centered_to_code = 10'd1023;
            else
                centered_to_code = shifted[9:0];
        end
    endfunction

endmodule

module task1_phase_calibrator #(
    parameter integer CLK_FREQ_HZ      = 50_000_000,
    parameter integer ENVELOPE_CYCLES  = CLK_FREQ_HZ / 100,
    parameter integer MIN_SIGNAL_RANGE = 24
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        enable_i,
    input  wire [9:0]  ref_sample_i,
    input  wire [9:0]  feedback_sample_i,
    input  wire [31:0] period_cycles_i,
    input  wire        signal_present_i,
    output reg  [15:0] latency_ticks_o,
    output reg         latency_valid_o,
    output reg         locked_o,
    output reg         feedback_inverted_o,
    output reg  [3:0]  hold_reason_o
);

    localparam [15:0] MIN_CANDIDATE_TOLERANCE = 16'd4;
    localparam [31:0] MIN_PERIOD_TOLERANCE = 32'd8;
    localparam signed [23:0] TRACK_ERROR_LIMIT_Q8 = 24'sd1024;
    localparam signed [23:0] TRACK_HYSTERESIS_Q8  = 24'sd192;
    localparam [3:0] REASON_NONE     = 4'h0;
    localparam [3:0] REASON_ACQUIRE  = 4'h1;
    localparam [3:0] REASON_X_LOSS   = 4'h2;
    localparam [3:0] REASON_PERIOD   = 4'h3;
    localparam [3:0] REASON_REF_LOW  = 4'h4;
    localparam [3:0] REASON_FB_LOW   = 4'h5;
    localparam [3:0] REASON_P_CHANGE = 4'h6;
    localparam [3:0] REASON_FB_TO    = 4'h7;
    localparam [3:0] REASON_WINDOW   = 4'h8;
    localparam [3:0] REASON_JITTER   = 4'h9;
    localparam [3:0] REASON_POLARITY = 4'hA;
    localparam [3:0] REASON_OFF      = 4'hB;

    reg [9:0] ref_delay_one;
    reg [9:0] ref_delay_two;
    reg [9:0] feedback_delay_one;
    reg [9:0] feedback_delay_two;
    reg [9:0] ref_sample_registered;
    reg [9:0] feedback_sample_registered;
    reg [1:0] filter_warmup;

    reg [31:0] envelope_counter;
    reg [9:0] ref_envelope_min;
    reg [9:0] ref_envelope_max;
    reg [9:0] feedback_envelope_min;
    reg [9:0] feedback_envelope_max;
    reg [9:0] ref_low_threshold;
    reg [9:0] ref_high_threshold;
    reg [9:0] feedback_low_threshold;
    reg [9:0] feedback_high_threshold;
    reg       ref_signal_valid;
    reg       feedback_signal_valid;

    reg       ref_crossing_armed;
    reg       feedback_rising_armed;
    reg       feedback_falling_armed;
    reg       reference_seen;
    reg [31:0] reference_age;
    reg [31:0] feedback_age;
    reg [31:0] tracked_period;
    reg [15:0] previous_candidate;
    reg [2:0]  measurement_count;
    reg [19:0] measurement_sum;
    reg        measurement_inverted;
    reg [2:0]  polarity_mismatch_count;
    reg signed [23:0] latency_estimate_q8;
    reg        recent_feedback_valid;
    reg        recent_feedback_inverted;
    reg [15:0] recent_feedback_age;

    wire [9:0] ref_pair_min =
        (ref_sample_registered < ref_delay_one) ?
        ref_sample_registered : ref_delay_one;
    wire [9:0] ref_pair_max =
        (ref_sample_registered > ref_delay_one) ?
        ref_sample_registered : ref_delay_one;
    wire [9:0] filtered_ref =
        (ref_delay_two < ref_pair_min) ? ref_pair_min :
        ((ref_delay_two > ref_pair_max) ? ref_pair_max : ref_delay_two);

    wire [9:0] feedback_pair_min =
        (feedback_sample_registered < feedback_delay_one) ?
        feedback_sample_registered : feedback_delay_one;
    wire [9:0] feedback_pair_max =
        (feedback_sample_registered > feedback_delay_one) ?
        feedback_sample_registered : feedback_delay_one;
    wire [9:0] filtered_feedback =
        (feedback_delay_two < feedback_pair_min) ? feedback_pair_min :
        ((feedback_delay_two > feedback_pair_max) ?
         feedback_pair_max : feedback_delay_two);

    wire [9:0] ref_min_with_sample =
        (filtered_ref < ref_envelope_min) ? filtered_ref : ref_envelope_min;
    wire [9:0] ref_max_with_sample =
        (filtered_ref > ref_envelope_max) ? filtered_ref : ref_envelope_max;
    wire [10:0] ref_range =
        {1'b0, ref_max_with_sample} - {1'b0, ref_min_with_sample};
    wire [12:0] ref_range_times_three = ref_range * 3'd3;
    wire [13:0] ref_range_times_five = ref_range * 3'd5;

    wire [9:0] feedback_min_with_sample =
        (filtered_feedback < feedback_envelope_min) ?
        filtered_feedback : feedback_envelope_min;
    wire [9:0] feedback_max_with_sample =
        (filtered_feedback > feedback_envelope_max) ?
        filtered_feedback : feedback_envelope_max;
    wire [10:0] feedback_range =
        {1'b0, feedback_max_with_sample} -
        {1'b0, feedback_min_with_sample};
    wire [12:0] feedback_range_times_three = feedback_range * 3'd3;
    wire [13:0] feedback_range_times_five = feedback_range * 3'd5;

    wire ref_crossing = ref_signal_valid && ref_crossing_armed &&
                        filtered_ref >= ref_high_threshold;
    wire feedback_rising_crossing = feedback_signal_valid &&
                                    feedback_rising_armed &&
                                    filtered_feedback >=
                                    feedback_high_threshold;
    wire feedback_falling_crossing = feedback_signal_valid &&
                                     feedback_falling_armed &&
                                     filtered_feedback <=
                                     feedback_low_threshold;
    // Either edge may represent the in-phase point because some AD/DA analog
    // adapters invert one channel. The P/4 acceptance window below selects
    // only the edge corresponding to the reference rising edge.
    wire feedback_edge = feedback_rising_crossing ||
                         feedback_falling_crossing;
    wire feedback_candidate_inverted = feedback_falling_crossing;

    wire period_valid = period_cycles_i >= 32'd64 &&
                        period_cycles_i <= 32'd65535;
    wire [31:0] period_delta =
        (period_cycles_i >= tracked_period) ?
        (period_cycles_i - tracked_period) :
        (tracked_period - period_cycles_i);
    // reference_age is cleared on the reference crossing edge and starts
    // incrementing on the following edge. Add the current edge so a feedback
    // crossing one clock later is measured as one clock, not zero.
    wire [31:0] feedback_candidate =
        ref_crossing ? 32'd0 : (reference_age + 1'b1);
    // A fixed tick tolerance is too strict at low frequency: small ADC-level
    // threshold changes can move a 1 kHz sine crossing by tens of 50 MHz
    // clocks. Keep the high-frequency floor, then allow about 0.2% of one
    // period so calibration remains stable without sacrificing phase accuracy.
    wire [15:0] scaled_candidate_tolerance =
        period_cycles_i[15:0] >> 9;
    wire [15:0] candidate_tolerance =
        (scaled_candidate_tolerance < MIN_CANDIDATE_TOLERANCE) ?
        MIN_CANDIDATE_TOLERANCE : scaled_candidate_tolerance;
    wire candidate_valid =
        feedback_candidate < (period_cycles_i >> 2);
    wire reference_available = reference_seen || ref_crossing;
    wire trailing_candidate_event = feedback_edge &&
                                    reference_available &&
                                    candidate_valid;
    // Around zero phase, independent ADC thresholds can move AD2 a few clocks
    // ahead of AD1. Remember that edge and fold a small lead into zero instead
    // of waiting almost a full period and eventually entering HOLD.
    wire leading_candidate_event = ref_crossing && !feedback_edge &&
                                   recent_feedback_valid &&
                                   recent_feedback_age < candidate_tolerance;
    wire phase_candidate_event = trailing_candidate_event ||
                                 leading_candidate_event;
    wire [31:0] selected_candidate =
        leading_candidate_event ? 32'd0 : feedback_candidate;
    wire selected_candidate_inverted =
        leading_candidate_event ? recent_feedback_inverted :
                                  feedback_candidate_inverted;
    wire [15:0] candidate_difference =
        (selected_candidate[15:0] >= previous_candidate) ?
        (selected_candidate[15:0] - previous_candidate) :
        (previous_candidate - selected_candidate[15:0]);
    wire [32:0] average_sum =
        {13'd0, measurement_sum} + {1'b0, selected_candidate} + 33'd4;
    wire [15:0] average_candidate = average_sum[18:3];
    wire signed [23:0] feedback_candidate_q8 =
        $signed({selected_candidate[15:0], 8'b0});
    wire signed [23:0] tracking_error_q8 =
        feedback_candidate_q8 - latency_estimate_q8;
    wire signed [23:0] tracking_error_clipped_q8 =
        (tracking_error_q8 > TRACK_ERROR_LIMIT_Q8) ?
        TRACK_ERROR_LIMIT_Q8 :
        ((tracking_error_q8 < -TRACK_ERROR_LIMIT_Q8) ?
         -TRACK_ERROR_LIMIT_Q8 : tracking_error_q8);
    wire signed [23:0] latency_estimate_next_q8 =
        latency_estimate_q8 + (tracking_error_clipped_q8 >>> 3);
    wire signed [23:0] latency_output_q8 =
        $signed({latency_ticks_o, 8'b0});
    wire signed [23:0] latency_upper_threshold_q8 =
        latency_output_q8 + TRACK_HYSTERESIS_Q8;
    wire signed [23:0] latency_lower_threshold_q8 =
        latency_output_q8 - TRACK_HYSTERESIS_Q8;
    wire [15:0] maximum_tracking_latency =
        (period_cycles_i >> 2) - 1'b1;
    wire [31:0] feedback_timeout = period_cycles_i << 2;
    wire [31:0] scaled_period_tolerance = period_cycles_i >> 9;
    wire [31:0] period_change_tolerance =
        (scaled_period_tolerance < MIN_PERIOD_TOLERANCE) ?
        MIN_PERIOD_TOLERANCE : scaled_period_tolerance;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ref_delay_one            <= 10'd512;
            ref_delay_two            <= 10'd512;
            feedback_delay_one       <= 10'd512;
            feedback_delay_two       <= 10'd512;
            ref_sample_registered    <= 10'd512;
            feedback_sample_registered <= 10'd512;
            filter_warmup            <= 2'd0;
            envelope_counter         <= 32'd0;
            ref_envelope_min         <= 10'd1023;
            ref_envelope_max         <= 10'd0;
            feedback_envelope_min    <= 10'd1023;
            feedback_envelope_max    <= 10'd0;
            ref_low_threshold        <= 10'd496;
            ref_high_threshold       <= 10'd528;
            feedback_low_threshold   <= 10'd496;
            feedback_high_threshold  <= 10'd528;
            ref_signal_valid         <= 1'b0;
            feedback_signal_valid    <= 1'b0;
        end else begin
            // AD samples arrive from falling-edge IOB registers. Staging them
            // here leaves the crossing detector a full 20 ns clock period.
            ref_sample_registered <= ref_sample_i;
            feedback_sample_registered <= feedback_sample_i;
            ref_delay_one      <= ref_sample_registered;
            ref_delay_two      <= ref_delay_one;
            feedback_delay_one <= feedback_sample_registered;
            feedback_delay_two <= feedback_delay_one;

            if (!enable_i) begin
                filter_warmup         <= 2'd0;
                envelope_counter      <= 32'd0;
                ref_envelope_min      <= 10'd1023;
                ref_envelope_max      <= 10'd0;
                feedback_envelope_min <= 10'd1023;
                feedback_envelope_max <= 10'd0;
                ref_signal_valid      <= 1'b0;
                feedback_signal_valid <= 1'b0;
            end else if (filter_warmup != 2'd3) begin
                filter_warmup         <= filter_warmup + 1'b1;
                envelope_counter      <= 32'd0;
                ref_envelope_min      <= 10'd1023;
                ref_envelope_max      <= 10'd0;
                feedback_envelope_min <= 10'd1023;
                feedback_envelope_max <= 10'd0;
                ref_signal_valid      <= 1'b0;
                feedback_signal_valid <= 1'b0;
            end else if (envelope_counter >= ENVELOPE_CYCLES - 1) begin
                envelope_counter      <= 32'd0;
                ref_envelope_min      <= filtered_ref;
                ref_envelope_max      <= filtered_ref;
                feedback_envelope_min <= filtered_feedback;
                feedback_envelope_max <= filtered_feedback;

                if (ref_range >= MIN_SIGNAL_RANGE) begin
                    ref_low_threshold <= ref_min_with_sample +
                                         (ref_range_times_three >> 3);
                    ref_high_threshold <= ref_min_with_sample +
                                          (ref_range_times_five >> 3);
                    ref_signal_valid <= 1'b1;
                end else begin
                    ref_signal_valid <= 1'b0;
                end

                if (feedback_range >= MIN_SIGNAL_RANGE) begin
                    feedback_low_threshold <= feedback_min_with_sample +
                        (feedback_range_times_three >> 3);
                    feedback_high_threshold <= feedback_min_with_sample +
                        (feedback_range_times_five >> 3);
                    feedback_signal_valid <= 1'b1;
                end else begin
                    feedback_signal_valid <= 1'b0;
                end
            end else begin
                envelope_counter <= envelope_counter + 1'b1;
                if (filtered_ref < ref_envelope_min)
                    ref_envelope_min <= filtered_ref;
                if (filtered_ref > ref_envelope_max)
                    ref_envelope_max <= filtered_ref;
                if (filtered_feedback < feedback_envelope_min)
                    feedback_envelope_min <= filtered_feedback;
                if (filtered_feedback > feedback_envelope_max)
                    feedback_envelope_max <= filtered_feedback;
            end
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            latency_ticks_o          <= 16'd0;
            latency_valid_o          <= 1'b0;
            locked_o                 <= 1'b0;
            feedback_inverted_o      <= 1'b0;
            ref_crossing_armed       <= 1'b0;
            feedback_rising_armed    <= 1'b0;
            feedback_falling_armed   <= 1'b0;
            reference_seen           <= 1'b0;
            reference_age            <= 32'd0;
            feedback_age             <= 32'd0;
            tracked_period           <= 32'd0;
            previous_candidate       <= 16'd0;
            measurement_count        <= 3'd0;
            measurement_sum          <= 20'd0;
            measurement_inverted     <= 1'b0;
            polarity_mismatch_count  <= 3'd0;
            latency_estimate_q8      <= 24'sd0;
            recent_feedback_valid    <= 1'b0;
            recent_feedback_inverted <= 1'b0;
            recent_feedback_age      <= 16'd0;
            hold_reason_o            <= REASON_ACQUIRE;
        end else if (!enable_i || !signal_present_i || !period_valid ||
                     !ref_signal_valid || !feedback_signal_valid) begin
            locked_o                <= 1'b0;
            ref_crossing_armed      <= 1'b0;
            feedback_rising_armed   <= 1'b0;
            feedback_falling_armed  <= 1'b0;
            reference_seen         <= 1'b0;
            reference_age          <= 32'd0;
            feedback_age           <= 32'd0;
            tracked_period         <= period_cycles_i;
            measurement_count      <= 3'd0;
            measurement_sum        <= 20'd0;
            polarity_mismatch_count <= 3'd0;
            recent_feedback_valid  <= 1'b0;
            recent_feedback_age    <= 16'd0;
            if (!enable_i)
                hold_reason_o <= REASON_OFF;
            else if (!signal_present_i)
                hold_reason_o <= REASON_X_LOSS;
            else if (!period_valid)
                hold_reason_o <= REASON_PERIOD;
            else if (!ref_signal_valid)
                hold_reason_o <= REASON_REF_LOW;
            else
                hold_reason_o <= REASON_FB_LOW;
        end else if (period_delta > period_change_tolerance) begin
            locked_o                <= 1'b0;
            ref_crossing_armed      <= 1'b0;
            feedback_rising_armed   <= 1'b0;
            feedback_falling_armed  <= 1'b0;
            reference_seen          <= 1'b0;
            reference_age           <= 32'd0;
            feedback_age            <= 32'd0;
            tracked_period          <= period_cycles_i;
            measurement_count       <= 3'd0;
            measurement_sum         <= 20'd0;
            polarity_mismatch_count <= 3'd0;
            recent_feedback_valid   <= 1'b0;
            recent_feedback_age     <= 16'd0;
            hold_reason_o           <= REASON_P_CHANGE;
        end else begin
            tracked_period <= period_cycles_i;

            if (filtered_ref <= ref_low_threshold)
                ref_crossing_armed <= 1'b1;
            else if (ref_crossing)
                ref_crossing_armed <= 1'b0;

            if (filtered_feedback <= feedback_low_threshold)
                feedback_rising_armed <= 1'b1;
            else if (feedback_rising_crossing)
                feedback_rising_armed <= 1'b0;

            if (filtered_feedback >= feedback_high_threshold)
                feedback_falling_armed <= 1'b1;
            else if (feedback_falling_crossing)
                feedback_falling_armed <= 1'b0;

            if (ref_crossing) begin
                reference_seen <= 1'b1;
                reference_age  <= 32'd0;
            end else if (reference_seen &&
                         reference_age != 32'hffff_ffff) begin
                reference_age <= reference_age + 1'b1;
            end

            if (feedback_edge) begin
                recent_feedback_valid <= 1'b1;
                recent_feedback_inverted <= feedback_candidate_inverted;
                recent_feedback_age <= 16'd0;
            end else if (recent_feedback_valid &&
                         recent_feedback_age != 16'hffff) begin
                recent_feedback_age <= recent_feedback_age + 1'b1;
            end

            if (feedback_edge && reference_available && !candidate_valid &&
                !locked_o)
                hold_reason_o <= REASON_WINDOW;

            if (phase_candidate_event) begin
                feedback_age <= 32'd0;
                // Consume at most one AD2 candidate for this AD1 period.
                reference_seen <= 1'b0;
                recent_feedback_valid <= 1'b0;
                previous_candidate <= selected_candidate[15:0];
                if (latency_valid_o && locked_o) begin
                    if (selected_candidate_inverted ==
                        feedback_inverted_o) begin
                        // Track only the edge polarity used for the lock. This
                        // prevents a noisy opposite edge from moving the tap.
                        latency_estimate_q8 <= latency_estimate_next_q8;
                        if (latency_estimate_next_q8 >=
                            latency_upper_threshold_q8 &&
                            latency_ticks_o < maximum_tracking_latency)
                            latency_ticks_o <= latency_ticks_o + 1'b1;
                        else if (latency_estimate_next_q8 <=
                                 latency_lower_threshold_q8 &&
                                 latency_ticks_o != 16'd0)
                            latency_ticks_o <= latency_ticks_o - 1'b1;
                        locked_o <= 1'b1;
                        measurement_count <= 3'd0;
                        measurement_sum <= 20'd0;
                        polarity_mismatch_count <= 3'd0;
                        hold_reason_o <= REASON_NONE;
                    end else begin
                        // Ignore an isolated opposite edge. A real polarity
                        // change must repeat for four reference periods.
                        if (polarity_mismatch_count == 3'd3) begin
                            locked_o <= 1'b0;
                            measurement_count <= 3'd1;
                            measurement_sum <= selected_candidate[19:0];
                            measurement_inverted <=
                                selected_candidate_inverted;
                            polarity_mismatch_count <= 3'd0;
                            hold_reason_o <= REASON_POLARITY;
                        end else begin
                            locked_o <= 1'b1;
                            measurement_count <= 3'd0;
                            measurement_sum <= 20'd0;
                            polarity_mismatch_count <=
                                polarity_mismatch_count + 1'b1;
                        end
                    end
                end else if (measurement_count == 3'd0) begin
                    measurement_count <= 3'd1;
                    measurement_sum <= selected_candidate[19:0];
                    measurement_inverted <= selected_candidate_inverted;
                    polarity_mismatch_count <= 3'd0;
                    hold_reason_o <= REASON_ACQUIRE;
                end else if (candidate_difference <=
                             candidate_tolerance &&
                             selected_candidate_inverted ==
                             measurement_inverted) begin
                    if (measurement_count == 3'd7) begin
                        latency_ticks_o <= average_candidate;
                        latency_valid_o <= 1'b1;
                        locked_o <= 1'b1;
                        feedback_inverted_o <= measurement_inverted;
                        measurement_count <= 3'd0;
                        measurement_sum <= 20'd0;
                        polarity_mismatch_count <= 3'd0;
                        latency_estimate_q8 <=
                            $signed({average_candidate, 8'b0});
                        hold_reason_o <= REASON_NONE;
                    end else begin
                        measurement_count <= measurement_count + 1'b1;
                        measurement_sum <= measurement_sum +
                                           selected_candidate[19:0];
                        hold_reason_o <= REASON_ACQUIRE;
                    end
                end else begin
                    locked_o <= 1'b0;
                    measurement_count <= 3'd1;
                    measurement_sum <= selected_candidate[19:0];
                    measurement_inverted <= selected_candidate_inverted;
                    polarity_mismatch_count <= 3'd0;
                    hold_reason_o <= REASON_JITTER;
                end
            end else if (feedback_age >= feedback_timeout - 1'b1) begin
                locked_o <= 1'b0;
                feedback_age <= 32'd0;
                measurement_count <= 3'd0;
                measurement_sum <= 20'd0;
                polarity_mismatch_count <= 3'd0;
                hold_reason_o <= REASON_FB_TO;
            end else begin
                feedback_age <= feedback_age + 1'b1;
            end
        end
    end

endmodule
