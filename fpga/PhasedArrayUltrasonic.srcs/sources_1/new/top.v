`timescale 1ns / 1ps

module top_ad_da_uart #(
    parameter integer CLK_FREQ_HZ           = 50_000_000,
    parameter integer BAUD_RATE             = 115200,
    parameter integer FREQ_GATE_CYCLES      = CLK_FREQ_HZ,
    parameter integer FRAME_INTERVAL_CYCLES = CLK_FREQ_HZ / 25,
    parameter integer ZERO_WAIT_CYCLES      = CLK_FREQ_HZ / 25
) (
    input  wire       clk_50m,
    input  wire       task5_dds_10khz_n,
    input  wire       task5_width_100us_n,
    input  wire       task5_width_500us_n,
    input  wire       task5_width_2000us_n,

    input  wire [9:0] ad_ch1_data,
    output wire       ad_clk1,
    output wire       ad_oe1,
    input  wire [9:0] ad_ch2_data,
    output wire       ad_clk2,
    output wire       ad_oe2,

    output wire [9:0] da_ch1_data,
    output wire       da_clk1,
    output wire [9:0] da_ch2_data,
    output wire       da_clk2,

    input  wire       uart_rx,
    output wire       uart_tx,
    output wire [3:0] led
);

    wire [9:0] ad_ch1_sample;
    wire [9:0] ad_ch2_sample;

    wire [31:0] frequency_hz;
    wire [31:0] last_period_cycles;
    wire [31:0] adaptive_sample_div;
    wire        signal_present;
    wire        gate_toggle;
    wire        crossing_pulse;

    wire          frame_valid;
    wire          frame_done;
    wire          frame_busy;
    wire [31:0]   frame_frequency_hz;
    wire [31:0]   frame_sample_div;
    wire [31:0]   frame_period_cycles;
    wire [7:0]    frame_flags;
    wire signed [31:0] frame_phase_delta_ticks;
    wire [31:0]   frame_applied_delay_ticks;
    wire [1815:0] frame_samples;
    wire [1:0]    lissajous_mode;
    wire signed [7:0] lissajous_phase_trim;
    wire [1:0]    lissajous_amplitude_index;
    wire [7:0]    lissajous_control_sequence;
    wire          lissajous_control_activity;
    wire [9:0]    manual_da_ch1_data;
    wire [9:0]    manual_da_ch2_data;
    wire          auto_enable;
    wire [1:0]    auto_kind;
    wire [1:0]    auto_probe_width;
    wire          auto_dual_offset_7ms;
    wire [1:0]    auto_target_shape;
    wire [7:0]    auto_target_amplitude;
    wire [7:0]    auto_target_phase;
    wire [31:0]   auto_target_tuning_word;
    wire [7:0]    auto_sequence;
    wire          auto_command_toggle;
    wire [9:0]    auto_dac_code;
    wire [31:0]   auto_standby_width_cycles;
    wire [1:0]    auto_standby_width_index;
    wire          manual_dds_10khz_enable;
    wire          phase_calibrated;
    wire          phase_locked;
    wire signed [31:0] phase_delta_ticks;
    wire [31:0]   applied_delay_ticks;
    wire          phase_feedback_inverted;
    wire [3:0]    phase_hold_reason;
    wire [7:0]    uart_rx_data;
    wire          uart_rx_valid;
    wire [7:0]    legacy_uart_data;
    wire          legacy_uart_valid;
    wire [7:0]    task5_uart_data;
    wire          task5_uart_valid;
    wire          task5_reply_request;
    wire [7:0]    task5_reply_flags;
    wire [7:0]    task5_reply_sequence;
    wire [7:0]    task5_reply_opcode;
    wire [63:0]   task5_reply_payload;

    // K4 is a functional key, so configuration supplies the only reset.
    // Release all internal resets after 16 stable 50 MHz clocks.
    reg [15:0] power_on_reset_shift = 16'b0;
    wire core_rst_n = power_on_reset_shift[15];

    always @(posedge clk_50m)
        power_on_reset_shift <= {power_on_reset_shift[14:0], 1'b1};

    assign ad_oe1 = 1'b0;
    assign ad_oe2 = 1'b0;

    // Decode the physical UART once, then route complete frames to the
    // legacy Task1-4 and CRC-protected Task5 parsers independently.
    uart_rx #(
        .CLK_FREQ_HZ (CLK_FREQ_HZ),
        .BAUD_RATE   (BAUD_RATE)
    ) u_uart_rx (
        .clk        (clk_50m),
        .rst_n      (core_rst_n),
        .rx         (uart_rx),
        .data_out   (uart_rx_data),
        .data_valid (uart_rx_valid)
    );

    uart_frame_dispatch #(
        .CLK_FREQ_HZ (CLK_FREQ_HZ)
    ) u_uart_frame_dispatch (
        .clk            (clk_50m),
        .rst_n          (core_rst_n),
        .rx_data_i      (uart_rx_data),
        .rx_valid_i     (uart_rx_valid),
        .legacy_data_o  (legacy_uart_data),
        .legacy_valid_o (legacy_uart_valid),
        .task5_data_o   (task5_uart_data),
        .task5_valid_o  (task5_uart_valid)
    );

    // Four source-synchronous clocks are forwarded in phase with clk_50m.
    ODDR #(
        .DDR_CLK_EDGE ("SAME_EDGE"),
        .INIT         (1'b0),
        .SRTYPE       ("ASYNC")
    ) u_ad_clk1_oddr (
        .Q  (ad_clk1),
        .C  (clk_50m),
        .CE (1'b1),
        .D1 (1'b1),
        .D2 (1'b0),
        .R  (~core_rst_n),
        .S  (1'b0)
    );

    ODDR #(
        .DDR_CLK_EDGE ("SAME_EDGE"),
        .INIT         (1'b0),
        .SRTYPE       ("ASYNC")
    ) u_ad_clk2_oddr (
        .Q  (ad_clk2),
        .C  (clk_50m),
        .CE (1'b1),
        .D1 (1'b1),
        .D2 (1'b0),
        .R  (~core_rst_n),
        .S  (1'b0)
    );

    ODDR #(
        .DDR_CLK_EDGE ("SAME_EDGE"),
        .INIT         (1'b0),
        .SRTYPE       ("ASYNC")
    ) u_da_clk1_oddr (
        .Q  (da_clk1),
        .C  (clk_50m),
        .CE (1'b1),
        .D1 (1'b1),
        .D2 (1'b0),
        .R  (~core_rst_n),
        .S  (1'b0)
    );

    ODDR #(
        .DDR_CLK_EDGE ("SAME_EDGE"),
        .INIT         (1'b0),
        .SRTYPE       ("ASYNC")
    ) u_da_clk2_oddr (
        .Q  (da_clk2),
        .C  (clk_50m),
        .CE (1'b1),
        .D1 (1'b1),
        .D2 (1'b0),
        .R  (~core_rst_n),
        .S  (1'b0)
    );

    adda_data_path #(
        .CLK_FREQ_HZ (CLK_FREQ_HZ)
    ) u_adda_data_path (
        .clk           (clk_50m),
        .rst_n         (core_rst_n),
        .ad_ch1_data   (ad_ch1_data),
        .ad_ch2_data   (ad_ch2_data),
        .lissajous_mode(lissajous_mode),
        .phase_trim    (lissajous_phase_trim),
        .amplitude_index(lissajous_amplitude_index),
        .period_cycles (last_period_cycles),
        .signal_present(signal_present),
        .ad_ch1_sample (ad_ch1_sample),
        .ad_ch2_sample (ad_ch2_sample),
        .da_ch1_data   (manual_da_ch1_data),
        .da_ch2_data   (manual_da_ch2_data),
        .phase_calibrated_o(phase_calibrated),
        .phase_locked_o(phase_locked),
        .phase_delta_ticks_o(phase_delta_ticks),
        .applied_delay_ticks_o(applied_delay_ticks),
        .phase_feedback_inverted_o(phase_feedback_inverted),
        .phase_reason_o(phase_hold_reason)
    );

    lissajous_auto_uart_cmd u_lissajous_auto_uart_cmd (
        .clk                    (clk_50m),
        .rst_n                  (core_rst_n),
        .rx_data_i              (task5_uart_data),
        .rx_valid_i             (task5_uart_valid),
        .manual_dds_active_i    (manual_dds_10khz_enable),
        .auto_enable_o          (auto_enable),
        .auto_kind_o            (auto_kind),
        .probe_width_o          (auto_probe_width),
        .dual_offset_7ms_o      (auto_dual_offset_7ms),
        .target_shape_o         (auto_target_shape),
        .target_amplitude_o     (auto_target_amplitude),
        .target_phase_o         (auto_target_phase),
        .target_tuning_word_o   (auto_target_tuning_word),
        .sequence_o             (auto_sequence),
        .command_toggle_o       (auto_command_toggle),
        .reply_request_o        (task5_reply_request),
        .reply_flags_o          (task5_reply_flags),
        .reply_sequence_o       (task5_reply_sequence),
        .reply_opcode_o         (task5_reply_opcode),
        .reply_payload_o        (task5_reply_payload)
    );

    lissajous_auto_wave #(
        .CLK_FREQ_HZ (CLK_FREQ_HZ)
    ) u_lissajous_auto_wave (
        .clk                    (clk_50m),
        .rst_n                  (core_rst_n),
        .manual_dds_10khz_n_i   (task5_dds_10khz_n),
        .standby_width_100us_n_i (task5_width_100us_n),
        .standby_width_500us_n_i (task5_width_500us_n),
        .standby_width_2000us_n_i(task5_width_2000us_n),
        .auto_enable_i          (auto_enable),
        .auto_kind_i            (auto_kind),
        .probe_width_i          (auto_probe_width),
        .dual_offset_7ms_i      (auto_dual_offset_7ms),
        .target_shape_i         (auto_target_shape),
        .target_amplitude_i     (auto_target_amplitude),
        .target_phase_i         (auto_target_phase),
        .target_tuning_word_i   (auto_target_tuning_word),
        .command_toggle_i       (auto_command_toggle),
        .standby_width_cycles_o (auto_standby_width_cycles),
        .standby_width_index_o  (auto_standby_width_index),
        .manual_dds_10khz_enable_o(manual_dds_10khz_enable),
        .dac_code_o             (auto_dac_code)
    );

    // Tasks1-4 use the automatically phase-corrected waveform on DA1. DA2 is
    // the uncorrected AD1 pass-through used by the AD2 analog feedback loop.
    // Task5 remains independent and takes over DA1 only.
    assign da_ch1_data = (auto_enable || manual_dds_10khz_enable) ?
                         ~auto_dac_code : manual_da_ch1_data;
    assign da_ch2_data = manual_da_ch2_data;

    lissajous_uart_cmd #(
        .CLK_FREQ_HZ (CLK_FREQ_HZ),
        .BAUD_RATE   (BAUD_RATE)
    ) u_lissajous_uart_cmd (
        .clk            (clk_50m),
        .rst_n          (core_rst_n),
        .rx_data_i      (legacy_uart_data),
        .rx_valid_i     (legacy_uart_valid),
        .mode_o         (lissajous_mode),
        .phase_trim_o   (lissajous_phase_trim),
        .amplitude_o    (lissajous_amplitude_index),
        .sequence_o     (lissajous_control_sequence),
        .activity_toggle_o(lissajous_control_activity)
    );

    adc_monitor_capture #(
        .CLK_FREQ_HZ           (CLK_FREQ_HZ),
        .GATE_CYCLES           (FREQ_GATE_CYCLES),
        .FRAME_INTERVAL_CYCLES (FRAME_INTERVAL_CYCLES),
        .ZERO_WAIT_CYCLES      (ZERO_WAIT_CYCLES),
        .LOW_THRESHOLD         (496),
        .HIGH_THRESHOLD        (528)
    ) u_monitor_capture (
        .clk                (clk_50m),
        .rst_n              (core_rst_n),
        .sample_data        (ad_ch1_sample),
        .frame_done         (frame_done),
        .phase_delta_ticks_i(phase_delta_ticks),
        .applied_delay_ticks_i(applied_delay_ticks),
        .phase_valid_i      (phase_calibrated),
        .phase_locked_i     (phase_locked),
        .feedback_inverted_i(phase_feedback_inverted),
        .phase_reason_i     (phase_hold_reason),
        .frequency_hz       (frequency_hz),
        .last_period_cycles (last_period_cycles),
        .adaptive_sample_div(adaptive_sample_div),
        .signal_present     (signal_present),
        .gate_toggle        (gate_toggle),
        .crossing_pulse     (crossing_pulse),
        .frame_valid        (frame_valid),
        .frame_frequency_hz (frame_frequency_hz),
        .frame_sample_div   (frame_sample_div),
        .frame_period_cycles(frame_period_cycles),
        .frame_flags        (frame_flags),
        .frame_phase_delta_ticks(frame_phase_delta_ticks),
        .frame_applied_delay_ticks(frame_applied_delay_ticks),
        .frame_samples      (frame_samples)
    );

    wave_uart_frame_tx #(
        .CLK_FREQ_HZ (CLK_FREQ_HZ),
        .BAUD_RATE   (BAUD_RATE)
    ) u_frame_tx (
        .clk               (clk_50m),
        .rst_n             (core_rst_n),
        .frame_valid       (frame_valid),
        .frame_frequency_hz(frame_frequency_hz),
        .frame_sample_div  (frame_sample_div),
        .frame_period_cycles(frame_period_cycles),
        .frame_flags       (frame_flags),
        .frame_phase_delta_ticks(frame_phase_delta_ticks),
        .frame_applied_delay_ticks(frame_applied_delay_ticks),
        .frame_samples     (frame_samples),
        .task5_reply_valid (task5_reply_request),
        .task5_reply_flags (task5_reply_flags),
        .task5_reply_sequence(task5_reply_sequence),
        .task5_reply_opcode(task5_reply_opcode),
        .task5_reply_payload(task5_reply_payload),
        .uart_tx_o         (uart_tx),
        .frame_done        (frame_done),
        .frame_busy        (frame_busy),
        .debug_byte_valid  (),
        .debug_byte        (),
        .debug_byte_index  ()
    );

    // The four board LEDs are active low. During Task5 standby, D6/D7/D8
    // provide one-hot feedback for the fixed 0.1/0.5/2 ms duration. Otherwise
    // retain the existing Tasks1-4 telemetry indications.
    wire task5_standby_active =
        !manual_dds_10khz_enable && auto_enable &&
        auto_kind == 2'd3;
    assign led[0] = manual_dds_10khz_enable ? 1'b1 :
                    task5_standby_active ?
                    ~(auto_standby_width_index == 2'd0) : ~signal_present;
    assign led[1] = manual_dds_10khz_enable ? 1'b1 :
                    task5_standby_active ?
                    ~(auto_standby_width_index == 2'd1) : ~frame_busy;
    assign led[2] = manual_dds_10khz_enable ? 1'b1 :
                    task5_standby_active ?
                    ~(auto_standby_width_index == 2'd2) :
                    ~lissajous_control_activity;
    assign led[3] = manual_dds_10khz_enable ? 1'b0 :
                    (task5_standby_active ? 1'b1 : ~phase_locked);

endmodule
