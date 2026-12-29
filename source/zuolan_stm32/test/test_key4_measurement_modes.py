"""检查G题直连AD1、多档拟合、按键、调度和显示契约。"""

from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]


if __name__ == "__main__":
    project = ROOT / "zuolan_stm32"
    key = (project / "MY_Hardware_Drivers/Src/key_app.c").read_text(
        encoding="utf-8")
    app = (project / "MY_APP/g_question1.c").read_text(encoding="utf-8")
    header = (project / "MY_APP/g_question1.h").read_text(encoding="utf-8")
    fft_header = (project / "MY_Algorithms/Inc/my_fft.h").read_text(
        encoding="utf-8")
    fft_source = (project / "MY_Algorithms/Src/my_fft.c").read_text(
        encoding="utf-8")
    filter_header = (project / "MY_Algorithms/Inc/my_filter.h").read_text(
        encoding="utf-8")
    filter_source = (project / "MY_Algorithms/Src/my_filter.c").read_text(
        encoding="utf-8")
    scheduler = (project / "MY_APP/scheduler.c").read_text(encoding="utf-8")
    key_header = (project / "MY_Hardware_Drivers/Inc/key_app.h").read_text(
        encoding="utf-8")
    interrupts = (project / "Core/Src/stm32f4xx_it.c").read_text(
        encoding="utf-8")
    usart = (project / "Core/Src/usart.c").read_text(encoding="utf-8")
    keil = (project / "MDK-ARM/zuolan_STM32.uvprojx").read_text(
        encoding="utf-8")

    assert "key_select_question1" in key
    assert "key_select_question2" in key
    assert "key_select_question3" in key
    assert "GQ1_SelectQuestion(1U)" in key
    assert "GQ1_SelectQuestion(2U)" in key
    assert "GQ1_SelectQuestion(3U)" in key
    assert "GQ1_RequestMeasurement" in key
    assert "KEY_DEBOUNCE_SAMPLES 3U" in key
    assert "key_event_pending |= pressed_map" in key
    assert "key_map_down = key_event_pending" in key
    assert "void key_scan_tick_1ms(void);" in key_header
    assert "key_scan_tick_1ms();" in interrupts
    assert "GQ1_FREQ_MIN_HZ            10000.0f" in app
    assert "GQ_ACTIVE_QUESTION" not in app
    assert "GQ1_FREQ_MAX_HZ_Q1        200000.0f" in app
    assert "GQ1_FREQ_MAX_HZ_Q23       520000.0f" in app
    assert "GQ1_EDGE_SEARCH_TOLERANCE_BINS       2U" in app
    assert "GQ1_EDGE_SEARCH_TOLERANCE_BINS;" in app
    assert 'return "GQ1"' in app
    assert 'return "GQ2"' in app
    assert 'return "GQ3"' in app
    assert "GQ_COMMON_CAPTURE_CHANNEL          1" in app
    assert "GQ1_FREQ_GRID_HZ             500.0f" in app
    assert "squared_sum += centered * centered" in app
    assert "ad_capture_long_frame(GQ_COMMON_CAPTURE_CHANNEL" in app
    assert "GQ1_SAMPLE_COUNT        AD_LONG_FRAME_SIZE" in app
    assert "calculate_fft_spectrum(fifo_data_long_f, GQ1_SAMPLE_COUNT)" in app
    assert "GQ1_MAX_COMPONENTS                 3U" in app
    assert "minimum_components = (g_active_question == 3U) ? 2U : 1U" in app
    assert "coarse.component_count < minimum_components" in app
    assert "gq_verify_components(&coarse, &accepted) < minimum_components" in app
    assert "coarse.component_count < 2U" not in app
    assert 'GQ1_HMI_STATUS      "t_state"' in app
    assert 'GQ1_HMI_TIME_GRAPH  "s_wave"' in app
    assert 'GQ1_HMI_FFT_GRAPH   "s_fft"' in app
    assert "GQ1_HMI_TIME_GRAPH_ID  1U" in app
    assert "GQ1_HMI_FFT_GRAPH_ID   1U" in app
    assert '"cle %u,0\\xff\\xff\\xff", graph_id' in app
    assert '"addt %u,0,%u\\xff\\xff\\xff"' in app
    assert '"addt %s.id,0,%u\\xff\\xff\\xff"' not in app
    assert 'GQ1_HMI_FFT_LINE1   "t_sp1"' in app
    assert 'GQ1_HMI_RANGE       "t_range"' in app
    assert 'GQ1_HMI_QUESTION    "t_question"' in app
    assert 'GQ1_HMI_FFT_FILTER  "t_filter"' in app
    assert '"FILTER ON" : "FILTER N/A"' in app
    assert "static void gq1_sync_hmi_labels(void)" in app
    assert app.count("gq1_sync_hmi_labels();") >= 2
    assert "#define GQ1_HMI_ENABLED                     1U" in app
    assert "GQ1_HMI_CMD_ENTER      0x01U" in app
    assert "GQ1_HMI_CMD_TIME       0x10U" in app
    assert "GQ1_HMI_CMD_FFT        0x11U" in app
    assert "GQ1_HMI_CMD_CYCLES     0x20U" in app
    assert "GQ1_HMI_CMD_INPUT      0x30U" in app
    assert "GQ1_HMI_CMD_HOLD       0x40U" in app
    assert "GQ1_HMI_CMD_REFRESH    0x50U" in app
    assert "GQ1_HMI_FILTER" not in app
    assert "GQ1_HMI_CMD_FILTER" not in app
    assert "huart3.Init.BaudRate = 9600;" in usart
    assert "GQ1_HMI_STREAM_TIMEOUT_MS         50U" in app
    assert "count,\n                              GQ1_HMI_STREAM_TIMEOUT_MS" in app
    assert "commandReceived3 != 0U" in app
    assert "gq1_handle_hmi_touch();" in app
    assert "static uint8_t g_hmi_entered;" in app
    assert "if (!g_hmi_enabled || !g_hmi_entered)" in app
    assert "if (g_hmi_enabled && g_hmi_entered)" in app
    assert "case GQ1_HMI_CMD_ENTER:" in app
    assert "g_hmi_entered = 0U;" in app
    assert "if (!g_hmi_page_change_pending || !g_hmi_entered)" in app
    assert "!g_hold_enabled" in app
    assert "#define GQ1_SERIAL_GRAPH_ENABLED             0U" in app
    assert "gq1_serial_prefix()" in app
    assert '"%s STATUS,valid=%u,calibrated=%u' in app
    assert '"%s DATA,%u"' in app
    assert '"%s VIEW,SPECTRUM,min_hz=0,max_hz=%.0f' in app
    assert "HAL_Delay" not in app
    assert "{GQ1_Proc, 5, 0}" in scheduler
    assert "GQ1_Init();" in scheduler
    assert "key_scan_init();" in scheduler
    assert "{AD9959_Modulation_State_Update, 5, 0}" not in scheduler
    assert "g_question1.c" in keil
    assert "GQ1_AD1_INPUT_SCALE" in header
    assert "#define GQ_DIRECT_INPUT_SCALE              1.0f" in app
    assert "#define GQ1_RAW_DIAGNOSTICS                 0U" in app
    assert ' RAW,VPP=%.6f,RMS=%.6f,peaks=%u' in app
    assert ' RAW_PEAK,%u,%.1f,%.6f' in app
    assert ' RAW_BAD,%u,%.6f,%.6f,%.6f' in app
    assert ' RAW_BAD_COUNT,%u' in app
    assert '#define GQ1_CALIBRATION_POINT_COUNT 0U' in app
    assert 'display_position = GQ1_GRAPH_POINTS - 1U - position' in app
    assert 'memset(g_graph_data, 5, sizeof(g_graph_data))' not in app
    assert '#define GQ1_HMI_READY_WAIT_MS             50U' in app
    assert 'uint8_t measured_question = g_active_question' in app
    assert 'g_active_question != measured_question' in app
    assert 'gq1_request_hmi_page(GQ1_VIEW_TIME)' in app
    assert 'gq1_request_hmi_page(g_view)' in app
    assert 'gq1_apply_hmi_page();' in app
    assert '#define GQ1_UI_PRIORITY_MS              1200U' in app
    assert 'HAL_GetTick() - g_last_ui_action_tick >=' in app
    assert app.count("gq1_send_hmi_feedback(GQ1_HMI_TEXT_RUNNING);") == 2
    assert "GQ1_HMI_TEXT_HOLD : GQ1_HMI_TEXT_RUNNING" in app
    assert 'if (!gq1_hmi_graph_tx_active())' in app
    assert '#define GQ3_CALIBRATION_POINT_COUNT 5U' in app
    assert "Historical THS3201 + 220 ohm calibration" in app
    assert '{ 10000.0f, 0.605147952f, 0.000057666f}' in app
    assert '{ 50000.0f, 0.603191836f, 0.000456020f}' in app
    assert '{100000.0f, 0.597375464f, 0.000147786f}' in app
    assert '{200000.0f, 0.590765111f, 0.002125237f}' in app
    assert '{350000.0f, 0.597471120f, 0.000258099f}' in app
    assert '{500000.0f, 0.597906381f, 0.000160202f}' in app
    assert 'g_gq3_calibration_table[]' in app
    assert '{ 10000.0f, 0.561051022f,  0.001296569f}' in app
    assert '{ 25000.0f, 0.575775259f, -0.000750337f}' in app
    assert '{150000.0f, 0.551435509f,  0.002623615f}' in app
    assert '{200000.0f, 0.551148714f,  0.002689128f}' in app
    assert '{500000.0f, 0.567274223f,  0.002024246f}' in app
    assert "#define GQ_ACTIVE_CALIBRATION_TABLE" not in app
    assert "{10000.0f, 0.054440300f, -0.000121566f}" not in app
    assert "intercept写表前必须除以2" in app
    assert "GQ1_CALIBRATION_EDGE_TOLERANCE_HZ" in app
    assert "frequency_hz < first_frequency" in app
    assert "frequency_hz > last_frequency" in app
    assert "if (calibrated != NULL) *calibrated = 0U;" in app
    assert "gq1_apply_calibration" in app
    assert "gq1_scale_component" in app
    assert "gq1_probe_missing_harmonic" in app
    assert "harmonic <= GQ_MAX_HARMONIC" in app
    assert "!candidate_available || candidate_v < threshold_v" in app
    assert "use_calibration = result->calibrated" in app
    assert "group_count >= 2U" in app
    assert "group_count > best_count" in app
    assert "group_count == best_count" in app
    assert "#define FFT_LENGTH 4096" in fft_header
    assert "arm_cfft_sR_f32_len4096" in fft_source
    assert "calculate_fft_spectrum(input_data, AD_FIFO_SIZE)" in fft_source
    assert "FFT_ZERO_PADDING_RATIO" in fft_source
    assert "gq3_iir_lowpass_580k" in filter_header
    assert "GQ3_SOS_COUNT 4" in filter_source
    assert "GQ3_WARMUP_PASSES 2" in filter_source
    assert "0.21138999f, 0.02065850f" in filter_source
    assert "0.22841808f, 0.10287559f" in filter_source
    assert "0.26836172f, 0.29573625f" in filter_source
    assert "0.34783489f, 0.67945820f" in filter_source
    assert "if (g_active_question == 3U)" in app
    assert "gq3_filter_capture(g_result.sampling_hz)" in app
    assert "gq3_cancel_sine_tone" in filter_header
    assert "sum_cos_cos * sum_sin_sin" in filter_source
    assert "cosine_v * oscillator_cos - sine_v * oscillator_sin" in filter_source
    assert "gq3_cancel_sine_tone(g_gq3_raw_frame" in app
    assert "mean_v, fifo_data_long_f" in app
    assert "result->calibrated = 0U" in app
    assert "#define GQ_VERIFY_RATE_COUNT                 3U" in app
    assert "#define GQ_VERIFY_FRAME_COUNT                4U" in app
    assert "#define GQ_FINAL_FRAME_COUNT                 4U" in app
    assert "GQ_RATE_K0                          64U" in app
    assert "GQ_RATE_K1                          96U" in app
    assert "GQ_RATE_K2                         128U" in app
    assert "gq_verify_components(&coarse, &accepted)" in app
    assert "gq_final_fit(&accepted, g_diagnostics.selected_k" in app
    assert '"GADC rawMin=%u rawMax=%u span=%u clip=%u' in app
    assert '"GVOTE H%u hits=%u/%u/%u' in app
    assert '"GFIT valid=%u/%u selectedK=%u' in app
    assert '"GDIAG state=ok reason=none elapsed=%lums captures=%u' in app
    assert '"GDATA question=%u signal=%s state=%s reason=%s "' in app
    assert app.count("gq_print_unified_data();") == 2
    assert '"GQ3_RESULT raw_vpp=%.6f' in app
    assert '"GQ3_REJECT method=multirate_model' in app
    assert "Raw-frame graph replaced by the fused harmonic reconstruction" in app
    assert '"GQ3_WAVE frame=%lu,index=%u,raw=%.6f,filt=%.6f' in app

    # 公共接口覆盖示例：GQ1_Proc(); GQ1_SelectQuestion(1U);
    # GQ1_SelectOneCycle();
    # GQ1_SelectThreeCycles(); GQ1_ToggleView(); GQ1_RequestMeasurement();
    print("G question ua/ub/ub+uJ measurement contract passed")
