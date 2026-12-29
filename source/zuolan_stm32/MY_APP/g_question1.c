/*******************************************************************************
 * @file      g_question1.c
 * @brief     G题ua/ub普通口AD1采集、参数、频谱和HMI显示状态机
 *******************************************************************************/

#include "g_question1.h"
#include "ad_measure.h"
#include "my_filter.h"
#include "my_fft.h"
#include "my_hmi.h"
#include "usart.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

#define GQ_COMMON_CAPTURE_CHANNEL          1
#define GQ1_FREQ_MIN_HZ            10000.0f
#define GQ1_FREQ_MAX_HZ_Q1        200000.0f
#define GQ1_FREQ_MAX_HZ_Q23       520000.0f
#define GQ1_FREQ_GRID_HZ             500.0f
#define GQ1_CAPTURE_SAMPLE_HZ     2048000.0f
#define GQ1_SAMPLE_COUNT        AD_LONG_FRAME_SIZE
#define GQ1_GRAPH_POINTS                 535U
#define GQ1_MAX_COMPONENTS                 3U
#define GQ1_MAX_PEAK_CANDIDATES           12U
#define GQ1_AUTO_REFRESH_MS             1000U
#define GQ1_UI_PRIORITY_MS              1200U
#define GQ1_HMI_READY_WAIT_MS             50U
#define GQ1_HMI_RESUME_WAIT_MS            50U
#define GQ1_HMI_STREAM_CHUNK              32U
#define GQ1_HMI_STREAM_TIMEOUT_MS         50U
#define GQ1_HMI_ENABLED                     1U
#define GQ1_SERIAL_POINTS_PER_LINE          8U
#define GQ1_SERIAL_GRAPH_ENABLED             0U
#define GQ3_WAVE_EXPORT_POINTS             512U
#define GQ3_INTERFERENCE_VALID_VPK       0.010f
#define GQ3_TARGET_EXCLUSION_BINS            3U
#define GQ3_CLIP_LEVEL_V                  4.99f
#define GQ1_RAW_DIAGNOSTICS                 0U
#define GQ1_RAW_BAD_THRESHOLD_V            0.5f
#define GQ1_RAW_BAD_REPORT_LIMIT             8U
#define GQ1_ABSOLUTE_LINE_THRESHOLD_V   0.0005f
#define GQ1_RELATIVE_LINE_THRESHOLD       0.03f
#define GQ1_EDGE_SEARCH_TOLERANCE_BINS       2U
#define GQ1_PI                       3.14159265358979323846f

#define GQ_VERIFY_RATE_COUNT                 3U
#define GQ_FINAL_RATE_COUNT                  4U
#define GQ_VERIFY_FRAME_COUNT                4U
#define GQ_FINAL_FRAME_COUNT                 4U
#define GQ_MIN_VALID_FRAMES                  2U
#define GQ_MAX_HARMONIC                     14U
#define GQ_RATE_K0                          64U
#define GQ_RATE_K1                          96U
#define GQ_RATE_K2                         128U
#define GQ_ESCAPE_RATE_K                   115U
#define GQ_INTERFERENCE_SAMPLE_HZ    65000000.0f
#define GQ_INTERFERENCE_MIN_HZ        1000000.0f
#define GQ_HARMONIC_TOLERANCE_HZ         1250.0f
#define GQ_GRID_LOCK_TOLERANCE_HZ           10.0f
#define GQ_FREQUENCY_REFINE_STEPS              3U
#define GQ_JOINT_MAX_TONES       (GQ1_MAX_COMPONENTS + 1U)
#define GQ_JOINT_MAX_COEFFICIENTS (1U + 2U * GQ_JOINT_MAX_TONES)
#define GQ_DIRECT_INPUT_SCALE              1.0f

/*
 * 每个频点的 slope/intercept 由多组标称幅度与AD实测幅度线性回归得到：
 * 谱线按Vpk校准；由Vpp回归得到的intercept写表前必须除以2。
 * external_vpk = slope * measured_vpk + intercept_vpk。
* 表项按频率升序排列；相邻频点之间线性插值。无实测数据时必须保持0。
*/
#define GQ1_CALIBRATION_POINT_COUNT 0U
#define GQ3_CALIBRATION_POINT_COUNT 5U
#define GQ1_CALIBRATION_EDGE_TOLERANCE_HZ (GQ1_FREQ_GRID_HZ * 0.5f)

#define GQ1_HMI_STATUS      "t_state"
#define GQ1_HMI_RANGE       "t_range"
#define GQ1_HMI_QUESTION    "t_question"
#define GQ1_HMI_TIME_SOURCE "t_src"
#define GQ1_HMI_TIME_PERIOD "t_period"
#define GQ1_HMI_TIME_VPP    "t_upp"
#define GQ1_HMI_TIME_RMS    "t_rms"
#define GQ1_HMI_TIME_FREQ   "t_f1"
#define GQ1_HMI_TIME_GRAPH  "s_wave"
#define GQ1_HMI_TIME_GRAPH_ID  1U
#define GQ1_HMI_FFT_SOURCE  "t_fft_src"
#define GQ1_HMI_FFT_LINE1   "t_sp1"
#define GQ1_HMI_FFT_LINE2   "t_sp2"
#define GQ1_HMI_FFT_LINE3   "t_sp3"
#define GQ1_HMI_FFT_FILTER  "t_filter"
#define GQ1_HMI_FFT_GRAPH   "s_fft"
#define GQ1_HMI_FFT_GRAPH_ID   1U

/* USART HMI V2 uses GB2312 text bytes. Keep this source file ASCII-only. */
#define GQ1_HMI_TEXT_RUNNING  "\xB2\xE2\xC1\xBF\xD6\xD0"
#define GQ1_HMI_TEXT_HOLD     "\xD2\xD1\xD4\xDD\xCD\xA3"
#define GQ1_HMI_TEXT_1_CYCLE  "1" "\xD6\xDC\xC6\xDA"
#define GQ1_HMI_TEXT_3_CYCLES "3" "\xD6\xDC\xC6\xDA"
#define GQ1_HMI_TEXT_Q1       "\xB5\xDA" "1" "\xCE\xCA"
#define GQ1_HMI_TEXT_Q2       "\xB5\xDA" "2" "\xCE\xCA"
#define GQ1_HMI_TEXT_Q3       "\xB5\xDA" "3" "\xCE\xCA"

#define GQ1_HMI_CMD_ENTER      0x01U
#define GQ1_HMI_CMD_TIME       0x10U
#define GQ1_HMI_CMD_FFT        0x11U
#define GQ1_HMI_CMD_CYCLES     0x20U
#define GQ1_HMI_CMD_INPUT      0x30U
#define GQ1_HMI_CMD_HOLD       0x40U
#define GQ1_HMI_CMD_REFRESH    0x50U

typedef enum {
    GQ1_VIEW_TIME = 0,
    GQ1_VIEW_SPECTRUM
} GQ1_View_t;

typedef enum {
    GQ1_TX_IDLE = 0,
    GQ1_TX_STATUS,
    GQ1_TX_MODE,
    GQ1_TX_VPP,
    GQ1_TX_RMS,
    GQ1_TX_FREQ,
    GQ1_TX_LINE1,
    GQ1_TX_LINE2,
    GQ1_TX_LINE3,
    GQ1_TX_GRAPH_BEGIN,
    GQ1_TX_GRAPH_WAIT,
    GQ1_TX_GRAPH_DATA,
    GQ1_TX_GRAPH_END,
    GQ1_TX_GRAPH_RESUME_WAIT,
    GQ1_TX_RAW_BEGIN,
    GQ1_TX_RAW_DATA,
    GQ1_TX_RAW_END
} GQ1_TxState_t;

typedef struct {
    float frequency_hz;
    float amplitude_v;
    float cosine_v;
    float sine_v;
    uint8_t harmonic;
} GQ1_Component_t;

typedef struct {
    uint8_t valid;
    uint8_t component_count;
    float sampling_hz;
    float fundamental_hz;
    float vpp_v;
    float rms_v;
    float mean_v;
    uint32_t elapsed_ms;
    uint8_t calibrated;
    GQ1_Component_t component[GQ1_MAX_COMPONENTS];
} GQ1_Result_t;

typedef struct {
    float frequency_hz;
    float slope;
    float intercept_v;
} GQ1_CalibrationPoint_t;

#if 0 /* Historical THS3201 + 220 ohm calibration; direct AD1 input disables it. */
static const GQ1_CalibrationPoint_t g_calibration_table[] = {
    /* {frequency_hz, slope, intercept_v} */
    { 10000.0f, 0.605147952f, 0.000057666f},
    { 50000.0f, 0.603191836f, 0.000456020f},
    {100000.0f, 0.597375464f, 0.000147786f},
    {200000.0f, 0.590765111f, 0.002125237f},
    {350000.0f, 0.597471120f, 0.000258099f},
    {500000.0f, 0.597906381f, 0.000160202f}
};
#endif

#if 0 /* Retained AD2 calibration; current three-mode build samples AD1 only. */
static const GQ1_CalibrationPoint_t g_gq3_calibration_table[] = {
    /* AD2 filtered path: {frequency_hz, slope, intercept_vpk} */
    { 10000.0f, 0.561051022f,  0.001296569f},
    { 25000.0f, 0.575775259f, -0.000750337f},
    {150000.0f, 0.551435509f,  0.002623615f},
    {200000.0f, 0.551148714f,  0.002689128f},
    {500000.0f, 0.567274223f,  0.002024246f}
};
#endif

#define GQ_ACTIVE_CALIBRATION_POINT_COUNT GQ1_CALIBRATION_POINT_COUNT
#define GQ_INPUT_SCALE                    GQ_DIRECT_INPUT_SCALE

typedef struct {
    uint16_t bin;
    float frequency_hz;
    float amplitude_v;
    float cosine_v;
    float sine_v;
} GQ1_Peak_t;

static GQ1_Result_t g_result;
static GQ1_View_t g_view = GQ1_VIEW_TIME;
static GQ1_TxState_t g_tx_state = GQ1_TX_IDLE;
static uint8_t g_cycle_count = 1U;
static uint8_t g_measure_requested;
static uint8_t g_redraw_requested;
static volatile uint8_t g_hmi_enabled;
static uint8_t g_hmi_entered;
static uint8_t g_hold_enabled;
static uint8_t g_graph_data[GQ1_GRAPH_POINTS];
static uint8_t g_hmi_refresh_stop[] = {
    0x72U, 0x65U, 0x66U, 0x5FU, 0x73U, 0x74U, 0x6FU, 0x70U,
    0xFFU, 0xFFU, 0xFFU
};
static uint8_t g_hmi_refresh_start[] = {
    0x72U, 0x65U, 0x66U, 0x5FU, 0x73U, 0x74U, 0x61U, 0x72U,
    0xFFU, 0xFFU, 0xFFU
};
static uint8_t g_hmi_page_time_command[] = {
    0x70U, 0x61U, 0x67U, 0x65U, 0x20U, 0x70U, 0x61U, 0x67U,
    0x65U, 0x5FU, 0x74U, 0x69U, 0x6DU, 0x65U, 0xFFU, 0xFFU, 0xFFU
};
static uint8_t g_hmi_page_fft_command[] = {
    0x70U, 0x61U, 0x67U, 0x65U, 0x20U, 0x70U, 0x61U, 0x67U,
    0x65U, 0x5FU, 0x66U, 0x66U, 0x74U, 0xFFU, 0xFFU, 0xFFU
};
static uint16_t g_graph_index;
static uint32_t g_tx_wait_tick;
static uint32_t g_last_measure_tick;
static uint32_t g_last_ui_action_tick;
static uint8_t g_active_question = 1U;
static uint8_t g_hmi_page_change_pending;
static GQ1_View_t g_hmi_page_target = GQ1_VIEW_TIME;

typedef struct {
    float raw_vpp_v;
    float raw_rms_v;
    float interference_hz;
    float interference_raw_vpk;
    float interference_filtered_vpk;
    float rejection_db;
    uint16_t clip_count;
    uint8_t interference_valid;
} GQ3_Diagnostics_t;

static GQ3_Diagnostics_t g_gq3_diagnostics;
static float g_gq3_raw_frame[GQ1_SAMPLE_COUNT];
static uint8_t g_gq3_frame_export_requested;
static uint16_t g_gq3_frame_index;
static uint32_t g_gq3_frame_number;

typedef struct {
    const char *state;
    const char *reason;
    uint16_t raw_min;
    uint16_t raw_max;
    uint16_t raw_span;
    uint16_t clip_count;
    uint16_t selected_k;
    uint8_t captures;
    uint8_t final_valid_frames;
    uint8_t candidate_count;
    uint8_t coarse_components;
    float input_vpp_v;
    float input_rms_v;
    float initial_f0_hz;
    float refined_f0_hz;
    float interference_hz;
    float interference_vpk;
    float residual_v;
} GQ_Diagnostics_t;

static GQ_Diagnostics_t g_diagnostics;
static const uint16_t g_verify_rate_k[GQ_VERIFY_RATE_COUNT] = {
    GQ_RATE_K0, GQ_RATE_K1, GQ_RATE_K2
};
static const uint16_t g_final_rate_k[GQ_FINAL_RATE_COUNT] = {
    GQ_RATE_K0, GQ_ESCAPE_RATE_K, GQ_RATE_K1, GQ_RATE_K2
};

static float gq1_freq_max_hz(void)
{
    return (g_active_question == 1U) ? GQ1_FREQ_MAX_HZ_Q1 :
                                      GQ1_FREQ_MAX_HZ_Q23;
}

static const char *gq1_serial_prefix(void)
{
    if (g_active_question == 1U) return "GQ1";
    if (g_active_question == 2U) return "GQ2";
    return "GQ3";
}

static const char *gq1_signal_name(void)
{
    if (g_active_question == 1U) return "UA";
    if (g_active_question == 2U) return "UB";
    return "UB+UJ";
}

static char *gq1_hmi_signal_name(void)
{
    if (g_active_question == 1U) return "ua";
    if (g_active_question == 2U) return "ub";
    return "ub+uJ";
}

static char *gq1_hmi_range_text(void)
{
    if (g_active_question == 1U) return "10 kHz - 200 kHz";
    if (g_active_question == 2U) return "10 kHz - 500 kHz";
    return "10-500kHz uJ>=1MHz";
}

static char *gq1_hmi_question_text(void)
{
    if (g_active_question == 1U) return GQ1_HMI_TEXT_Q1;
    if (g_active_question == 2U) return GQ1_HMI_TEXT_Q2;
    return GQ1_HMI_TEXT_Q3;
}

static char *gq1_hmi_filter_text(void)
{
    return (g_active_question == 3U) ? "FILTER ON" : "FILTER N/A";
}

static float gq1_absf(float value)
{
    return (value < 0.0f) ? -value : value;
}

static float gq1_round_grid(float frequency_hz)
{
    return floorf((frequency_hz + GQ1_FREQ_GRID_HZ * 0.5f) /
                  GQ1_FREQ_GRID_HZ) * GQ1_FREQ_GRID_HZ;
}

static float gq1_apply_calibration(float frequency_hz, float measured_v,
                                   uint8_t *calibrated)
{
#if GQ_ACTIVE_CALIBRATION_POINT_COUNT == 0U
    (void)frequency_hz;
    if (calibrated != NULL) *calibrated = 0U;
    return measured_v * GQ_INPUT_SCALE;
#else
    float slope;
    float intercept_v;
    const float first_frequency = GQ_ACTIVE_CALIBRATION_TABLE[0].frequency_hz;
    const float last_frequency =
        GQ_ACTIVE_CALIBRATION_TABLE[
            GQ_ACTIVE_CALIBRATION_POINT_COUNT - 1U].frequency_hz;

    if (frequency_hz < first_frequency - GQ1_CALIBRATION_EDGE_TOLERANCE_HZ ||
        frequency_hz > last_frequency + GQ1_CALIBRATION_EDGE_TOLERANCE_HZ) {
        if (calibrated != NULL) *calibrated = 0U;
        return measured_v * GQ_INPUT_SCALE;
    }
    if (calibrated != NULL) *calibrated = 1U;

    if (frequency_hz <= GQ_ACTIVE_CALIBRATION_TABLE[0].frequency_hz) {
        slope = GQ_ACTIVE_CALIBRATION_TABLE[0].slope;
        intercept_v = GQ_ACTIVE_CALIBRATION_TABLE[0].intercept_v;
    } else if (frequency_hz >=
               GQ_ACTIVE_CALIBRATION_TABLE[
                   GQ_ACTIVE_CALIBRATION_POINT_COUNT - 1U].frequency_hz) {
        slope = GQ_ACTIVE_CALIBRATION_TABLE[
            GQ_ACTIVE_CALIBRATION_POINT_COUNT - 1U].slope;
        intercept_v =
            GQ_ACTIVE_CALIBRATION_TABLE[
                GQ_ACTIVE_CALIBRATION_POINT_COUNT - 1U].intercept_v;
    } else {
        uint8_t upper = 1U;
        while (frequency_hz >
               GQ_ACTIVE_CALIBRATION_TABLE[upper].frequency_hz)
            ++upper;
        const GQ1_CalibrationPoint_t *low =
            &GQ_ACTIVE_CALIBRATION_TABLE[upper - 1U];
        const GQ1_CalibrationPoint_t *high =
            &GQ_ACTIVE_CALIBRATION_TABLE[upper];
        float ratio = (frequency_hz - low->frequency_hz) /
                      (high->frequency_hz - low->frequency_hz);
        slope = low->slope + (high->slope - low->slope) * ratio;
        intercept_v = low->intercept_v +
                      (high->intercept_v - low->intercept_v) * ratio;
    }
    return slope * measured_v + intercept_v;
#endif
}

static float gq1_scale_component(float frequency_hz, float measured_v,
                                 uint8_t use_calibration, uint8_t *available)
{
    uint8_t frequency_calibrated;
    float corrected_v;

    if (!use_calibration) {
        if (available != NULL) *available = 1U;
        return measured_v * GQ_INPUT_SCALE;
    }

    corrected_v = gq1_apply_calibration(frequency_hz, measured_v,
                                         &frequency_calibrated);
    if (available != NULL) *available = frequency_calibrated;
    return corrected_v;
}

static void gq1_measure_tone(const float *samples, float frequency_hz,
                             float sampling_hz,
                             float mean_v, float *cosine_v, float *sine_v,
                             float *amplitude_v)
{
    float angle_step = 2.0f * GQ1_PI * frequency_hz / sampling_hz;
    float step_cos = cosf(angle_step);
    float step_sin = sinf(angle_step);
    float oscillator_cos = 1.0f;
    float oscillator_sin = 0.0f;
    float sample_count = (float)GQ1_SAMPLE_COUNT;
    float sum_sample = 0.0f;
    float sum_cos = 0.0f;
    float sum_sin = 0.0f;
    float sum_cos2 = 0.0f;
    float sum_sin2 = 0.0f;
    float sum_cos_sin = 0.0f;
    float sum_sample_cos = 0.0f;
    float sum_sample_sin = 0.0f;

    for (uint16_t i = 0U; i < GQ1_SAMPLE_COUNT; ++i) {
        float sample = samples[i] - mean_v;
        float next_cos;
        sum_sample += sample;
        sum_cos += oscillator_cos;
        sum_sin += oscillator_sin;
        sum_cos2 += oscillator_cos * oscillator_cos;
        sum_sin2 += oscillator_sin * oscillator_sin;
        sum_cos_sin += oscillator_cos * oscillator_sin;
        sum_sample_cos += sample * oscillator_cos;
        sum_sample_sin += sample * oscillator_sin;
        next_cos = oscillator_cos * step_cos - oscillator_sin * step_sin;
        oscillator_sin = oscillator_sin * step_cos + oscillator_cos * step_sin;
        oscillator_cos = next_cos;
    }

    {
        float centered_cos2 = sum_cos2 -
            sum_cos * sum_cos / sample_count;
        float centered_sin2 = sum_sin2 -
            sum_sin * sum_sin / sample_count;
        float centered_cos_sin = sum_cos_sin -
            sum_cos * sum_sin / sample_count;
        float centered_sample_cos = sum_sample_cos -
            sum_sample * sum_cos / sample_count;
        float centered_sample_sin = sum_sample_sin -
            sum_sample * sum_sin / sample_count;
        float determinant = centered_cos2 * centered_sin2 -
            centered_cos_sin * centered_cos_sin;

        if (gq1_absf(determinant) <= 1.0e-12f) {
            *cosine_v = 0.0f;
            *sine_v = 0.0f;
            *amplitude_v = 0.0f;
            return;
        }
        *cosine_v = (centered_sample_cos * centered_sin2 -
                     centered_sample_sin * centered_cos_sin) / determinant;
        *sine_v = (centered_sample_sin * centered_cos2 -
                   centered_sample_cos * centered_cos_sin) / determinant;
    }
    *amplitude_v = sqrtf((*cosine_v * *cosine_v) +
                         (*sine_v * *sine_v));
}

static void gq1_sort_peaks_by_amplitude(GQ1_Peak_t *peaks, uint8_t count)
{
    for (uint8_t i = 1U; i < count; ++i) {
        GQ1_Peak_t item = peaks[i];
        uint8_t j = i;
        while (j > 0U && peaks[j - 1U].amplitude_v < item.amplitude_v) {
            peaks[j] = peaks[j - 1U];
            --j;
        }
        peaks[j] = item;
    }
}

static void gq1_sort_components_by_frequency(GQ1_Component_t *components,
                                              uint8_t count)
{
    for (uint8_t i = 1U; i < count; ++i) {
        GQ1_Component_t item = components[i];
        uint8_t j = i;
        while (j > 0U && components[j - 1U].frequency_hz > item.frequency_hz) {
            components[j] = components[j - 1U];
            --j;
        }
        components[j] = item;
    }
}

static uint8_t gq1_collect_peaks(float sampling_hz, float mean_v,
                                 GQ1_Peak_t *peaks)
{
    float bin_hz = sampling_hz / (float)FFT_LENGTH;
    uint16_t first_bin = (uint16_t)ceilf(GQ1_FREQ_MIN_HZ / bin_hz);
    uint16_t last_bin = (uint16_t)floorf(gq1_freq_max_hz() / bin_hz) +
                        GQ1_EDGE_SEARCH_TOLERANCE_BINS;
    uint8_t count = 0U;

    if (first_bin < 2U) first_bin = 2U;
    if (last_bin >= FFT_LENGTH / 2U - 1U)
        last_bin = FFT_LENGTH / 2U - 2U;

    for (uint16_t bin = first_bin; bin <= last_bin; ++bin) {
        float center = fft_magnitude[bin];
        if (center < fft_magnitude[bin - 1U] ||
            center <= fft_magnitude[bin + 1U])
            continue;

        float denominator = fft_magnitude[bin - 1U] - 2.0f * center +
                            fft_magnitude[bin + 1U];
        float offset = 0.0f;
        if (gq1_absf(denominator) > 1e-10f)
            offset = 0.5f * (fft_magnitude[bin - 1U] -
                             fft_magnitude[bin + 1U]) / denominator;
        if (offset > 0.5f) offset = 0.5f;
        if (offset < -0.5f) offset = -0.5f;

        GQ1_Peak_t peak;
        peak.bin = bin;
        peak.frequency_hz = ((float)bin + offset) * bin_hz;
        gq1_measure_tone(fifo_data_long_f, peak.frequency_hz, sampling_hz,
                         mean_v,
                         &peak.cosine_v, &peak.sine_v, &peak.amplitude_v);

        if (count < GQ1_MAX_PEAK_CANDIDATES) {
            peaks[count++] = peak;
        } else {
            uint8_t weakest = 0U;
            for (uint8_t i = 1U; i < count; ++i) {
                if (peaks[i].amplitude_v < peaks[weakest].amplitude_v)
                    weakest = i;
            }
            if (peak.amplitude_v > peaks[weakest].amplitude_v)
                peaks[weakest] = peak;
        }
    }

    gq1_sort_peaks_by_amplitude(peaks, count);
    return count;
}

static void gq1_probe_missing_harmonic(GQ1_Result_t *result,
                                       float sampling_hz,
                                       float threshold_v,
                                       uint8_t use_calibration)
{
    GQ1_Component_t strongest = {0};
    float strongest_v = 0.0f;

    if (result->component_count < 2U ||
        result->component_count >= GQ1_MAX_COMPONENTS)
        return;

    for (uint8_t harmonic = 2U; harmonic <= GQ_MAX_HARMONIC; ++harmonic) {
        float frequency_hz = result->fundamental_hz * (float)harmonic;
        float cosine_v;
        float sine_v;
        float amplitude_v;
        float corrected_v;
        float correction;
        uint8_t duplicate = 0U;

        if (frequency_hz > gq1_freq_max_hz())
            break;
        for (uint8_t i = 0U; i < result->component_count; ++i) {
            if (result->component[i].harmonic == harmonic) {
                duplicate = 1U;
                break;
            }
        }
        if (duplicate)
            continue;

        gq1_measure_tone(fifo_data_long_f, frequency_hz, sampling_hz,
                         result->mean_v,
                         &cosine_v, &sine_v, &amplitude_v);
        corrected_v = gq1_scale_component(frequency_hz, amplitude_v,
                                           use_calibration, NULL);
        if (corrected_v < threshold_v || corrected_v <= strongest_v)
            continue;

        correction = (amplitude_v > 1e-9f)
                   ? corrected_v / amplitude_v : 0.0f;
        strongest.frequency_hz = frequency_hz;
        strongest.amplitude_v = corrected_v;
        strongest.cosine_v = cosine_v * correction;
        strongest.sine_v = sine_v * correction;
        strongest.harmonic = harmonic;
        strongest_v = corrected_v;
    }

    if (strongest_v >= threshold_v)
        result->component[result->component_count++] = strongest;
}

static uint8_t gq1_select_harmonics(GQ1_Peak_t *peaks, uint8_t peak_count,
                                    float sampling_hz, GQ1_Result_t *result)
{
    float maximum_v;
    float threshold_v;
    float bin_hz = sampling_hz / (float)FFT_LENGTH;
    float match_tolerance_hz = 2.0f * bin_hz;
    float best_score = 0.0f;
    uint8_t best_count = 0U;
    uint8_t use_calibration;
    uint8_t best_index[GQ1_MAX_COMPONENTS] = {0U, 0U, 0U};
    uint8_t best_harmonic[GQ1_MAX_COMPONENTS] = {0U, 0U, 0U};

    if (peak_count == 0U) return 0U;
    if (match_tolerance_hz < 1000.0f) match_tolerance_hz = 1000.0f;

    maximum_v = gq1_apply_calibration(peaks[0].frequency_hz,
                                       peaks[0].amplitude_v,
                                       &result->calibrated);
    use_calibration = result->calibrated;
    threshold_v = maximum_v * GQ1_RELATIVE_LINE_THRESHOLD;
    if (threshold_v < GQ1_ABSOLUTE_LINE_THRESHOLD_V)
        threshold_v = GQ1_ABSOLUTE_LINE_THRESHOLD_V;
    for (uint8_t base = 0U; base < peak_count; ++base) {
        uint8_t group_index[GQ1_MAX_COMPONENTS];
        uint8_t group_harmonic[GQ1_MAX_COMPONENTS];
        uint8_t group_count = 1U;
        float score;
        float base_v;
        uint8_t base_available;

        base_v = gq1_scale_component(peaks[base].frequency_hz,
                                      peaks[base].amplitude_v,
                                      use_calibration, &base_available);
        if (!base_available || base_v < threshold_v)
            continue;
        group_index[0] = base;
        group_harmonic[0] = 1U;
        score = base_v;

        for (uint8_t candidate = 0U;
             candidate < peak_count && group_count < GQ1_MAX_COMPONENTS;
             ++candidate) {
            float ratio;
            float candidate_v;
            uint8_t harmonic;
            uint8_t duplicate = 0U;
            uint8_t candidate_available;
            if (candidate == base)
                continue;
            candidate_v = gq1_scale_component(
                peaks[candidate].frequency_hz,
                peaks[candidate].amplitude_v, use_calibration,
                &candidate_available);
            if (!candidate_available || candidate_v < threshold_v)
                continue;

            ratio = peaks[candidate].frequency_hz / peaks[base].frequency_hz;
            harmonic = (uint8_t)(ratio + 0.5f);
            if (harmonic < 2U || harmonic > 20U ||
                gq1_absf(peaks[candidate].frequency_hz -
                         peaks[base].frequency_hz * harmonic) > match_tolerance_hz)
                continue;
            for (uint8_t i = 1U; i < group_count; ++i) {
                if (group_harmonic[i] == harmonic) duplicate = 1U;
            }
            if (duplicate) continue;
            group_index[group_count] = candidate;
            group_harmonic[group_count] = harmonic;
            score += candidate_v;
            ++group_count;
        }

        if (group_count >= 2U &&
            (group_count > best_count ||
             (group_count == best_count &&
              (score > best_score ||
               (gq1_absf(score - best_score) < 1e-6f &&
                peaks[base].frequency_hz <
                    peaks[best_index[0]].frequency_hz))))) {
            best_score = score;
            best_count = group_count;
            for (uint8_t i = 0U; i < group_count; ++i) {
                best_index[i] = group_index[i];
                best_harmonic[i] = group_harmonic[i];
            }
        }
    }

    if (best_count == 0U) {
        best_count = 1U;
        best_index[0] = 0U;
        best_harmonic[0] = 1U;
    }

    result->component_count = best_count;
    for (uint8_t i = 0U; i < best_count; ++i) {
        GQ1_Peak_t *peak = &peaks[best_index[i]];
        float corrected_v = gq1_scale_component(peak->frequency_hz,
                                                  peak->amplitude_v,
                                                  use_calibration, NULL);
        float correction = (peak->amplitude_v > 1e-9f)
                         ? corrected_v / peak->amplitude_v : 0.0f;
        result->component[i].frequency_hz = peak->frequency_hz;
        result->component[i].amplitude_v = corrected_v;
        result->component[i].cosine_v = peak->cosine_v * correction;
        result->component[i].sine_v = peak->sine_v * correction;
        result->component[i].harmonic = best_harmonic[i];
    }
    gq1_sort_components_by_frequency(result->component, best_count);

    float weighted_fundamental = 0.0f;
    float weight_sum = 0.0f;
    for (uint8_t i = 0U; i < best_count; ++i) {
        weighted_fundamental +=
            result->component[i].frequency_hz /
            (float)result->component[i].harmonic *
            result->component[i].amplitude_v;
        weight_sum += result->component[i].amplitude_v;
    }
    result->fundamental_hz = (weight_sum > 0.0f)
        ? weighted_fundamental / weight_sum
        : result->component[0].frequency_hz;
    result->fundamental_hz = gq1_round_grid(result->fundamental_hz);
    gq1_probe_missing_harmonic(result, sampling_hz, threshold_v,
                               use_calibration);
    best_count = result->component_count;
    gq1_sort_components_by_frequency(result->component, best_count);

    for (uint8_t i = 0U; i < best_count; ++i) {
        float cosine_v;
        float sine_v;
        float amplitude_v;
        float harmonic_frequency = result->fundamental_hz *
                                   result->component[i].harmonic;
        gq1_measure_tone(fifo_data_long_f, harmonic_frequency, sampling_hz,
                         result->mean_v,
                         &cosine_v, &sine_v, &amplitude_v);
        float corrected_v = gq1_scale_component(harmonic_frequency,
                                                  amplitude_v,
                                                  use_calibration, NULL);
        float correction = (amplitude_v > 1e-9f)
                         ? corrected_v / amplitude_v : 0.0f;
        result->component[i].frequency_hz = gq1_round_grid(harmonic_frequency);
        result->component[i].amplitude_v = corrected_v;
        result->component[i].cosine_v = cosine_v * correction;
        result->component[i].sine_v = sine_v * correction;
    }
    result->fundamental_hz = gq1_round_grid(result->fundamental_hz);
    return best_count;
}

static float gq1_reconstruct_vpp(const GQ1_Result_t *result)
{
    float minimum = 1e30f;
    float maximum = -1e30f;

    for (uint16_t point = 0U; point < 1024U; ++point) {
        float theta = 2.0f * GQ1_PI * (float)point / 1024.0f;
        float value = 0.0f;
        for (uint8_t i = 0U; i < result->component_count; ++i) {
            float harmonic_theta = theta * result->component[i].harmonic;
            value += result->component[i].cosine_v * cosf(harmonic_theta) +
                     result->component[i].sine_v * sinf(harmonic_theta);
        }
        if (value < minimum) minimum = value;
        if (value > maximum) maximum = value;
    }
    return maximum - minimum;
}

static void gq_frame_statistics(GQ1_Result_t *result, uint8_t save_input)
{
    float sum = 0.0f;
    float squared_sum = 0.0f;
    uint16_t minimum = 0x0FFFU;
    uint16_t maximum = 0U;
    uint16_t clip_count = 0U;

    for (uint16_t i = 0U; i < GQ1_SAMPLE_COUNT; ++i) {
        float raw_value = (fifo_data_long_f[i] + 5.0f) * (4096.0f / 10.0f);
        uint16_t raw;
        if (raw_value < 0.0f) raw_value = 0.0f;
        if (raw_value > 4095.0f) raw_value = 4095.0f;
        raw = (uint16_t)(raw_value + 0.5f);
        sum += fifo_data_long_f[i];
        if (raw < minimum) minimum = raw;
        if (raw > maximum) maximum = raw;
        if (raw <= 4U || raw >= 4091U) ++clip_count;
    }
    result->mean_v = sum / (float)GQ1_SAMPLE_COUNT;
    for (uint16_t i = 0U; i < GQ1_SAMPLE_COUNT; ++i) {
        float centered = fifo_data_long_f[i] - result->mean_v;
        squared_sum += centered * centered;
    }
    result->rms_v = sqrtf(squared_sum / (float)GQ1_SAMPLE_COUNT) *
                    GQ_INPUT_SCALE;

    if (save_input) {
        g_diagnostics.raw_min = minimum;
        g_diagnostics.raw_max = maximum;
        g_diagnostics.raw_span = maximum - minimum;
        g_diagnostics.clip_count = clip_count;
        g_diagnostics.input_vpp_v = (maximum - minimum) *
                                    (10.0f / 4096.0f) * GQ_INPUT_SCALE;
        g_diagnostics.input_rms_v = result->rms_v;
    }
}

static uint8_t gq_capture_frame(float requested_hz, GQ1_Result_t *result,
                                uint8_t save_input)
{
    memset(result, 0, sizeof(*result));
    ++g_diagnostics.captures;
    if (!ad_capture_long_frame(GQ_COMMON_CAPTURE_CHANNEL, requested_hz,
                               FREQ_MODE_SAMPLING))
        return 0U;
    result->sampling_hz =
        get_adc_fft_sampling_frequency(GQ_COMMON_CAPTURE_CHANNEL);
    if (result->sampling_hz <= 0.0f)
        return 0U;
    gq_frame_statistics(result, save_input);
    return 1U;
}

static uint8_t gq_measure_peak_near(float expected_hz, float sampling_hz,
                                    float mean_v, float *found_hz,
                                    float *cosine_v, float *sine_v,
                                    float *amplitude_v)
{
    float bin_hz = sampling_hz / (float)FFT_LENGTH;
    float tolerance_hz = 2.0f * bin_hz;
    uint16_t center;
    uint16_t first;
    uint16_t last;
    uint16_t peak_bin;
    float offset = 0.0f;

    if (expected_hz <= 0.0f || expected_hz >= sampling_hz * 0.5f)
        return 0U;
    if (tolerance_hz < GQ_HARMONIC_TOLERANCE_HZ)
        tolerance_hz = GQ_HARMONIC_TOLERANCE_HZ;
    center = (uint16_t)(expected_hz / bin_hz + 0.5f);
    first = (center > 8U) ? center - 8U : 1U;
    last = center + 8U;
    if (last >= FFT_LENGTH / 2U - 1U)
        last = FFT_LENGTH / 2U - 2U;
    peak_bin = first;
    for (uint16_t bin = first + 1U; bin <= last; ++bin) {
        if (fft_magnitude[bin] > fft_magnitude[peak_bin])
            peak_bin = bin;
    }

    if (peak_bin > 1U && peak_bin < FFT_LENGTH / 2U - 1U) {
        float denominator = fft_magnitude[peak_bin - 1U] -
                            2.0f * fft_magnitude[peak_bin] +
                            fft_magnitude[peak_bin + 1U];
        if (gq1_absf(denominator) > 1e-10f)
            offset = 0.5f * (fft_magnitude[peak_bin - 1U] -
                              fft_magnitude[peak_bin + 1U]) / denominator;
    }
    if (offset > 0.5f) offset = 0.5f;
    if (offset < -0.5f) offset = -0.5f;
    *found_hz = ((float)peak_bin + offset) * bin_hz;
    if (gq1_absf(*found_hz - expected_hz) > tolerance_hz)
        return 0U;
    gq1_measure_tone(fifo_data_long_f, *found_hz, sampling_hz, mean_v,
                     cosine_v, sine_v, amplitude_v);
    *amplitude_v *= GQ_INPUT_SCALE;
    *cosine_v *= GQ_INPUT_SCALE;
    *sine_v *= GQ_INPUT_SCALE;
    return 1U;
}

static float gq_alias_frequency(float frequency_hz, float sampling_hz)
{
    float folded;
    if (frequency_hz <= 0.0f || sampling_hz <= 0.0f)
        return 0.0f;
    folded = fmodf(frequency_hz, sampling_hz);
    if (folded > sampling_hz * 0.5f)
        folded = sampling_hz - folded;
    return folded;
}

static float gq_refine_tone_frequency(const float *samples,
                                      float sampling_hz, float mean_v,
                                      float initial_hz, float *amplitude_v)
{
    float frequency_hz = initial_hz;
    float step_hz = sampling_hz / (float)GQ1_SAMPLE_COUNT * 0.5f;
    float cosine_v;
    float sine_v;
    float center_amplitude = 0.0f;

    /* The 65 MHz observation first locates the FFT bin. Correlation-amplitude
       interpolation then removes its 15.9 kHz quantization before aliasing. */
    for (uint8_t refinement = 0U; refinement < 4U; ++refinement) {
        float left_amplitude;
        float right_amplitude;
        float denominator;
        float offset;

        gq1_measure_tone(samples, frequency_hz - step_hz, sampling_hz,
                         mean_v, &cosine_v, &sine_v, &left_amplitude);
        gq1_measure_tone(samples, frequency_hz, sampling_hz, mean_v,
                         &cosine_v, &sine_v, &center_amplitude);
        gq1_measure_tone(samples, frequency_hz + step_hz, sampling_hz,
                         mean_v, &cosine_v, &sine_v, &right_amplitude);
        denominator = left_amplitude - 2.0f * center_amplitude +
                      right_amplitude;
        if (gq1_absf(denominator) <= 1e-10f)
            break;
        offset = 0.5f * (left_amplitude - right_amplitude) / denominator;
        if (offset > 1.0f) offset = 1.0f;
        if (offset < -1.0f) offset = -1.0f;
        frequency_hz += offset * step_hz;
        step_hz *= 0.25f;
    }
    gq1_measure_tone(samples, frequency_hz, sampling_hz, mean_v,
                     &cosine_v, &sine_v, &center_amplitude);
    if (amplitude_v != NULL)
        *amplitude_v = center_amplitude;
    return frequency_hz;
}

static uint16_t gq_select_final_k(const GQ1_Result_t *coarse)
{
    uint16_t selected = GQ_RATE_K2;
    float best_distance = -1.0f;

    if (g_active_question != 3U || g_diagnostics.interference_hz <= 0.0f)
        return selected;
    for (uint8_t rate = 0U; rate < GQ_FINAL_RATE_COUNT; ++rate) {
        float sampling_hz = coarse->fundamental_hz * g_final_rate_k[rate];
        float alias_hz = gq_alias_frequency(g_diagnostics.interference_hz,
                                            sampling_hz);
        float minimum_distance = 1e30f;
        for (uint8_t i = 0U; i < coarse->component_count; ++i) {
            float target_hz = coarse->fundamental_hz *
                              coarse->component[i].harmonic;
            float distance = gq1_absf(alias_hz - target_hz);
            if (distance < minimum_distance) minimum_distance = distance;
        }
        if (alias_hz < minimum_distance) minimum_distance = alias_hz;
        if (sampling_hz * 0.5f - alias_hz < minimum_distance)
            minimum_distance = sampling_hz * 0.5f - alias_hz;
        if (minimum_distance >= best_distance) {
            best_distance = minimum_distance;
            selected = g_final_rate_k[rate];
        }
    }
    return selected;
}

static void gq_observe_interference(void)
{
    GQ1_Result_t frame;
    float bin_hz;
    uint16_t first_bin;
    uint16_t peak_bin;

    g_diagnostics.interference_hz = 0.0f;
    g_diagnostics.interference_vpk = 0.0f;
    if (!gq_capture_frame(GQ_INTERFERENCE_SAMPLE_HZ, &frame, 0U))
        return;
    calculate_fft_spectrum(fifo_data_long_f, GQ1_SAMPLE_COUNT);
    bin_hz = frame.sampling_hz / (float)FFT_LENGTH;
    /* Include the FFT bin whose spectral window contains the lower limit. */
    first_bin = (uint16_t)floorf(GQ_INTERFERENCE_MIN_HZ / bin_hz);
    if (first_bin < 2U) first_bin = 2U;
    if (first_bin >= FFT_LENGTH / 2U - 1U)
        return;
    peak_bin = first_bin;
    for (uint16_t bin = first_bin + 1U;
         bin < FFT_LENGTH / 2U - 1U; ++bin) {
        if (fft_magnitude[bin] > fft_magnitude[peak_bin])
            peak_bin = bin;
    }
    g_diagnostics.interference_hz = gq_refine_tone_frequency(
        fifo_data_long_f, frame.sampling_hz, frame.mean_v,
        peak_bin * bin_hz, &g_diagnostics.interference_vpk);
    g_diagnostics.interference_vpk *= GQ_INPUT_SCALE;
    if (g_diagnostics.interference_vpk < GQ3_INTERFERENCE_VALID_VPK) {
        g_diagnostics.interference_hz = 0.0f;
        g_diagnostics.interference_vpk = 0.0f;
    }
}

static float gq_median(float *values, uint8_t count)
{
    for (uint8_t i = 1U; i < count; ++i) {
        float item = values[i];
        uint8_t j = i;
        while (j > 0U && values[j - 1U] > item) {
            values[j] = values[j - 1U];
            --j;
        }
        values[j] = item;
    }
    if ((count & 1U) != 0U) return values[count / 2U];
    return 0.5f * (values[count / 2U - 1U] + values[count / 2U]);
}

static uint8_t gq_solve_joint_system(
    float matrix[GQ_JOINT_MAX_COEFFICIENTS]
                [GQ_JOINT_MAX_COEFFICIENTS + 1U],
    uint8_t coefficient_count, float *solution)
{
    for (uint8_t pivot = 0U; pivot < coefficient_count; ++pivot) {
        uint8_t best_row = pivot;
        float best_value = gq1_absf(matrix[pivot][pivot]);

        for (uint8_t row = pivot + 1U; row < coefficient_count; ++row) {
            float candidate = gq1_absf(matrix[row][pivot]);
            if (candidate > best_value) {
                best_value = candidate;
                best_row = row;
            }
        }
        if (best_value <= 1.0e-6f)
            return 0U;
        if (best_row != pivot) {
            for (uint8_t column = pivot;
                 column <= coefficient_count; ++column) {
                float temporary = matrix[pivot][column];
                matrix[pivot][column] = matrix[best_row][column];
                matrix[best_row][column] = temporary;
            }
        }

        {
            float inverse = 1.0f / matrix[pivot][pivot];
            for (uint8_t column = pivot;
                 column <= coefficient_count; ++column)
                matrix[pivot][column] *= inverse;
        }
        for (uint8_t row = 0U; row < coefficient_count; ++row) {
            float factor;
            if (row == pivot)
                continue;
            factor = matrix[row][pivot];
            if (gq1_absf(factor) <= 1.0e-12f)
                continue;
            for (uint8_t column = pivot;
                 column <= coefficient_count; ++column)
                matrix[row][column] -= factor * matrix[pivot][column];
        }
    }

    for (uint8_t row = 0U; row < coefficient_count; ++row)
        solution[row] = matrix[row][coefficient_count];
    return 1U;
}

static uint8_t gq_fit_tones_joint(const float *samples, float sampling_hz,
                                  float fundamental_hz,
                                  const GQ1_Result_t *accepted,
                                  float nuisance_hz,
                                  GQ1_Component_t *measured,
                                  float *residual_v)
{
    static float matrix[GQ_JOINT_MAX_COEFFICIENTS]
                       [GQ_JOINT_MAX_COEFFICIENTS + 1U];
    float solution[GQ_JOINT_MAX_COEFFICIENTS] = {0.0f};
    float basis[GQ_JOINT_MAX_COEFFICIENTS];
    float frequencies[GQ_JOINT_MAX_TONES];
    float step_cos[GQ_JOINT_MAX_TONES];
    float step_sin[GQ_JOINT_MAX_TONES];
    float oscillator_cos[GQ_JOINT_MAX_TONES];
    float oscillator_sin[GQ_JOINT_MAX_TONES];
    float residual_power = 0.0f;
    uint8_t tone_count;
    uint8_t coefficient_count;

    if (samples == NULL || accepted == NULL || measured == NULL ||
        accepted->component_count == 0U ||
        accepted->component_count > GQ1_MAX_COMPONENTS ||
        sampling_hz <= 0.0f || fundamental_hz <= 0.0f)
        return 0U;

    tone_count = accepted->component_count;
    for (uint8_t tone = 0U; tone < accepted->component_count; ++tone) {
        frequencies[tone] = fundamental_hz *
            accepted->component[tone].harmonic;
        if (frequencies[tone] <= 0.0f ||
            frequencies[tone] >= sampling_hz * 0.5f)
            return 0U;
    }
    if (nuisance_hz > 1.0f && nuisance_hz < sampling_hz * 0.5f - 1.0f)
        frequencies[tone_count++] = nuisance_hz;
    coefficient_count = 1U + 2U * tone_count;

    memset(matrix, 0, sizeof(matrix));
    for (uint8_t tone = 0U; tone < tone_count; ++tone) {
        float angle_step = 2.0f * GQ1_PI * frequencies[tone] / sampling_hz;
        step_cos[tone] = cosf(angle_step);
        step_sin[tone] = sinf(angle_step);
        oscillator_cos[tone] = 1.0f;
        oscillator_sin[tone] = 0.0f;
    }

    for (uint16_t sample = 0U; sample < GQ1_SAMPLE_COUNT; ++sample) {
        basis[0] = 1.0f;
        for (uint8_t tone = 0U; tone < tone_count; ++tone) {
            basis[1U + 2U * tone] = oscillator_cos[tone];
            basis[2U + 2U * tone] = oscillator_sin[tone];
        }
        for (uint8_t row = 0U; row < coefficient_count; ++row) {
            matrix[row][coefficient_count] += basis[row] * samples[sample];
            for (uint8_t column = row;
                 column < coefficient_count; ++column)
                matrix[row][column] += basis[row] * basis[column];
        }
        for (uint8_t tone = 0U; tone < tone_count; ++tone) {
            float next_cos = oscillator_cos[tone] * step_cos[tone] -
                             oscillator_sin[tone] * step_sin[tone];
            oscillator_sin[tone] = oscillator_sin[tone] * step_cos[tone] +
                                   oscillator_cos[tone] * step_sin[tone];
            oscillator_cos[tone] = next_cos;
        }
    }
    for (uint8_t row = 1U; row < coefficient_count; ++row) {
        for (uint8_t column = 0U; column < row; ++column)
            matrix[row][column] = matrix[column][row];
    }
    if (!gq_solve_joint_system(matrix, coefficient_count, solution))
        return 0U;

    for (uint8_t tone = 0U; tone < accepted->component_count; ++tone) {
        measured[tone].harmonic = accepted->component[tone].harmonic;
        measured[tone].frequency_hz = frequencies[tone];
        measured[tone].cosine_v = solution[1U + 2U * tone];
        measured[tone].sine_v = solution[2U + 2U * tone];
        measured[tone].amplitude_v = sqrtf(
            measured[tone].cosine_v * measured[tone].cosine_v +
            measured[tone].sine_v * measured[tone].sine_v);
    }

    for (uint8_t tone = 0U; tone < tone_count; ++tone) {
        oscillator_cos[tone] = 1.0f;
        oscillator_sin[tone] = 0.0f;
    }
    for (uint16_t sample = 0U; sample < GQ1_SAMPLE_COUNT; ++sample) {
        float model = solution[0];
        for (uint8_t tone = 0U; tone < tone_count; ++tone) {
            float next_cos;
            model += solution[1U + 2U * tone] * oscillator_cos[tone] +
                     solution[2U + 2U * tone] * oscillator_sin[tone];
            next_cos = oscillator_cos[tone] * step_cos[tone] -
                       oscillator_sin[tone] * step_sin[tone];
            oscillator_sin[tone] = oscillator_sin[tone] * step_cos[tone] +
                                   oscillator_cos[tone] * step_sin[tone];
            oscillator_cos[tone] = next_cos;
        }
        {
            float error = samples[sample] - model;
            residual_power += error * error;
        }
    }
    if (residual_v != NULL)
        *residual_v = sqrtf(residual_power / (float)GQ1_SAMPLE_COUNT) *
                      GQ_INPUT_SCALE;
    return 1U;
}

static float gq_choose_fit_fundamental(float *frequency_values, uint8_t count,
                                       uint8_t *grid_locked)
{
    float estimate = gq_median(frequency_values, count);
    float grid_frequency = gq1_round_grid(estimate);

    *grid_locked = (gq1_absf(estimate - grid_frequency) <=
                    GQ_GRID_LOCK_TOLERANCE_HZ) ? 1U : 0U;
    return *grid_locked ? grid_frequency : estimate;
}

static float gq_refine_fit_fundamental(const float *samples,
                                       float sampling_hz,
                                       float initial_hz,
                                       const GQ1_Result_t *accepted,
                                       float nuisance_hz)
{
    static GQ1_Component_t probe[GQ1_MAX_COMPONENTS];
    float frequency_hz = initial_hz;
    float step_hz;
    uint8_t maximum_harmonic = 1U;

    for (uint8_t component = 0U;
         component < accepted->component_count; ++component) {
        if (accepted->component[component].harmonic > maximum_harmonic)
            maximum_harmonic = accepted->component[component].harmonic;
    }
    step_hz = sampling_hz / (float)GQ1_SAMPLE_COUNT /
              (2.0f * (float)maximum_harmonic);

    for (uint8_t refinement = 0U;
         refinement < GQ_FREQUENCY_REFINE_STEPS; ++refinement) {
        float candidate_hz[3] = {
            frequency_hz - step_hz, frequency_hz, frequency_hz + step_hz
        };
        float best_residual = 1.0e30f;
        float best_frequency = frequency_hz;

        for (uint8_t candidate = 0U; candidate < 3U; ++candidate) {
            float residual;
            if (gq_fit_tones_joint(samples, sampling_hz,
                                   candidate_hz[candidate], accepted,
                                   nuisance_hz, probe, &residual) &&
                residual < best_residual) {
                best_residual = residual;
                best_frequency = candidate_hz[candidate];
            }
        }
        frequency_hz = best_frequency;
        step_hz *= 0.5f;
    }
    return frequency_hz;
}

static void gq_print_unified_data(void)
{
    my_printf(&huart1, "GDATA question=%u signal=%s state=%s reason=%s ",
              g_active_question, gq1_signal_name(),
              g_diagnostics.state, g_diagnostics.reason);
    my_printf(&huart1,
              "rawMin=%u rawMax=%u span=%u clip=%u inputVpp=%.6f inputRms=%.6f ",
              g_diagnostics.raw_min, g_diagnostics.raw_max,
              g_diagnostics.raw_span, g_diagnostics.clip_count,
              g_diagnostics.input_vpp_v, g_diagnostics.input_rms_v);
    my_printf(&huart1,
              "candidates=%u initialF0=%.1f refinedF0=%.1f coarseComponents=%u ",
              g_diagnostics.candidate_count, g_diagnostics.initial_f0_hz,
              g_diagnostics.refined_f0_hz,
              g_diagnostics.coarse_components);
    my_printf(&huart1,
              "valid=%u f0=%.1f Upp=%.6f Urms=%.6f lines=%u elapsed=%lu captures=%u residual=%.6f selectedK=%u\r\n",
              g_result.valid, g_result.fundamental_hz, g_result.vpp_v,
              g_result.rms_v, g_result.component_count,
              (unsigned long)g_result.elapsed_ms, g_diagnostics.captures,
              g_diagnostics.residual_v, g_diagnostics.selected_k);
}

static int gq_measurement_failed(uint32_t start_tick, const char *state,
                                 const char *reason)
{
    g_diagnostics.state = state;
    g_diagnostics.reason = reason;
    g_result.elapsed_ms = HAL_GetTick() - start_tick;
    g_last_measure_tick = HAL_GetTick();
    my_printf(&huart1, "G4096 failed state=%s reason=%s\r\n", state, reason);
    my_printf(&huart1,
              "GDIAG state=%s reason=%s elapsed=%lums captures=%u\r\n",
              state, reason, (unsigned long)g_result.elapsed_ms,
              g_diagnostics.captures);
    gq_print_unified_data();
    if (g_active_question == 3U)
        g_gq3_frame_export_requested = 0U;
    return 0;
}

static uint8_t gq_verify_components(const GQ1_Result_t *coarse,
                                    GQ1_Result_t *accepted)
{
    uint8_t hits[GQ1_MAX_COMPONENTS][GQ_VERIFY_RATE_COUNT] = {{0U}};
    float peak_percent[GQ1_MAX_COMPONENTS][GQ_VERIFY_RATE_COUNT] = {{0.0f}};
    uint8_t accepted_count = 0U;

    memset(accepted, 0, sizeof(*accepted));
    accepted->fundamental_hz = coarse->fundamental_hz;
    for (uint8_t rate = 0U; rate < GQ_VERIFY_RATE_COUNT; ++rate) {
        float requested_hz = coarse->fundamental_hz * g_verify_rate_k[rate];
        uint8_t rate_reported = 0U;
        for (uint8_t frame_index = 0U;
             frame_index < GQ_VERIFY_FRAME_COUNT; ++frame_index) {
            static GQ1_Result_t frame;
            float base_frequency;
            float base_cosine;
            float base_sine;
            float base_amplitude;

            if (!gq_capture_frame(requested_hz, &frame, 0U))
                continue;
            if (!rate_reported) {
                my_printf(&huart1, "GRATE %u K=%u Fs=%.1fHz\r\n",
                          rate, g_verify_rate_k[rate], frame.sampling_hz);
                rate_reported = 1U;
            }
            calculate_fft_spectrum(fifo_data_long_f, GQ1_SAMPLE_COUNT);
            if (!gq_measure_peak_near(coarse->fundamental_hz,
                                      frame.sampling_hz, frame.mean_v,
                                      &base_frequency, &base_cosine,
                                      &base_sine, &base_amplitude))
                continue;

            for (uint8_t component = 0U;
                 component < coarse->component_count; ++component) {
                float expected_hz = coarse->fundamental_hz *
                                    coarse->component[component].harmonic;
                float found_hz;
                float cosine_v;
                float sine_v;
                float amplitude_v;
                float relative;
                if (!gq_measure_peak_near(expected_hz, frame.sampling_hz,
                                          frame.mean_v, &found_hz,
                                          &cosine_v, &sine_v, &amplitude_v))
                    continue;
                relative = (base_amplitude > 1e-9f)
                         ? amplitude_v / base_amplitude : 0.0f;
                if (relative * 100.0f >
                    peak_percent[component][rate])
                    peak_percent[component][rate] = relative * 100.0f;
                if (amplitude_v >= GQ1_ABSOLUTE_LINE_THRESHOLD_V &&
                    (coarse->component[component].harmonic == 1U ||
                     relative >= GQ1_RELATIVE_LINE_THRESHOLD))
                    ++hits[component][rate];
            }
        }
    }

    for (uint8_t component = 0U;
         component < coarse->component_count; ++component) {
        uint8_t valid_rates = 0U;
        uint8_t accepted_component;
        for (uint8_t rate = 0U; rate < GQ_VERIFY_RATE_COUNT; ++rate) {
            if (hits[component][rate] >= GQ_MIN_VALID_FRAMES)
                ++valid_rates;
        }
        accepted_component =
            (coarse->component[component].harmonic == 1U ||
             valid_rates >= GQ_MIN_VALID_FRAMES) ? 1U : 0U;
        my_printf(&huart1,
                  "GVOTE H%u hits=%u/%u/%u peak=%.2f/%.2f/%.2f%% accepted=%u\r\n",
                  coarse->component[component].harmonic,
                  hits[component][0], hits[component][1], hits[component][2],
                  peak_percent[component][0], peak_percent[component][1],
                  peak_percent[component][2], accepted_component);
        if (accepted_component && accepted_count < GQ1_MAX_COMPONENTS)
            accepted->component[accepted_count++] =
                coarse->component[component];
    }
    accepted->component_count = accepted_count;
    return accepted_count;
}

static uint8_t gq_final_fit(const GQ1_Result_t *accepted, uint16_t selected_k,
                            GQ1_Result_t *result)
{
    float frequency_values[GQ_FINAL_FRAME_COUNT] = {0.0f};
    static float amplitude_values[GQ1_MAX_COMPONENTS][GQ_FINAL_FRAME_COUNT];
    float phase_cosine[GQ1_MAX_COMPONENTS] = {0.0f};
    float phase_sine[GQ1_MAX_COMPONENTS] = {0.0f};
    float residual_sum = 0.0f;
    uint8_t valid_frames = 0U;
    float requested_hz = accepted->fundamental_hz * selected_k;

    memset(amplitude_values, 0, sizeof(amplitude_values));
    memset(result, 0, sizeof(*result));
    for (uint8_t frame_index = 0U;
         frame_index < GQ_FINAL_FRAME_COUNT; ++frame_index) {
        static GQ1_Result_t frame;
        static GQ1_Component_t measured[GQ1_MAX_COMPONENTS];
        float component_fundamental_hz[GQ1_MAX_COMPONENTS] = {0.0f};
        float coherent_fundamental_hz;
        float nuisance_hz = 0.0f;
        float residual;
        uint8_t valid = 1U;
        uint8_t grid_locked;

        memset(measured, 0, sizeof(measured));
        if (!gq_capture_frame(requested_hz, &frame, 0U)) {
            my_printf(&huart1, "GFRAME %u valid=0 capture=0\r\n",
                      frame_index);
            continue;
        }
        calculate_fft_spectrum(fifo_data_long_f, GQ1_SAMPLE_COUNT);
        for (uint8_t component = 0U;
             component < accepted->component_count; ++component) {
            float expected_hz = accepted->fundamental_hz *
                                accepted->component[component].harmonic;
            if (!gq_measure_peak_near(
                    expected_hz, frame.sampling_hz, frame.mean_v,
                    &measured[component].frequency_hz,
                    &measured[component].cosine_v,
                    &measured[component].sine_v,
                    &measured[component].amplitude_v)) {
                valid = 0U;
                break;
            }
            measured[component].harmonic =
                accepted->component[component].harmonic;
            component_fundamental_hz[component] =
                measured[component].frequency_hz /
                (float)measured[component].harmonic;
        }
        if (!valid) {
            my_printf(&huart1,
                      "GFRAME %u valid=0 Fs=%.1fHz rawRms=%.6fV\r\n",
                      frame_index, frame.sampling_hz, frame.rms_v);
            continue;
        }

        coherent_fundamental_hz = gq_choose_fit_fundamental(
            component_fundamental_hz, accepted->component_count,
            &grid_locked);
        if (g_active_question == 3U &&
            g_diagnostics.interference_hz > 0.0f)
            nuisance_hz = gq_alias_frequency(
                g_diagnostics.interference_hz, frame.sampling_hz);
        if (!grid_locked)
            coherent_fundamental_hz = gq_refine_fit_fundamental(
                fifo_data_long_f, frame.sampling_hz,
                coherent_fundamental_hz, accepted, nuisance_hz);
        /* Solve DC, every target harmonic and the optional interference
           alias together. This prevents finite-record cross leakage from
           biasing target amplitudes or the adaptive notch subtraction. */
        if (!gq_fit_tones_joint(fifo_data_long_f, frame.sampling_hz,
                                coherent_fundamental_hz, accepted,
                                nuisance_hz, measured, &residual)) {
            my_printf(&huart1,
                      "GFRAME %u valid=0 Fs=%.1fHz jointFit=0\r\n",
                      frame_index, frame.sampling_hz);
            continue;
        }

        {
            float base_phase = atan2f(measured[0].sine_v,
                                      measured[0].cosine_v);
            frequency_values[valid_frames] = coherent_fundamental_hz;
            residual_sum += residual;
            for (uint8_t component = 0U;
                 component < accepted->component_count; ++component) {
                float phase = atan2f(measured[component].sine_v,
                                     measured[component].cosine_v);
                float relative_phase = phase -
                    measured[component].harmonic * base_phase;
                float amplitude = measured[component].amplitude_v;
                amplitude_values[component][valid_frames] = amplitude;
                phase_cosine[component] += amplitude * cosf(relative_phase);
                phase_sine[component] += amplitude * sinf(relative_phase);
            }
            my_printf(&huart1,
                      "GFRAME %u valid=1 f0=%.1fHz rawRms=%.6fV residual=%.6fV\r\n",
                      frame_index, frequency_values[valid_frames],
                      frame.rms_v, residual);
        }
        result->sampling_hz = frame.sampling_hz;
        ++valid_frames;
    }

    g_diagnostics.final_valid_frames = valid_frames;
    if (valid_frames < GQ_MIN_VALID_FRAMES)
        return 0U;

    result->fundamental_hz =
        gq1_round_grid(gq_median(frequency_values, valid_frames));
    result->component_count = accepted->component_count;
    result->calibrated = 1U;
    for (uint8_t component = 0U;
         component < accepted->component_count; ++component) {
        float measured_amplitude = gq_median(amplitude_values[component],
                                             valid_frames);
        float component_frequency = gq1_round_grid(
            result->fundamental_hz *
            accepted->component[component].harmonic);
        float amplitude;
        float relative_phase = atan2f(phase_sine[component],
                                      phase_cosine[component]);
        uint8_t component_calibrated;

        amplitude = gq1_apply_calibration(component_frequency,
                                          measured_amplitude,
                                          &component_calibrated);
        if (!component_calibrated)
            result->calibrated = 0U;
        result->component[component].harmonic =
            accepted->component[component].harmonic;
        result->component[component].frequency_hz = component_frequency;
        result->component[component].amplitude_v = amplitude;
        result->component[component].cosine_v =
            amplitude * cosf(relative_phase);
        result->component[component].sine_v =
            amplitude * sinf(relative_phase);
        result->rms_v += amplitude * amplitude * 0.5f;
    }
    result->rms_v = sqrtf(result->rms_v);
    result->vpp_v = gq1_reconstruct_vpp(result);
    g_diagnostics.residual_v = residual_sum / (float)valid_frames;
    result->valid = 1U;
    return 1U;
}

#if 0 /* Legacy fixed-rate interference cancellation path. */
static void gq3_find_interference(const float *samples, float sampling_hz,
                                  float mean_v, float *frequency_hz,
                                  float *amplitude_v)
{
    float bin_hz = sampling_hz / (float)FFT_LENGTH;
    GQ1_Peak_t target_peaks[GQ1_MAX_PEAK_CANDIDATES];
    GQ1_Result_t target_result;
    uint8_t target_peak_count;
    uint16_t first_bin = 2U;
    uint16_t last_bin = FFT_LENGTH / 2U - 2U;
    uint16_t peak_bin = first_bin;
    uint8_t peak_found = 0U;
    float offset = 0.0f;

    *frequency_hz = 0.0f;
    *amplitude_v = 0.0f;
    if (first_bin >= last_bin)
        return;

    memset(&target_result, 0, sizeof(target_result));
    target_result.sampling_hz = sampling_hz;
    target_result.mean_v = mean_v;
    target_peak_count = gq1_collect_peaks(sampling_hz, mean_v, target_peaks);
    if (target_peak_count > 0U)
        gq1_select_harmonics(target_peaks, target_peak_count, sampling_hz,
                             &target_result);

    for (uint16_t bin = first_bin; bin <= last_bin; ++bin) {
        uint8_t target_bin = 0U;
        float bin_frequency_hz = (float)bin * bin_hz;
        for (uint8_t i = 0U; i < target_result.component_count; ++i) {
            if (gq1_absf(bin_frequency_hz -
                         target_result.component[i].frequency_hz) <=
                (float)GQ3_TARGET_EXCLUSION_BINS * bin_hz) {
                target_bin = 1U;
                break;
            }
        }
        if (target_bin)
            continue;
        if (!peak_found || fft_magnitude[bin] > fft_magnitude[peak_bin]) {
            peak_bin = bin;
            peak_found = 1U;
        }
    }
    if (!peak_found)
        return;
    if (peak_bin > first_bin && peak_bin < last_bin) {
        float denominator = fft_magnitude[peak_bin - 1U] -
                            2.0f * fft_magnitude[peak_bin] +
                            fft_magnitude[peak_bin + 1U];
        if (gq1_absf(denominator) > 1e-10f)
            offset = 0.5f * (fft_magnitude[peak_bin - 1U] -
                              fft_magnitude[peak_bin + 1U]) / denominator;
    }
    if (offset > 0.5f) offset = 0.5f;
    if (offset < -0.5f) offset = -0.5f;
    *frequency_hz = ((float)peak_bin + offset) * bin_hz;
    {
        float cosine_v;
        float sine_v;
        gq1_measure_tone(samples, *frequency_hz, sampling_hz, mean_v,
                         &cosine_v, &sine_v, amplitude_v);
    }
}

static void gq3_filter_capture(float sampling_hz)
{
    float sum = 0.0f;
    float squared_sum = 0.0f;
    float minimum = 1e30f;
    float maximum = -1e30f;
    float mean_v;

    memset(&g_gq3_diagnostics, 0, sizeof(g_gq3_diagnostics));
    memcpy(g_gq3_raw_frame, fifo_data_long_f, sizeof(g_gq3_raw_frame));
    for (uint16_t i = 0U; i < GQ1_SAMPLE_COUNT; ++i) {
        float sample = g_gq3_raw_frame[i];
        sum += sample;
        if (sample < minimum) minimum = sample;
        if (sample > maximum) maximum = sample;
        if (gq1_absf(sample) >= GQ3_CLIP_LEVEL_V)
            ++g_gq3_diagnostics.clip_count;
    }
    mean_v = sum / (float)GQ1_SAMPLE_COUNT;
    for (uint16_t i = 0U; i < GQ1_SAMPLE_COUNT; ++i) {
        float centered = g_gq3_raw_frame[i] - mean_v;
        squared_sum += centered * centered;
    }
    g_gq3_diagnostics.raw_vpp_v = (maximum - minimum) * GQ_INPUT_SCALE;
    g_gq3_diagnostics.raw_rms_v =
        sqrtf(squared_sum / (float)GQ1_SAMPLE_COUNT) * GQ_INPUT_SCALE;

    calculate_fft_spectrum(g_gq3_raw_frame, GQ1_SAMPLE_COUNT);
    gq3_find_interference(g_gq3_raw_frame, sampling_hz, mean_v,
                          &g_gq3_diagnostics.interference_hz,
                          &g_gq3_diagnostics.interference_raw_vpk);
    g_gq3_diagnostics.interference_valid =
        (g_gq3_diagnostics.interference_raw_vpk >=
         GQ3_INTERFERENCE_VALID_VPK) ? 1U : 0U;
    if (!g_gq3_diagnostics.interference_valid) {
        g_gq3_diagnostics.interference_hz = 0.0f;
        g_gq3_diagnostics.interference_raw_vpk = 0.0f;
    }

    if (g_gq3_diagnostics.interference_valid) {
        g_gq3_diagnostics.interference_raw_vpk =
            gq3_cancel_sine_tone(g_gq3_raw_frame, GQ1_SAMPLE_COUNT,
                                  sampling_hz,
                                  g_gq3_diagnostics.interference_hz,
                                  mean_v, fifo_data_long_f);
    } else {
        memcpy(fifo_data_long_f, g_gq3_raw_frame, sizeof(g_gq3_raw_frame));
    }
    gq3_iir_lowpass_580k(fifo_data_long_f, GQ1_SAMPLE_COUNT, fft_input_buffer);
    memcpy(fifo_data_long_f, fft_input_buffer,
           GQ1_SAMPLE_COUNT * sizeof(float));
}
#endif

static int gq1_run_measurement(void)
{
    static GQ1_Result_t coarse;
    static GQ1_Result_t accepted;
    static GQ1_Peak_t peaks[GQ1_MAX_PEAK_CANDIDATES];
    uint8_t peak_count;
    uint8_t minimum_components = (g_active_question == 3U) ? 2U : 1U;
    uint32_t start_tick = HAL_GetTick();

    memset(&g_result, 0, sizeof(g_result));
    memset(&g_diagnostics, 0, sizeof(g_diagnostics));
    memset(&g_gq3_diagnostics, 0, sizeof(g_gq3_diagnostics));
    g_diagnostics.state = "invalid";
    g_diagnostics.reason = "none";
    my_printf(&huart1,
              "GCFG question=%u channel=AD1 N=%u coarseFs=%.0fHz inputScale=%.3f calibrationPoints=%u\r\n",
              g_active_question, GQ1_SAMPLE_COUNT, GQ1_CAPTURE_SAMPLE_HZ,
              GQ_INPUT_SCALE, GQ1_CALIBRATION_POINT_COUNT);
    my_printf(&huart1, "G4096 start question=%u signal=%s\r\n",
              g_active_question, gq1_signal_name());

    if (!gq_capture_frame(GQ1_CAPTURE_SAMPLE_HZ, &coarse, 1U))
        return gq_measurement_failed(start_tick, "capture_failed",
                                     "coarse_capture");
    my_printf(&huart1, "GFPGA expectedLong=1 match=1 Fs=%.1fHz\r\n",
              coarse.sampling_hz);
    my_printf(&huart1,
              "GADC rawMin=%u rawMax=%u span=%u clip=%u inputVpp=%.6fV inputRms=%.6fV\r\n",
              g_diagnostics.raw_min, g_diagnostics.raw_max,
              g_diagnostics.raw_span, g_diagnostics.clip_count,
              g_diagnostics.input_vpp_v, g_diagnostics.input_rms_v);
    if (g_diagnostics.clip_count != 0U)
        return gq_measurement_failed(start_tick, "clipped",
                                     "coarse_analysis");

    calculate_fft_spectrum(fifo_data_long_f, GQ1_SAMPLE_COUNT);
    peak_count = gq1_collect_peaks(coarse.sampling_hz, coarse.mean_v, peaks);
    if (peak_count == 0U)
        return gq_measurement_failed(start_tick, "no_signal",
                                     "coarse_analysis");
    gq1_select_harmonics(peaks, peak_count, coarse.sampling_hz, &coarse);
    g_diagnostics.candidate_count = peak_count;
    g_diagnostics.initial_f0_hz = peaks[0].frequency_hz;
    g_diagnostics.refined_f0_hz = coarse.fundamental_hz;
    g_diagnostics.coarse_components = coarse.component_count;
    my_printf(&huart1,
              "GCOARSE candidates=%u initialF0=%.1fHz refinedF0=%.1fHz components=%u\r\n",
              peak_count, peaks[0].frequency_hz, coarse.fundamental_hz,
              coarse.component_count);
    for (uint8_t candidate = 0U; candidate < peak_count; ++candidate) {
        my_printf(&huart1, "GCAND %u f=%.1fHz amp=%.6fVpk\r\n",
                  candidate, peaks[candidate].frequency_hz,
                  peaks[candidate].amplitude_v * GQ_INPUT_SCALE);
    }
    if (coarse.component_count < minimum_components)
        return gq_measurement_failed(start_tick, "no_signal",
                                     "harmonic_structure");
    for (uint8_t component = 0U;
         component < coarse.component_count; ++component) {
        if (coarse.component[component].harmonic > GQ_MAX_HARMONIC)
            return gq_measurement_failed(start_tick, "no_signal",
                                         "harmonic_structure");
    }

    if (gq_verify_components(&coarse, &accepted) < minimum_components)
        return gq_measurement_failed(start_tick, "no_signal",
                                     "component_count");

    gq_observe_interference();
    my_printf(&huart1, "GINT present=%u f=%.1fHz amp=%.6fVpk\r\n",
              (g_diagnostics.interference_hz > 0.0f) ? 1U : 0U,
              g_diagnostics.interference_hz,
              g_diagnostics.interference_vpk);
    g_diagnostics.selected_k = gq_select_final_k(&accepted);
    if (!gq_final_fit(&accepted, g_diagnostics.selected_k, &g_result)) {
        my_printf(&huart1, "GFIT valid=%u/%u selectedK=%u\r\n",
                  g_diagnostics.final_valid_frames, GQ_FINAL_FRAME_COUNT,
                  g_diagnostics.selected_k);
        return gq_measurement_failed(start_tick, "fit_unreliable",
                                     "final_fit");
    }

    if (g_diagnostics.selected_k == GQ_ESCAPE_RATE_K) {
        static GQ1_Result_t reference;
        float reference_sampling_hz =
            accepted.fundamental_hz * GQ_RATE_K2;
        float reference_alias_hz = gq_alias_frequency(
            g_diagnostics.interference_hz, reference_sampling_hz);
        float line_guard_hz = accepted.fundamental_hz * 0.5f;
        uint8_t reference_components = 0U;

        for (uint8_t component = 0U;
             component < accepted.component_count; ++component) {
            float target_hz = accepted.fundamental_hz *
                accepted.component[component].harmonic;
            if (gq1_absf(reference_alias_hz - target_hz) >=
                line_guard_hz)
                ++reference_components;
        }
        if (reference_components > 0U &&
            reference_components < accepted.component_count) {
            uint8_t primary_valid_frames =
                g_diagnostics.final_valid_frames;
            float primary_residual_v = g_diagnostics.residual_v;
            uint8_t merged_components = 0U;

            if (gq_final_fit(&accepted, GQ_RATE_K2, &reference)) {
                g_result.rms_v = 0.0f;
                for (uint8_t component = 0U;
                     component < g_result.component_count; ++component) {
                    float target_hz = accepted.fundamental_hz *
                        accepted.component[component].harmonic;
                    if (gq1_absf(reference_alias_hz - target_hz) >=
                        line_guard_hz) {
                        g_result.component[component] =
                            reference.component[component];
                        ++merged_components;
                    }
                    g_result.rms_v +=
                        g_result.component[component].amplitude_v *
                        g_result.component[component].amplitude_v * 0.5f;
                }
                g_result.rms_v = sqrtf(g_result.rms_v);
                g_result.vpp_v = gq1_reconstruct_vpp(&g_result);
            }
            g_diagnostics.final_valid_frames = primary_valid_frames;
            g_diagnostics.residual_v = primary_residual_v;
            my_printf(&huart1,
                      "GHYBRID referenceK=%u merged=%u\r\n",
                      GQ_RATE_K2, merged_components);
        }
    }

    g_result.elapsed_ms = HAL_GetTick() - start_tick;
    g_result.valid = 1U;
    g_diagnostics.state = "ok";
    g_diagnostics.reason = "none";
    g_last_measure_tick = HAL_GetTick();
    my_printf(&huart1, "GFIT valid=%u/%u selectedK=%u\r\n",
              g_diagnostics.final_valid_frames, GQ_FINAL_FRAME_COUNT,
              g_diagnostics.selected_k);
    my_printf(&huart1,
              "G4096 ok f0=%.1fHz Upp=%.6fV Urms=%.6fV lines=%u\r\n",
              g_result.fundamental_hz, g_result.vpp_v, g_result.rms_v,
              g_result.component_count);
    for (uint8_t component = 0U;
         component < g_result.component_count; ++component) {
        float phase_deg = atan2f(g_result.component[component].sine_v,
                                 g_result.component[component].cosine_v) *
                          180.0f / GQ1_PI;
        my_printf(&huart1,
                  "H%u: %.1fHz, %.6fVpk, phase=%.1fdeg\r\n",
                  g_result.component[component].harmonic,
                  g_result.component[component].frequency_hz,
                  g_result.component[component].amplitude_v, phase_deg);
    }
    my_printf(&huart1,
              "GDIAG state=ok reason=none elapsed=%lums captures=%u residual=%.6fV\r\n",
              (unsigned long)g_result.elapsed_ms, g_diagnostics.captures,
              g_diagnostics.residual_v);
    gq_print_unified_data();
    my_printf(&huart1,
              "%s %s: %lu ms, Fs=%.0f Hz, F1=%.0f Hz, Vpp=%.4f V, RMS=%.4f V, lines=%u, calibrated=%u\r\n",
              gq1_serial_prefix(), gq1_signal_name(),
              (unsigned long)g_result.elapsed_ms, g_result.sampling_hz,
              g_result.fundamental_hz, g_result.vpp_v, g_result.rms_v,
              g_result.component_count, g_result.calibrated);

    if (g_active_question == 3U) {
        ++g_gq3_frame_number;
        memcpy(g_gq3_raw_frame, fifo_data_long_f, sizeof(g_gq3_raw_frame));
        g_gq3_diagnostics.raw_vpp_v = g_diagnostics.input_vpp_v;
        g_gq3_diagnostics.raw_rms_v = g_diagnostics.input_rms_v;
        g_gq3_diagnostics.interference_hz =
            g_diagnostics.interference_hz;
        g_gq3_diagnostics.interference_raw_vpk =
            g_diagnostics.interference_vpk;
        g_gq3_diagnostics.clip_count = g_diagnostics.clip_count;
        my_printf(&huart1,
                  "GQ3_RESULT raw_vpp=%.6f,raw_rms=%.6f,model_vpp=%.6f,model_rms=%.6f,F1=%.1f,lines=%u,elapsed_ms=%lu,valid=1\r\n",
                  g_gq3_diagnostics.raw_vpp_v,
                  g_gq3_diagnostics.raw_rms_v, g_result.vpp_v,
                  g_result.rms_v, g_result.fundamental_hz,
                  g_result.component_count,
                  (unsigned long)g_result.elapsed_ms);
        my_printf(&huart1,
                  "GQ3_REJECT method=multirate_model,UJF=%.1f,UJrawVpk=%.6f,clip_count=%u\r\n",
                  g_diagnostics.interference_hz,
                  g_diagnostics.interference_vpk,
                  g_diagnostics.clip_count);
    }
    return 1;
}

#if 0 /* Replaced by the multi-rate, multi-frame direct-AD1 workflow. */
static int gq1_run_measurement_legacy(void)
{
    GQ1_Peak_t peaks[GQ1_MAX_PEAK_CANDIDATES];
    float sum = 0.0f;
    float squared_sum = 0.0f;
    float raw_minimum = 1e30f;
    float raw_maximum = -1e30f;
    uint32_t start_tick = HAL_GetTick();

    memset(&g_result, 0, sizeof(g_result));
    if (!ad_capture_long_frame(GQ_COMMON_CAPTURE_CHANNEL,
                               GQ1_CAPTURE_SAMPLE_HZ,
                               FREQ_MODE_SAMPLING)) {
        my_printf(&huart1,
                  "%s %s 4096-point FPGA capture failed; load matching FPGA image.\r\n",
                  gq1_serial_prefix(), gq1_signal_name());
        if (g_active_question == 3U)
            g_gq3_frame_export_requested = 0U;
        return 0;
    }
    g_result.sampling_hz =
        get_adc_fft_sampling_frequency(GQ_COMMON_CAPTURE_CHANNEL);
    if (g_result.sampling_hz <= 0.0f) return 0;

    if (g_active_question == 3U) {
        ++g_gq3_frame_number;
        gq3_filter_capture(g_result.sampling_hz);
    }

    for (uint16_t i = 0U; i < GQ1_SAMPLE_COUNT; ++i)
        sum += fifo_data_long_f[i];
    g_result.mean_v = sum / (float)GQ1_SAMPLE_COUNT;
    for (uint16_t i = 0U; i < GQ1_SAMPLE_COUNT; ++i) {
        float centered = fifo_data_long_f[i] - g_result.mean_v;
        squared_sum += centered * centered;
        if (fifo_data_long_f[i] < raw_minimum)
            raw_minimum = fifo_data_long_f[i];
        if (fifo_data_long_f[i] > raw_maximum)
            raw_maximum = fifo_data_long_f[i];
    }
    g_result.rms_v = sqrtf(squared_sum / (float)GQ1_SAMPLE_COUNT) *
                     GQ_INPUT_SCALE;

    calculate_fft_spectrum(fifo_data_long_f, GQ1_SAMPLE_COUNT);
    uint8_t peak_count = gq1_collect_peaks(g_result.sampling_hz,
                                           g_result.mean_v, peaks);
    if (g_active_question == 3U &&
        g_gq3_diagnostics.interference_valid) {
        float cosine_v;
        float sine_v;
        gq1_measure_tone(fifo_data_long_f,
                         g_gq3_diagnostics.interference_hz,
                         g_result.sampling_hz, g_result.mean_v,
                         &cosine_v, &sine_v,
                         &g_gq3_diagnostics.interference_filtered_vpk);
        g_gq3_diagnostics.interference_raw_vpk *= GQ_INPUT_SCALE;
        g_gq3_diagnostics.interference_filtered_vpk *= GQ_INPUT_SCALE;
        g_gq3_diagnostics.rejection_db = 20.0f * log10f(
            g_gq3_diagnostics.interference_raw_vpk /
            ((g_gq3_diagnostics.interference_filtered_vpk > 1e-9f) ?
             g_gq3_diagnostics.interference_filtered_vpk : 1e-9f));
    }
#if GQ1_RAW_DIAGNOSTICS
    my_printf(&huart1,
              "%s RAW,VPP=%.6f,RMS=%.6f,peaks=%u\\r\\n",
              gq1_serial_prefix(), raw_maximum - raw_minimum,
              sqrtf(squared_sum / (float)GQ1_SAMPLE_COUNT), peak_count);
    for (uint8_t i = 0U; i < peak_count && i < 3U; ++i) {
        my_printf(&huart1, "%s RAW_PEAK,%u,%.1f,%.6f\\r\\n",
                  gq1_serial_prefix(), i + 1U,
                  peaks[i].frequency_hz, peaks[i].amplitude_v);
    }
    uint16_t raw_bad_count = 0U;
    for (uint16_t i = 1U; i + 1U < GQ1_SAMPLE_COUNT; ++i) {
        if (gq1_absf(fifo_data_long_f[i] - g_result.mean_v) <=
            GQ1_RAW_BAD_THRESHOLD_V)
            continue;
        if (raw_bad_count < GQ1_RAW_BAD_REPORT_LIMIT) {
            my_printf(&huart1,
                      "%s RAW_BAD,%u,%.6f,%.6f,%.6f\\r\\n",
                      gq1_serial_prefix(), i, fifo_data_long_f[i - 1U],
                      fifo_data_long_f[i], fifo_data_long_f[i + 1U]);
        }
        ++raw_bad_count;
    }
    my_printf(&huart1, "%s RAW_BAD_COUNT,%u\\r\\n",
              gq1_serial_prefix(), raw_bad_count);
#endif
    if (!gq1_select_harmonics(peaks, peak_count, g_result.sampling_hz,
                              &g_result))
        return 0;

    if (g_result.calibrated) {
        float corrected_power = 0.0f;
        for (uint8_t i = 0U; i < g_result.component_count; ++i) {
            corrected_power += g_result.component[i].amplitude_v *
                               g_result.component[i].amplitude_v * 0.5f;
        }
        g_result.rms_v = sqrtf(corrected_power);
    }

    g_result.vpp_v = gq1_reconstruct_vpp(&g_result);
    g_result.elapsed_ms = HAL_GetTick() - start_tick;
    g_result.valid = 1U;
    g_last_measure_tick = HAL_GetTick();

    my_printf(&huart1,
              "%s %s: %lu ms, Fs=%.0f Hz, F1=%.0f Hz, Vpp=%.4f V, RMS=%.4f V, lines=%u, calibrated=%u\r\n",
              gq1_serial_prefix(), gq1_signal_name(),
              (unsigned long)g_result.elapsed_ms, g_result.sampling_hz,
              g_result.fundamental_hz, g_result.vpp_v, g_result.rms_v,
              g_result.component_count, g_result.calibrated);
    for (uint8_t i = 0U; i < g_result.component_count; ++i) {
        my_printf(&huart1, "%s L%u: %.0f Hz, %.4f Vpk\r\n",
                  gq1_serial_prefix(), i + 1U,
                  g_result.component[i].frequency_hz,
                  g_result.component[i].amplitude_v);
    }
    if (g_active_question == 3U) {
        my_printf(&huart1, "GQ3_META frame=%lu,Fs=%.0f,N=%u\r\n",
              (unsigned long)g_gq3_frame_number, g_result.sampling_hz,
              GQ1_SAMPLE_COUNT);
        my_printf(&huart1,
              "GQ3_RESULT raw_vpp=%.6f,raw_rms=%.6f,filt_vpp=%.6f,filt_rms=%.6f,F1=%.1f,lines=%u,elapsed_ms=%lu,valid=%u\r\n",
              g_gq3_diagnostics.raw_vpp_v,
              g_gq3_diagnostics.raw_rms_v, g_result.vpp_v,
              g_result.rms_v, g_result.fundamental_hz,
              g_result.component_count, (unsigned long)g_result.elapsed_ms,
              g_result.valid);
        my_printf(&huart1,
              "GQ3_LINES L1F=%.1f,L1Vpk=%.6f,L2F=%.1f,L2Vpk=%.6f,L3F=%.1f,L3Vpk=%.6f\r\n",
              g_result.component[0].frequency_hz,
              g_result.component[0].amplitude_v,
              g_result.component[1].frequency_hz,
              g_result.component[1].amplitude_v,
              g_result.component[2].frequency_hz,
              g_result.component[2].amplitude_v);
        my_printf(&huart1,
              "GQ3_REJECT UJF=%.1f,UJrawVpk=%.6f,UJfiltVpk=%.6f,att_db=%.2f,clip_count=%u\r\n",
              g_gq3_diagnostics.interference_hz,
              g_gq3_diagnostics.interference_raw_vpk,
              g_gq3_diagnostics.interference_filtered_vpk,
              g_gq3_diagnostics.rejection_db,
              g_gq3_diagnostics.clip_count);
    }
    return 1;
}
#endif

#if 0 /* Used only by the legacy raw-frame graph. */
static float gq1_interpolate_sample(float position)
{
    uint16_t index = (uint16_t)position;
    float fraction = position - (float)index;
    if (index >= GQ1_SAMPLE_COUNT - 1U) index = GQ1_SAMPLE_COUNT - 2U;
    return fifo_data_long_f[index] +
           (fifo_data_long_f[index + 1U] - fifo_data_long_f[index]) * fraction;
}
#endif

static void gq1_prepare_time_graph(void)
{
    float minimum = 1e30f;
    float maximum = -1e30f;
    static float values[GQ1_GRAPH_POINTS];

    if (!g_result.valid || g_result.fundamental_hz <= 0.0f) {
        memset(g_graph_data, 0, sizeof(g_graph_data));
        return;
    }
    for (uint16_t point = 0U; point < GQ1_GRAPH_POINTS; ++point) {
        float theta = 2.0f * GQ1_PI * g_cycle_count * point /
                      (float)(GQ1_GRAPH_POINTS - 1U);
        float value = 0.0f;
        for (uint8_t component = 0U;
             component < g_result.component_count; ++component) {
            float angle = theta * g_result.component[component].harmonic;
            value += g_result.component[component].cosine_v * cosf(angle) +
                     g_result.component[component].sine_v * sinf(angle);
        }
        values[point] = value;
        if (value < minimum) minimum = value;
        if (value > maximum) maximum = value;
    }
    {
        float range = maximum - minimum;
        if (range < 1e-6f) range = 1.0f;
        for (uint16_t point = 0U; point < GQ1_GRAPH_POINTS; ++point) {
            float normalized = (values[point] - minimum) / range;
            g_graph_data[point] =
                (uint8_t)(20.0f + normalized * 215.0f);
        }
    }
}

#if 0 /* Raw-frame graph replaced by the fused harmonic reconstruction. */
static void gq1_prepare_time_graph_legacy(void)
{
    float start = 0.0f;
    float span;
    float minimum = 1e30f;
    float maximum = -1e30f;
    float values[GQ1_GRAPH_POINTS];

    if (!g_result.valid || g_result.fundamental_hz <= 0.0f) {
        memset(g_graph_data, 0, sizeof(g_graph_data));
        return;
    }

    for (uint16_t i = 1U; i < GQ1_SAMPLE_COUNT; ++i) {
        if (fifo_data_long_f[i - 1U] < g_result.mean_v &&
            fifo_data_long_f[i] >= g_result.mean_v) {
            float delta = fifo_data_long_f[i] - fifo_data_long_f[i - 1U];
            start = (float)(i - 1U);
            if (gq1_absf(delta) > 1e-9f)
                start += (g_result.mean_v - fifo_data_long_f[i - 1U]) / delta;
            break;
        }
    }

    span = (float)g_cycle_count * g_result.sampling_hz /
           g_result.fundamental_hz;
    if (start + span >= (float)(GQ1_SAMPLE_COUNT - 1U))
        start = 0.0f;

    for (uint16_t i = 0U; i < GQ1_GRAPH_POINTS; ++i) {
        float position = start + span * (float)i /
                         (float)(GQ1_GRAPH_POINTS - 1U);
        values[i] = (gq1_interpolate_sample(position) - g_result.mean_v) *
                    GQ_INPUT_SCALE;
        if (values[i] < minimum) minimum = values[i];
        if (values[i] > maximum) maximum = values[i];
    }

    float range = maximum - minimum;
    if (range < 1e-6f) range = 1.0f;
    for (uint16_t i = 0U; i < GQ1_GRAPH_POINTS; ++i) {
        float normalized = (values[i] - minimum) / range;
        g_graph_data[i] = (uint8_t)(20.0f + normalized * 215.0f);
    }
}
#endif

static void gq1_prepare_spectrum_graph(void)
{
    float maximum = 0.0f;
    memset(g_graph_data, 0, sizeof(g_graph_data));
    for (uint8_t i = 0U; i < g_result.component_count; ++i) {
        if (g_result.component[i].amplitude_v > maximum)
            maximum = g_result.component[i].amplitude_v;
    }
    if (maximum <= 0.0f) return;

    for (uint8_t i = 0U; i < g_result.component_count; ++i) {
        uint16_t position = (uint16_t)(g_result.component[i].frequency_hz /
                            gq1_freq_max_hz() *
                            (float)(GQ1_GRAPH_POINTS - 1U) + 0.5f);
        uint16_t display_position;
        uint8_t height = (uint8_t)(20.0f +
                         g_result.component[i].amplitude_v / maximum * 215.0f);
        if (position >= GQ1_GRAPH_POINTS) position = GQ1_GRAPH_POINTS - 1U;
        display_position = GQ1_GRAPH_POINTS - 1U - position;
        g_graph_data[display_position] = height;
    }
}

static void gq1_prepare_graph(void)
{
    if (g_view == GQ1_VIEW_TIME)
        gq1_prepare_time_graph();
    else
        gq1_prepare_spectrum_graph();
    g_graph_index = 0U;
}

static uint8_t gq1_hmi_graph_tx_active(void)
{
    return (g_tx_state == GQ1_TX_GRAPH_WAIT ||
            g_tx_state == GQ1_TX_GRAPH_DATA ||
            g_tx_state == GQ1_TX_GRAPH_END ||
            g_tx_state == GQ1_TX_GRAPH_RESUME_WAIT) ? 1U : 0U;
}

static void gq1_request_hmi_page(GQ1_View_t view)
{
    g_hmi_page_target = view;
    g_hmi_page_change_pending = 1U;
}

static void gq1_apply_hmi_page(void)
{
    uint8_t *command;
    uint16_t length;

    if (!g_hmi_page_change_pending || !g_hmi_entered)
        return;
    my_printf(&huart3, "sys0=%u\xff\xff\xff",
              (unsigned int)(g_active_question - 1U));
    my_printf(&huart3, "sys1=%u\xff\xff\xff",
              (unsigned int)g_hold_enabled);
    if (g_hmi_page_target == GQ1_VIEW_TIME) {
        command = g_hmi_page_time_command;
        length = sizeof(g_hmi_page_time_command);
    } else {
        command = g_hmi_page_fft_command;
        length = sizeof(g_hmi_page_fft_command);
    }
    HAL_UART_Transmit(&huart3, command, length, 20U);
    g_hmi_page_change_pending = 0U;
}

static uint8_t gq1_pop_hmi_touch(uint8_t *command, uint8_t *parameter)
{
    uint32_t primask = __get_PRIMASK();
    uint8_t available = 0U;

    __disable_irq();
    if (commandReceived3 != 0U &&
        rxBuffer3[0] == 0x55U && rxBuffer3[1] == 0xAAU) {
        *command = rxBuffer3[2];
        *parameter = rxBuffer3[3];
        available = 1U;
    }
    commandReceived3 = 0U;
    if (primask == 0U)
        __enable_irq();
    return available;
}

static void gq1_request_hmi_redraw(void)
{
    g_tx_state = GQ1_TX_IDLE;
    g_redraw_requested = 1U;
}

static void gq1_sync_hmi_labels(void)
{
    HMI_Send_String(huart3, GQ1_HMI_RANGE, gq1_hmi_range_text());
    HMI_Send_String(huart3, GQ1_HMI_QUESTION, gq1_hmi_question_text());

    if (g_view == GQ1_VIEW_TIME) {
        HMI_Send_String(huart3, GQ1_HMI_TIME_SOURCE,
                        gq1_hmi_signal_name());
        HMI_Send_String(huart3, GQ1_HMI_TIME_PERIOD,
                        (g_cycle_count == 1U) ?
                        GQ1_HMI_TEXT_1_CYCLE : GQ1_HMI_TEXT_3_CYCLES);
    } else {
        HMI_Send_String(huart3, GQ1_HMI_FFT_SOURCE,
                        gq1_hmi_signal_name());
        HMI_Send_String(huart3, GQ1_HMI_FFT_FILTER,
                        gq1_hmi_filter_text());
    }
}

static void gq1_send_hmi_feedback(char *status)
{
    HMI_Send_String(huart3, GQ1_HMI_STATUS, status);
    my_printf(&huart3, "sys0=%u\xff\xff\xff",
              (unsigned int)(g_active_question - 1U));
    my_printf(&huart3, "sys1=%u\xff\xff\xff",
              (unsigned int)g_hold_enabled);
    gq1_sync_hmi_labels();
}

static void gq1_handle_hmi_touch(void)
{
    uint8_t command;
    uint8_t parameter;
    GQ1_View_t previous_view;

    if (!gq1_pop_hmi_touch(&command, &parameter))
        return;

    g_last_ui_action_tick = HAL_GetTick();

    switch (command) {
    case GQ1_HMI_CMD_ENTER:
        g_hmi_entered = 1U;
        g_view = GQ1_VIEW_TIME;
        gq1_request_hmi_page(GQ1_VIEW_TIME);
        if (g_result.valid)
            gq1_request_hmi_redraw();
        else
            g_measure_requested = 1U;
        break;
    case GQ1_HMI_CMD_TIME:
        g_view = GQ1_VIEW_TIME;
        gq1_request_hmi_redraw();
        break;
    case GQ1_HMI_CMD_FFT:
        g_view = GQ1_VIEW_SPECTRUM;
        gq1_request_hmi_redraw();
        break;
    case GQ1_HMI_CMD_CYCLES:
        if (parameter == 1U || parameter == 3U) {
            g_cycle_count = parameter;
            g_view = GQ1_VIEW_TIME;
            gq1_request_hmi_redraw();
        }
        break;
    case GQ1_HMI_CMD_INPUT:
        if (parameter <= 2U) {
            previous_view = g_view;
            GQ1_SelectQuestion((uint8_t)(parameter + 1U));
            g_view = previous_view;
            g_hmi_page_change_pending = 0U;
            gq1_send_hmi_feedback(GQ1_HMI_TEXT_RUNNING);
        }
        break;
    case GQ1_HMI_CMD_HOLD:
        g_hold_enabled = (parameter != 0U) ? 1U : 0U;
        g_tx_state = GQ1_TX_IDLE;
        if (g_hold_enabled)
            g_redraw_requested = 1U;
        else
            g_measure_requested = 1U;
        gq1_send_hmi_feedback(g_hold_enabled ?
                              GQ1_HMI_TEXT_HOLD : GQ1_HMI_TEXT_RUNNING);
        break;
    case GQ1_HMI_CMD_REFRESH:
        g_tx_state = GQ1_TX_IDLE;
        g_measure_requested = 1U;
        gq1_send_hmi_feedback(GQ1_HMI_TEXT_RUNNING);
        break;
    default:
        break;
    }
}

static void gq1_send_component(char *object_name, uint8_t index)
{
    char text[48];
    if (!g_result.valid || index >= g_result.component_count) {
        HMI_Send_String(huart3, object_name, "--");
        return;
    }
    sprintf(text, "%.2fk / %.1fmV",
            g_result.component[index].frequency_hz / 1000.0f,
            g_result.component[index].amplitude_v * 1000.0f);
    HMI_Send_String(huart3, object_name, text);
}

static void gq1_serial_display_step(void)
{
    switch (g_tx_state) {
    case GQ1_TX_STATUS:
        my_printf(&huart1,
                  "%s STATUS,valid=%u,calibrated=%u,elapsed_ms=%lu,lines=%u\r\n",
                  gq1_serial_prefix(), g_result.valid, g_result.calibrated,
                  (unsigned long)g_result.elapsed_ms,
                  g_result.component_count);
        g_tx_state = GQ1_TX_MODE;
        break;
    case GQ1_TX_MODE:
        if (g_view == GQ1_VIEW_TIME)
            my_printf(&huart1, "%s VIEW,TIME,cycles=%u\r\n",
                      gq1_serial_prefix(), g_cycle_count);
        else
            my_printf(&huart1,
                      "%s VIEW,SPECTRUM,min_hz=0,max_hz=%.0f\r\n",
                      gq1_serial_prefix(), gq1_freq_max_hz());
        g_tx_state = GQ1_TX_VPP;
        break;
    case GQ1_TX_VPP:
        my_printf(&huart1, "%s VPP,%.6f,V\r\n",
                  gq1_serial_prefix(), g_result.vpp_v);
        g_tx_state = GQ1_TX_RMS;
        break;
    case GQ1_TX_RMS:
        my_printf(&huart1, "%s RMS,%.6f,V\r\n",
                  gq1_serial_prefix(), g_result.rms_v);
        g_tx_state = GQ1_TX_FREQ;
        break;
    case GQ1_TX_FREQ:
        my_printf(&huart1, "%s F1,%.1f,Hz\r\n",
                  gq1_serial_prefix(), g_result.fundamental_hz);
        g_tx_state = GQ1_TX_LINE1;
        break;
    case GQ1_TX_LINE1:
    case GQ1_TX_LINE2:
    case GQ1_TX_LINE3: {
        uint8_t index = (uint8_t)(g_tx_state - GQ1_TX_LINE1);
        if (index < g_result.component_count) {
            my_printf(&huart1,
                      "%s LINE,%u,%.1f,Hz,%.6f,Vpk\r\n",
                      gq1_serial_prefix(), index + 1U,
                      g_result.component[index].frequency_hz,
                      g_result.component[index].amplitude_v);
        } else {
            my_printf(&huart1, "%s LINE,%u,NA\r\n",
                      gq1_serial_prefix(), index + 1U);
        }
#if GQ1_SERIAL_GRAPH_ENABLED
        g_tx_state = (GQ1_TxState_t)(g_tx_state + 1);
#else
        if (g_tx_state == GQ1_TX_LINE3) {
            g_gq3_frame_export_requested = 0U;
            g_tx_state = GQ1_TX_IDLE;
        } else {
            g_tx_state = (GQ1_TxState_t)(g_tx_state + 1);
        }
#endif
        break;
    }
    case GQ1_TX_GRAPH_BEGIN:
        g_graph_index = 0U;
        if (g_view == GQ1_VIEW_TIME)
            my_printf(&huart1,
                      "%s WAVE_BEGIN,cycles=%u,points=%u,range=0..255\r\n",
                      gq1_serial_prefix(), g_cycle_count, GQ1_GRAPH_POINTS);
        else
            my_printf(&huart1,
                      "%s SPECTRUM_BEGIN,min_hz=0,max_hz=%.0f,points=%u,range=0..255\r\n",
                      gq1_serial_prefix(), gq1_freq_max_hz(),
                      GQ1_GRAPH_POINTS);
        g_tx_state = GQ1_TX_GRAPH_DATA;
        break;
    case GQ1_TX_GRAPH_DATA: {
        uint16_t end = g_graph_index + GQ1_SERIAL_POINTS_PER_LINE;
        if (end > GQ1_GRAPH_POINTS) end = GQ1_GRAPH_POINTS;
        my_printf(&huart1, "%s DATA,%u", gq1_serial_prefix(),
                  g_graph_index);
        while (g_graph_index < end) {
            my_printf(&huart1, ",%u", g_graph_data[g_graph_index]);
            ++g_graph_index;
        }
        my_printf(&huart1, "\r\n");
        if (g_graph_index >= GQ1_GRAPH_POINTS)
            g_tx_state = GQ1_TX_GRAPH_END;
        break;
    }
    case GQ1_TX_GRAPH_END:
        if (g_view == GQ1_VIEW_TIME)
            my_printf(&huart1, "%s WAVE_END\r\n", gq1_serial_prefix());
        else
            my_printf(&huart1, "%s SPECTRUM_END\r\n",
                      gq1_serial_prefix());
        if (g_active_question == 3U && g_gq3_frame_export_requested)
            g_tx_state = GQ1_TX_RAW_BEGIN;
        else
            g_tx_state = GQ1_TX_IDLE;
        break;
    case GQ1_TX_RAW_BEGIN:
        g_gq3_frame_index = 0U;
        my_printf(&huart1,
                  "GQ3_WAVE_BEGIN frame=%lu,Fs=%.0f,wave_N=%u\r\n",
                  (unsigned long)g_gq3_frame_number,
                  g_result.sampling_hz, GQ3_WAVE_EXPORT_POINTS);
        g_tx_state = GQ1_TX_RAW_DATA;
        break;
    case GQ1_TX_RAW_DATA:
        my_printf(&huart1,
                  "GQ3_WAVE frame=%lu,index=%u,raw=%.6f,filt=%.6f\r\n",
                  (unsigned long)g_gq3_frame_number, g_gq3_frame_index,
                  g_gq3_raw_frame[g_gq3_frame_index],
                  fifo_data_long_f[g_gq3_frame_index]);
        ++g_gq3_frame_index;
        if (g_gq3_frame_index >= GQ3_WAVE_EXPORT_POINTS)
            g_tx_state = GQ1_TX_RAW_END;
        break;
    case GQ1_TX_RAW_END:
        my_printf(&huart1, "GQ3_WAVE_END frame=%lu\r\n",
                  (unsigned long)g_gq3_frame_number);
        g_gq3_frame_export_requested = 0U;
        g_tx_state = GQ1_TX_IDLE;
        break;
    default:
        g_tx_state = GQ1_TX_IDLE;
        break;
    }
}

static void gq1_display_step(void)
{
    char text[48];
    uint8_t graph_id;
    if (g_tx_state == GQ1_TX_RAW_BEGIN ||
        g_tx_state == GQ1_TX_RAW_DATA ||
        g_tx_state == GQ1_TX_RAW_END) {
        gq1_serial_display_step();
        return;
    }
    if (!g_hmi_enabled || !g_hmi_entered) {
        gq1_serial_display_step();
        return;
    }
    switch (g_tx_state) {
    case GQ1_TX_STATUS:
        if (g_hold_enabled)
            HMI_Send_String(huart3, GQ1_HMI_STATUS,
                            GQ1_HMI_TEXT_HOLD);
        else if (g_result.valid)
            HMI_Send_String(huart3, GQ1_HMI_STATUS,
                            GQ1_HMI_TEXT_RUNNING);
        else
            HMI_Send_String(huart3, GQ1_HMI_STATUS, "ERROR");
        g_tx_state = GQ1_TX_MODE;
        break;
    case GQ1_TX_MODE:
        my_printf(&huart3, "sys0=%u\xff\xff\xff",
                  (unsigned int)(g_active_question - 1U));
        my_printf(&huart3, "sys1=%u\xff\xff\xff",
                  (unsigned int)g_hold_enabled);
        gq1_sync_hmi_labels();
        g_tx_state = GQ1_TX_VPP;
        break;
    case GQ1_TX_VPP:
        if (g_view == GQ1_VIEW_TIME) {
            sprintf(text, "%.1f", g_result.vpp_v * 1000.0f);
            HMI_Send_String(huart3, GQ1_HMI_TIME_VPP, text);
        }
        g_tx_state = GQ1_TX_RMS;
        break;
    case GQ1_TX_RMS:
        if (g_view == GQ1_VIEW_TIME) {
            sprintf(text, "%.1f", g_result.rms_v * 1000.0f);
            HMI_Send_String(huart3, GQ1_HMI_TIME_RMS, text);
        }
        g_tx_state = GQ1_TX_FREQ;
        break;
    case GQ1_TX_FREQ:
        if (g_view == GQ1_VIEW_TIME) {
            sprintf(text, "%.3f", g_result.fundamental_hz / 1000.0f);
            HMI_Send_String(huart3, GQ1_HMI_TIME_FREQ, text);
        }
        g_tx_state = GQ1_TX_LINE1;
        break;
    case GQ1_TX_LINE1:
        if (g_view == GQ1_VIEW_SPECTRUM)
            gq1_send_component(GQ1_HMI_FFT_LINE1, 0U);
        g_tx_state = GQ1_TX_LINE2;
        break;
    case GQ1_TX_LINE2:
        if (g_view == GQ1_VIEW_SPECTRUM)
            gq1_send_component(GQ1_HMI_FFT_LINE2, 1U);
        g_tx_state = GQ1_TX_LINE3;
        break;
    case GQ1_TX_LINE3:
        if (g_view == GQ1_VIEW_SPECTRUM)
            gq1_send_component(GQ1_HMI_FFT_LINE3, 2U);
        g_tx_state = GQ1_TX_GRAPH_BEGIN;
        break;
    case GQ1_TX_GRAPH_BEGIN:
        graph_id = (g_view == GQ1_VIEW_TIME) ?
                   GQ1_HMI_TIME_GRAPH_ID : GQ1_HMI_FFT_GRAPH_ID;
        HAL_UART_Transmit(&huart3, g_hmi_refresh_stop,
                          sizeof(g_hmi_refresh_stop), 20U);
        my_printf(&huart3, "cle %u,0\xff\xff\xff", graph_id);
        my_printf(&huart3, "addt %u,0,%u\xff\xff\xff",
                  graph_id, GQ1_GRAPH_POINTS);
        g_tx_wait_tick = HAL_GetTick();
        g_tx_state = GQ1_TX_GRAPH_WAIT;
        break;
    case GQ1_TX_GRAPH_WAIT:
        if (HAL_GetTick() - g_tx_wait_tick >= GQ1_HMI_READY_WAIT_MS)
            g_tx_state = GQ1_TX_GRAPH_DATA;
        break;
    case GQ1_TX_GRAPH_DATA: {
        uint16_t remaining = GQ1_GRAPH_POINTS - g_graph_index;
        uint16_t count = (remaining > GQ1_HMI_STREAM_CHUNK)
                       ? GQ1_HMI_STREAM_CHUNK : remaining;
        if (HAL_UART_Transmit(&huart3, &g_graph_data[g_graph_index], count,
                              GQ1_HMI_STREAM_TIMEOUT_MS) == HAL_OK) {
            g_graph_index += count;
            if (g_graph_index >= GQ1_GRAPH_POINTS)
                g_tx_state = GQ1_TX_GRAPH_END;
        }
        break;
    }
    case GQ1_TX_GRAPH_END: {
        static uint8_t end_command[4] = {0x01U, 0xFFU, 0xFFU, 0xFFU};
        HAL_UART_Transmit(&huart3, end_command, sizeof(end_command), 20U);
        g_tx_wait_tick = HAL_GetTick();
        g_tx_state = GQ1_TX_GRAPH_RESUME_WAIT;
        break;
    }
    case GQ1_TX_GRAPH_RESUME_WAIT:
        if (HAL_GetTick() - g_tx_wait_tick < GQ1_HMI_RESUME_WAIT_MS)
            break;
        HAL_UART_Transmit(&huart3, g_hmi_refresh_start,
                          sizeof(g_hmi_refresh_start), 20U);
        if (g_active_question == 3U && g_gq3_frame_export_requested)
            g_tx_state = GQ1_TX_RAW_BEGIN;
        else
            g_tx_state = GQ1_TX_IDLE;
        break;
    default:
        g_tx_state = GQ1_TX_IDLE;
        break;
    }
}

void GQ1_Init(void)
{
    g_active_question = 1U;
    memset(&g_result, 0, sizeof(g_result));
    g_view = GQ1_VIEW_TIME;
    g_cycle_count = 1U;
    g_tx_state = GQ1_TX_IDLE;
    g_hmi_enabled = GQ1_HMI_ENABLED;
    g_hmi_entered = 0U;
    g_hold_enabled = 0U;
    g_hmi_page_change_pending = 0U;
    g_hmi_page_target = GQ1_VIEW_TIME;
    g_measure_requested = 1U;
    g_redraw_requested = 0U;
    g_last_measure_tick = HAL_GetTick();
    g_last_ui_action_tick = g_last_measure_tick - GQ1_UI_PRIORITY_MS;
    memset(&g_gq3_diagnostics, 0, sizeof(g_gq3_diagnostics));
    g_gq3_frame_export_requested = 0U;
    g_gq3_frame_index = 0U;
    g_gq3_frame_number = 0U;
}

void GQ1_Proc(void)
{
    if (g_hmi_enabled && !gq1_hmi_graph_tx_active()) {
        gq1_apply_hmi_page();
        gq1_handle_hmi_touch();
    }

    if (g_tx_state == GQ1_TX_IDLE) {
        if (g_measure_requested) {
            uint8_t measured_question = g_active_question;
            g_measure_requested = 0U;
            if (g_hmi_enabled && g_hmi_entered)
                HMI_Send_String(huart3, GQ1_HMI_STATUS,
                                GQ1_HMI_TEXT_RUNNING);
            gq1_run_measurement();
            if (g_hmi_enabled)
                gq1_handle_hmi_touch();
            if (g_active_question != measured_question)
                return;
            g_measure_requested = 0U;
            g_redraw_requested = 0U;
            gq1_prepare_graph();
            g_tx_state = GQ1_TX_STATUS;
        } else if (g_redraw_requested) {
            g_redraw_requested = 0U;
            gq1_prepare_graph();
            g_tx_state = GQ1_TX_STATUS;
        } else if (!g_hold_enabled &&
                   HAL_GetTick() - g_last_measure_tick >=
                   GQ1_AUTO_REFRESH_MS &&
                   HAL_GetTick() - g_last_ui_action_tick >=
                   GQ1_UI_PRIORITY_MS) {
            g_measure_requested = 1U;
        }
    }

    if (g_tx_state != GQ1_TX_IDLE)
        gq1_display_step();
}

void GQ1_SelectQuestion(uint8_t question)
{
    if (question < 1U || question > 3U)
        return;

    g_hmi_entered = 1U;
    g_active_question = question;
    memset(&g_result, 0, sizeof(g_result));
    memset(&g_gq3_diagnostics, 0, sizeof(g_gq3_diagnostics));
    if (!gq1_hmi_graph_tx_active())
        g_tx_state = GQ1_TX_IDLE;
    g_view = GQ1_VIEW_TIME;
    gq1_request_hmi_page(GQ1_VIEW_TIME);
    g_cycle_count = 1U;
    g_hold_enabled = 0U;
    g_measure_requested = 1U;
    g_redraw_requested = 0U;
    g_gq3_frame_export_requested = 0U;
    my_printf(&huart1,
              "GQ MODE,question=%u,signal=%s,adc=AD1,filter=%u\r\n",
              g_active_question, gq1_signal_name(),
              (g_active_question == 3U) ? 1U : 0U);
}

void GQ1_SelectOneCycle(void)
{
    g_hmi_entered = 1U;
    g_last_ui_action_tick = HAL_GetTick();
    g_cycle_count = 1U;
    g_view = GQ1_VIEW_TIME;
    gq1_request_hmi_page(GQ1_VIEW_TIME);
    g_redraw_requested = 1U;
}

void GQ1_SelectThreeCycles(void)
{
    g_hmi_entered = 1U;
    g_last_ui_action_tick = HAL_GetTick();
    g_cycle_count = 3U;
    g_view = GQ1_VIEW_TIME;
    gq1_request_hmi_page(GQ1_VIEW_TIME);
    g_redraw_requested = 1U;
}

void GQ1_ToggleView(void)
{
    g_hmi_entered = 1U;
    g_last_ui_action_tick = HAL_GetTick();
    g_view = (g_view == GQ1_VIEW_TIME) ?
             GQ1_VIEW_SPECTRUM : GQ1_VIEW_TIME;
    gq1_request_hmi_page(g_view);
    g_redraw_requested = 1U;
}

void GQ1_RequestMeasurement(void)
{
    g_hmi_entered = 1U;
    gq1_request_hmi_page(g_view);
    g_measure_requested = 1U;
    if (g_active_question == 3U)
        g_gq3_frame_export_requested = 1U;
}
