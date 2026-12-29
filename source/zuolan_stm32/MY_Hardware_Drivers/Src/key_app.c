/**
 * @file key_app.c
 * @brief 按键扫描及G题三问运行时模式映射
 * @author 左岚
 * @date 2025-07-18
 */
#include "key_app.h"
#include "ad_measure.h"
#include "freq_measure.h"
#include "my_fft.h"
#include "da_output.h"
#include "AD9833.h"
#include "AD9959.h"

#include <g_question1.h>

#define KEY4_FREQ_SOURCE_MANUAL 0
#define KEY4_FREQ_SOURCE_COMPARATOR 1
#define KEY4_FREQ_SOURCE_ADC_AUTO 2

#define KEY4_FREQ_SOURCE KEY4_FREQ_SOURCE_ADC_AUTO
#define KEY4_MANUAL_SIGNAL_FREQ 5000.0f
#define KEY4_RUN_FFT 1 // 改为0时，按键4只自适应测频并采集幅度

#define KEY4_MODE_AD1_ONLY 0
#define KEY4_MODE_AD2_ONLY 1
#define KEY4_MODE_PHASE_PAIR 2

#define KEY4_MEASURE_MODE KEY4_MODE_PHASE_PAIR
#define KEY4_PHASE_CALIBRATION_NS 0.0f
#define KEY4_FREQ_AGREEMENT_LIMIT 0.01f

// 按键映射

#define NUM_KEYS 4
#define KEY_SCAN_PERIOD_MS 5U
#define KEY_DEBOUNCE_SAMPLES 3U

typedef void (*key_callback_t)(void);

typedef struct {
    GPIO_TypeDef* port;     // 按键连接的GPIO端口
    uint16_t       pin;      // 按键连接的GPIO引脚
    key_callback_t callback; // 按键按下时要调用的回调函数
} key_info_t;

static void key_select_question1(void) { GQ1_SelectQuestion(1U); }
static void key_select_question2(void) { GQ1_SelectQuestion(2U); }
static void key_select_question3(void) { GQ1_SelectQuestion(3U); }

static const key_info_t key_config[NUM_KEYS] = {
    {KEY1_GPIO_Port, KEY1_Pin, key_select_question1},
    {KEY2_GPIO_Port, KEY2_Pin, key_select_question2},
    {KEY3_GPIO_Port, KEY3_Pin, key_select_question3},
    {KEY4_GPIO_Port, KEY4_Pin, GQ1_RequestMeasurement}
};

// 每一位对应key_config中的一个按键。
uint8_t key_map_now = 0;
uint8_t key_map_old = 0;
uint8_t key_map_down = 0;

static volatile uint8_t key_event_pending = 0U;
static volatile uint8_t key_stable_map = 0U;
static uint8_t key_candidate_map = 0U;
static uint8_t key_candidate_count = 0U;
static uint8_t key_scan_divider = 0U;
static volatile uint8_t key_scan_enabled = 0U;

/**
 * @brief 读取所有物理按键的当前状态，并返回一个位掩码(bitmask)
 * @details 遍历`key_config`数组，扫描每个已定义的按键。如果按键被按下（低电平），
 * 就在返回值的对应位上置1。例如，按键0按下，返回 0b0001；按键1按下，返回 0b0010。
 * @return uint8_t 包含所有按键状态的位掩码。
 */
static uint8_t key_read_map(void)
{
    uint8_t map = 0;
    for (int i = 0; i < NUM_KEYS; i++) {
        if (HAL_GPIO_ReadPin(key_config[i].port, key_config[i].pin) == GPIO_PIN_RESET) {
            map |= (1 << i);
        }
    }
    return map;
}

void key_scan_init(void)
{
    uint32_t primask = __get_PRIMASK();
    uint8_t initial_map;

    __disable_irq();
    initial_map = key_read_map();
    key_event_pending = 0U;
    key_stable_map = initial_map;
    key_candidate_map = initial_map;
    key_candidate_count = KEY_DEBOUNCE_SAMPLES;
    key_scan_divider = 0U;
    key_scan_enabled = 1U;
    if (primask == 0U) {
        __enable_irq();
    }
}

void key_scan_tick_1ms(void)
{
    uint8_t raw_map;
    uint8_t pressed_map;

    if (key_scan_enabled == 0U)
        return;

    key_scan_divider++;
    if (key_scan_divider < KEY_SCAN_PERIOD_MS)
        return;
    key_scan_divider = 0U;

    raw_map = key_read_map();
    if (raw_map != key_candidate_map) {
        key_candidate_map = raw_map;
        key_candidate_count = 1U;
        return;
    }

    if (key_candidate_count < KEY_DEBOUNCE_SAMPLES)
        key_candidate_count++;
    if (key_candidate_count < KEY_DEBOUNCE_SAMPLES ||
        key_candidate_map == key_stable_map)
        return;

    pressed_map = key_candidate_map & (uint8_t)(~key_stable_map);
    key_stable_map = key_candidate_map;
    key_event_pending |= pressed_map;
}

/**
 * @brief 检测新的按下事件并调用对应回调
 * @details
 * 1. 调用`key_read_map()`获取所有按键状态的位掩码。
 * 2. 计算哪些按键刚刚被按下。
 * 3. 遍历所有按键，如果检测到某个按键被按下，就调用其在`key_config`数组中注册的回调函数。
 */
void key_proc(void)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    key_map_now = key_stable_map;
    key_map_down = key_event_pending;
    key_event_pending = 0U;
    key_map_old = key_map_now;
    if (primask == 0U) {
        __enable_irq();
    }

    if (key_map_down == 0) {
        return;
    }

    for (int i = 0; i < NUM_KEYS; i++) {
        if (key_map_down & (1 << i)) {
            if (key_config[i].callback != NULL) {
                key_config[i].callback();
            }
        }
    }
}

void fft_analyze_ad_buffer(int channel)
{
    float *samples = (channel == 1) ? fifo_data1_f : fifo_data2_f;
    float physical_sampling_freq = get_adc_sampling_frequency(channel);
    float sampling_freq = get_adc_fft_sampling_frequency(channel);
    if (sampling_freq <= 0.0f) {
        my_printf(&huart1, "AD%d sampling frequency is not set; FFT cancelled.\r\n",
                  channel);
        return;
    }

    my_printf(&huart1, "AD%d Physical Sampling Freq: %.0f Hz\r\n",
              channel, physical_sampling_freq);
    calculate_fft_spectrum(samples, AD_FIFO_SIZE);
    output_fft_spectrum(sampling_freq);
}

#if 0 /* G题主验收流程启用期间保留但不编译旧版演示回调。 */
static void key4_capture_single(int channel, float signal_freq)
{
    if (channel == 1)
        vpp_adc_parallel(signal_freq, FREQ_MODE_SIGNAL,
                         0.0f, FREQ_MODE_SIGNAL);
    else
        vpp_adc_parallel(0.0f, FREQ_MODE_SIGNAL,
                         signal_freq, FREQ_MODE_SIGNAL);
}

static int key4_get_signal_frequency(int channel, float *signal_freq)
{
#if KEY4_FREQ_SOURCE == KEY4_FREQ_SOURCE_MANUAL
    *signal_freq = KEY4_MANUAL_SIGNAL_FREQ;
#elif KEY4_FREQ_SOURCE == KEY4_FREQ_SOURCE_COMPARATOR
    if (channel == 1) {
        freq1 = 0.0f;
        fre_measure_ad1();
        *signal_freq = freq1;
    } else {
        freq2 = 0.0f;
        fre_measure_ad2();
        *signal_freq = freq2;
    }
    if (*signal_freq <= 0.0f) {
        my_printf(&huart1,
                  "AD%d comparator frequency is invalid; capture cancelled.\r\n",
                  channel);
        return 0;
    }
#elif KEY4_FREQ_SOURCE == KEY4_FREQ_SOURCE_ADC_AUTO
    if (!ad_detect_frequency(channel, signal_freq)) {
        my_printf(&huart1,
                  "AD%d auto frequency detection failed; capture cancelled.\r\n",
                  channel);
        return 0;
    }

    // 128点只负责选出安全采样档；正式1024点用过零与Hann FFT交叉校验。
    key4_capture_single(channel, *signal_freq);
    float zero_crossing_freq = ad_estimate_captured_frequency(channel);
    float *samples = (channel == 1) ? fifo_data1_f : fifo_data2_f;
    calculate_fft_spectrum(samples, AD_FIFO_SIZE);
    float fft_peak_freq = get_precise_peak_frequency(
        get_adc_fft_sampling_frequency(channel));
    float frequency_difference = zero_crossing_freq - fft_peak_freq;
    if (frequency_difference < 0.0f) frequency_difference = -frequency_difference;

    if (fft_peak_freq > 0.0f &&
        (zero_crossing_freq <= 0.0f ||
         frequency_difference > fft_peak_freq * KEY4_FREQ_AGREEMENT_LIMIT))
        *signal_freq = fft_peak_freq;
    else
        *signal_freq = zero_crossing_freq;

    if (*signal_freq <= 0.0f) {
        my_printf(&huart1,
                  "AD%d frequency refinement failed; capture cancelled.\r\n",
                  channel);
        return 0;
    }
#else
#error "KEY4_FREQ_SOURCE配置无效"
#endif
    return 1;
}

/** @brief S1按正弦、方波、三角波、畸变波顺序循环，双路DA共用波形表。 */
static void key1_action_cycle_waveform(void)
{
    static DA_PresetWaveform_t current_waveform = DA_PRESET_SINE;

    current_waveform = (DA_PresetWaveform_t)((current_waveform + 1) %
                                             DA_PRESET_COUNT);
    DA_LoadPresetWaveform(current_waveform);
}

/** @brief S2按正弦、三角、方波顺序循环切换AD9833输出。 */
static void key2_action_cycle_ad9833_waveform(void)
{
    static const unsigned int waveforms[] = {
        AD9833_OUT_SINUS,
        AD9833_OUT_TRIANGLE,
        AD9833_OUT_MSB
    };
    static uint8_t current_waveform = 0;

    current_waveform = (current_waveform + 1) %
                       (sizeof(waveforms) / sizeof(waveforms[0]));
    AD9833_Setup(AD9833_REG_FREQ0, 30000.0, AD9833_REG_PHASE0, 0,
                 waveforms[current_waveform]);
}

/** @brief S3预留，无按键动作。 */
static void key_action_noop(void) {}

/** @brief 按键4的功能：获取信号频率、正式采集，并按配置执行FFT。 */
static void key4_action_perform_fft(void)
{
    float signal_freq = KEY4_MANUAL_SIGNAL_FREQ;
    int channel = (KEY4_MEASURE_MODE == KEY4_MODE_AD2_ONLY) ? 2 : 1;

    if (KEY4_MEASURE_MODE == KEY4_MODE_PHASE_PAIR) {
        if (!key4_get_signal_frequency(1, &signal_freq)) return;
        my_printf(&huart1, "AD1 Signal Freq: %.3f Hz\r\n", signal_freq);
        float phase_difference = 0.0f;
        int phase_valid = ad_measure_phase_difference(
            signal_freq, KEY4_PHASE_CALIBRATION_NS, &phase_difference);
        my_printf(&huart1, "AD1 Vpp: %.4f V\r\n", vol_amp1);
        my_printf(&huart1, "AD2 Vpp: %.4f V\r\n", vol_amp2);
        if (phase_valid)
            my_printf(&huart1, "Phase Diff (AD2-AD1): %.3f deg\r\n",
                      phase_difference);
        else
            my_printf(&huart1, "Phase Diff (AD2-AD1): invalid\r\n");
    } else {
        if (!key4_get_signal_frequency(channel, &signal_freq)) return;
        my_printf(&huart1, "AD%d Signal Freq: %.3f Hz\r\n",
                  channel, signal_freq);
        key4_capture_single(channel, signal_freq);
        my_printf(&huart1, "AD%d Vpp: %.4f V\r\n", channel,
                  (channel == 1) ? vol_amp1 : vol_amp2);
    }

#if KEY4_RUN_FFT
    my_printf(&huart1, "Calculating FFT spectrum...\r\n");
    fft_analyze_ad_buffer(channel);
#endif
}
#endif
