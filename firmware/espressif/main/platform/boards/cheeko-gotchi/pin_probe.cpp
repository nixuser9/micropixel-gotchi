#include "platform/boards/cheeko-gotchi/pin_probe.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdio>

#include "driver/gpio.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"
#include "work/task_policy.hpp"

namespace micropixel::platform::cheeko_gotchi {
namespace {

constexpr char kTag[] = "gotchi_probe";
// Spare pads on this board: not used by the display, touch, audio, keys,
// I2C, USB, UART0, the octal PSRAM or flash. Reading them is harmless.
constexpr std::array<gpio_num_t, 9> kConfiguredInputs{GPIO_NUM_18, GPIO_NUM_21, GPIO_NUM_38, GPIO_NUM_41, GPIO_NUM_42,
                                                      GPIO_NUM_45, GPIO_NUM_46, GPIO_NUM_47, GPIO_NUM_48};
// Read without reconfiguring: GPIO7 is the guessed ES7210 data-in pin and is
// owned by I2S. A data line shows hundreds of toggles per window.
constexpr gpio_num_t kObservedOnly = GPIO_NUM_7;
// Spare ADC1 pads; a battery divider or a key pulled to ground shows here.
constexpr std::array<int, 2> kAdcPins{1, 3};
constexpr uint32_t kSamplePeriodMs = 2U;
constexpr uint32_t kWindowSamples = 1000U;    // Two-second report window.
constexpr uint32_t kAdcEverySamples = 25U;    // 20 Hz ADC sampling.
constexpr uint32_t kFullReportWindows = 15U;  // Unconditional line every 30 s.
constexpr uint32_t kProbeSeconds = 600U;      // Stop after ten minutes.

constexpr size_t kDigitalCount = kConfiguredInputs.size() + 1U;

struct ProbeState final {
    std::array<int, kDigitalCount> level{};
    std::array<uint32_t, kDigitalCount> toggles{};
    std::array<int, kAdcPins.size()> adc_min{};
    std::array<int, kAdcPins.size()> adc_max{};
    std::array<adc_channel_t, kAdcPins.size()> adc_channel{};
    std::array<bool, kAdcPins.size()> adc_ready{};
    adc_oneshot_unit_handle_t adc{};
};

gpio_num_t DigitalPin(size_t index) {
    return index < kConfiguredInputs.size() ? kConfiguredInputs[index] : kObservedOnly;
}

int ApproxMillivolts(int raw) { return raw * 3100 / 4095; }

void ProbeTask(void*) {
    static ProbeState state{};
    adc_oneshot_unit_init_cfg_t unit_config{};
    unit_config.unit_id = ADC_UNIT_1;
    if (adc_oneshot_new_unit(&unit_config, &state.adc) == ESP_OK) {
        for (size_t index = 0U; index < kAdcPins.size(); ++index) {
            adc_unit_t unit{};
            adc_oneshot_chan_cfg_t channel_config{};
            channel_config.atten = ADC_ATTEN_DB_12;
            channel_config.bitwidth = ADC_BITWIDTH_12;
            state.adc_ready[index] =
                adc_oneshot_io_to_channel(kAdcPins[index], &unit, &state.adc_channel[index]) == ESP_OK &&
                unit == ADC_UNIT_1 &&
                adc_oneshot_config_channel(state.adc, state.adc_channel[index], &channel_config) == ESP_OK;
        }
    }
    for (size_t index = 0U; index < kDigitalCount; ++index) {
        state.level[index] = gpio_get_level(DigitalPin(index));
    }
    ESP_LOGI(kTag, "pin probe running for %lu s: press the power button a few times (short and long)",
             static_cast<unsigned long>(kProbeSeconds));

    uint32_t window = 0U;
    const uint32_t windows = kProbeSeconds * 1000U / (kSamplePeriodMs * kWindowSamples);
    std::array<int, kDigitalCount> window_start{};
    while (window < windows) {
        window_start = state.level;
        state.toggles.fill(0U);
        state.adc_min.fill(4095);
        state.adc_max.fill(0);
        for (uint32_t sample = 0U; sample < kWindowSamples; ++sample) {
            for (size_t index = 0U; index < kDigitalCount; ++index) {
                const int level = gpio_get_level(DigitalPin(index));
                if (level != state.level[index]) {
                    state.level[index] = level;
                    ++state.toggles[index];
                }
            }
            if (sample % kAdcEverySamples == 0U) {
                for (size_t index = 0U; index < kAdcPins.size(); ++index) {
                    int raw = 0;
                    if (state.adc_ready[index] &&
                        adc_oneshot_read(state.adc, state.adc_channel[index], &raw) == ESP_OK) {
                        state.adc_min[index] = std::min(state.adc_min[index], raw);
                        state.adc_max[index] = std::max(state.adc_max[index], raw);
                    }
                }
            }
            vTaskDelay(pdMS_TO_TICKS(kSamplePeriodMs));
        }
        bool changed = (window % kFullReportWindows) == 0U;
        for (size_t index = 0U; index < kDigitalCount; ++index) {
            changed = changed || state.toggles[index] != 0U;
        }
        for (size_t index = 0U; index < kAdcPins.size(); ++index) {
            changed = changed || (state.adc_max[index] - state.adc_min[index]) > 200;
        }
        if (changed) {
            std::array<char, 256> text{};
            int used = 0;
            for (size_t index = 0U; index < kDigitalCount && used < static_cast<int>(text.size()); ++index) {
                used += std::snprintf(text.data() + used, text.size() - static_cast<size_t>(used), "G%d=%d%s%lu ",
                                      static_cast<int>(DigitalPin(index)), state.level[index],
                                      window_start[index] != state.level[index] ? "*t" : "/t",
                                      static_cast<unsigned long>(state.toggles[index]));
            }
            for (size_t index = 0U; index < kAdcPins.size() && used < static_cast<int>(text.size()); ++index) {
                used += std::snprintf(text.data() + used, text.size() - static_cast<size_t>(used), "A%d=%d-%dmV ",
                                      kAdcPins[index], ApproxMillivolts(state.adc_min[index]),
                                      ApproxMillivolts(state.adc_max[index]));
            }
            ESP_LOGI(kTag, "%s", text.data());
        }
        ++window;
    }
    ESP_LOGI(kTag, "pin probe finished");
    if (state.adc != nullptr) {
        (void)adc_oneshot_del_unit(state.adc);
    }
    vTaskDelete(nullptr);
}

}  // namespace

esp_err_t StartPinProbe() {
    gpio_config_t config{};
    for (const gpio_num_t pin : kConfiguredInputs) {
        config.pin_bit_mask |= 1ULL << pin;
    }
    config.mode = GPIO_MODE_INPUT;
    config.pull_up_en = GPIO_PULLUP_DISABLE;
    config.pull_down_en = GPIO_PULLDOWN_DISABLE;
    config.intr_type = GPIO_INTR_DISABLE;
    const esp_err_t status = gpio_config(&config);
    if (status != ESP_OK) {
        return status;
    }
    return xTaskCreatePinnedToCore(ProbeTask, "gotchi_probe", 4096U, nullptr, task_policy::kAssetWorkerPriority,
                                   nullptr, task_policy::kSystemCore) == pdPASS
               ? ESP_OK
               : ESP_ERR_NO_MEM;
}

}  // namespace micropixel::platform::cheeko_gotchi
