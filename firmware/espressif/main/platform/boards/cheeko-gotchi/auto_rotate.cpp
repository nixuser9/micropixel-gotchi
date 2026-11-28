// SPDX-License-Identifier: Apache-2.0
#include "platform/boards/cheeko-gotchi/auto_rotate.hpp"

#include <cmath>

#include "esp_log.h"
#include "esp_lv_adapter.h"
#include "lvgl.h"
#include "platform/boards/cheeko-gotchi/display_hardware.hpp"
#include "platform/boards/cheeko-gotchi/sensor_peripheral.hpp"
#include "work/task_policy.hpp"

namespace micropixel::platform::cheeko_gotchi {
namespace {

constexpr char kTag[] = "gotchi_rotate";
constexpr uint32_t kTaskStackBytes = 3072U;
constexpr TickType_t kSamplePeriod = pdMS_TO_TICKS(250U);
// The new orientation has to hold this many samples in a row (0.75 s).
constexpr uint8_t kSettleSamples = 3U;
// Fraction of gravity along the screen's up axis that counts as clearly
// upright or upside down. Between the two the screen keeps its orientation.
constexpr float kTurnThreshold = 0.6F;
// Lying flat (gravity mostly through the screen) never turns the screen.
constexpr float kFlatThreshold = 0.8F;
// Readings far from 1 g are shakes or taps, not a held orientation.
constexpr float kMinimumGravity = 4.0F;   // m/s^2
constexpr float kMaximumGravity = 16.0F;  // m/s^2

}  // namespace

esp_err_t AutoRotate::SetEnabled(bool enabled) {
    if (enabled) {
        if (task_ == nullptr &&
            xTaskCreatePinnedToCore(TaskEntry, "gotchi_rotate", kTaskStackBytes, this,
                                    task_policy::kAssetWorkerPriority, &task_, task_policy::kSystemCore) != pdPASS) {
            task_ = nullptr;
            return ESP_ERR_NO_MEM;
        }
        candidate_ = display_.Rotated180();
        candidate_ticks_ = 0U;
        enabled_.store(true, std::memory_order_release);
        xTaskNotifyGive(task_);
        ESP_LOGI(kTag, "auto-rotate on");
        return ESP_OK;
    }
    // The task re-checks this under the LVGL lock, so no flip can follow the
    // upright turn below.
    enabled_.store(false, std::memory_order_release);
    esp_err_t status = ESP_OK;
    if (display_.Rotated180()) {
        if (esp_lv_adapter_lock(-1) != ESP_OK) {
            return ESP_ERR_TIMEOUT;
        }
        status = TurnLocked(false);
        esp_lv_adapter_unlock();
    }
    ESP_LOGI(kTag, "auto-rotate off%s", status == ESP_OK ? "" : " (could not turn the screen upright)");
    return status;
}

void AutoRotate::TaskEntry(void* context) { static_cast<AutoRotate*>(context)->TaskLoop(); }

void AutoRotate::TaskLoop() {
    bool was_enabled = false;
    for (;;) {
        if (!enabled_.load(std::memory_order_acquire)) {
            if (was_enabled) {
                // Only this task reads the sensor for the Host, so it also powers it down.
                sensors_.ReleaseHost();
                was_enabled = false;
            }
            (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
            continue;
        }
        was_enabled = true;
        bool wanted = false;
        if (Sample(wanted)) {
            if (esp_lv_adapter_lock(-1) == ESP_OK) {
                if (enabled_.load(std::memory_order_acquire)) {
                    (void)TurnLocked(wanted);
                }
                esp_lv_adapter_unlock();
            }
        }
        vTaskDelay(kSamplePeriod);
    }
}

bool AutoRotate::Sample(bool& wanted_out) {
    float values[3]{};
    if (sensors_.ReadHost(values) != ESP_OK) {
        return false;
    }
    const float gravity = std::sqrt(values[0] * values[0] + values[1] * values[1] + values[2] * values[2]);
    if (gravity < kMinimumGravity || gravity > kMaximumGravity || std::fabs(values[2]) / gravity > kFlatThreshold) {
        candidate_ticks_ = 0U;
        return false;
    }
    // ReadHost reports the board frame, so a screen already turned over reads
    // "up" as negative Y as well.
    const float up = values[1] / gravity;
    bool wanted = display_.Rotated180();
    if (up < -kTurnThreshold) {
        wanted = true;
    } else if (up > kTurnThreshold) {
        wanted = false;
    }
    if (wanted == display_.Rotated180()) {
        candidate_ticks_ = 0U;
        return false;
    }
    if (wanted != candidate_) {
        candidate_ = wanted;
        candidate_ticks_ = 0U;
    }
    if (++candidate_ticks_ < kSettleSamples) {
        return false;
    }
    candidate_ticks_ = 0U;
    wanted_out = wanted;
    return true;
}

esp_err_t AutoRotate::TurnLocked(bool rotated) {
    if (display_.Rotated180() == rotated) {
        return ESP_OK;
    }
    const esp_err_t status = display_.SetRotated180(rotated);
    if (status != ESP_OK) {
        ESP_LOGW(kTag, "could not turn the screen: %s", esp_err_to_name(status));
        return status;
    }
    sensors_.SetScreenRotated180(rotated);
    // The panel now maps every pixel to the opposite corner: redraw everything.
    lv_obj_invalidate(lv_screen_active());
    lv_obj_invalidate(lv_layer_top());
    lv_obj_invalidate(lv_layer_sys());
    return ESP_OK;
}

}  // namespace micropixel::platform::cheeko_gotchi
