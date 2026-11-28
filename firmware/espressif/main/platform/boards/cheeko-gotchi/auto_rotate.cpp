// SPDX-License-Identifier: Apache-2.0
#include "platform/boards/cheeko-gotchi/auto_rotate.hpp"

#include <cmath>

#include "esp_log.h"
#include "esp_lv_adapter.h"
#include "platform/boards/cheeko-gotchi/display_hardware.hpp"
#include "platform/boards/cheeko-gotchi/sensor_peripheral.hpp"

namespace micropixel::platform::cheeko_gotchi {
namespace {

constexpr char kTag[] = "gotchi_rotate";
constexpr uint32_t kSamplePeriodMs = 250U;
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
    if (esp_lv_adapter_lock(-1) != ESP_OK) {
        return ESP_ERR_TIMEOUT;
    }
    esp_err_t status = ESP_OK;
    if (enabled) {
        if (timer_ == nullptr) {
            timer_ = lv_timer_create(TimerEntry, kSamplePeriodMs, this);
        }
        if (timer_ == nullptr) {
            status = ESP_ERR_NO_MEM;
        } else {
            candidate_ = display_.Rotated180();
            candidate_ticks_ = 0U;
            lv_timer_resume(timer_);
        }
    } else {
        if (timer_ != nullptr) {
            lv_timer_pause(timer_);
        }
        ApplyLocked(false);
    }
    if (status == ESP_OK) {
        enabled_.store(enabled, std::memory_order_release);
    }
    esp_lv_adapter_unlock();
    if (!enabled) {
        sensors_.ReleaseHost();
    }
    ESP_LOGI(kTag, "auto-rotate %s", status == ESP_OK ? (enabled ? "on" : "off") : esp_err_to_name(status));
    return status;
}

void AutoRotate::TimerEntry(lv_timer_t* timer) {
    auto* rotate = static_cast<AutoRotate*>(lv_timer_get_user_data(timer));
    if (rotate != nullptr && rotate->Enabled()) {
        rotate->Sample();
    }
}

void AutoRotate::Sample() {
    float values[3]{};
    if (sensors_.ReadHost(values) != ESP_OK) {
        return;
    }
    const float gravity = std::sqrt(values[0] * values[0] + values[1] * values[1] + values[2] * values[2]);
    if (gravity < kMinimumGravity || gravity > kMaximumGravity || std::fabs(values[2]) / gravity > kFlatThreshold) {
        candidate_ticks_ = 0U;
        return;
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
        return;
    }
    if (wanted != candidate_) {
        candidate_ = wanted;
        candidate_ticks_ = 0U;
    }
    if (++candidate_ticks_ >= kSettleSamples) {
        candidate_ticks_ = 0U;
        ApplyLocked(wanted);
    }
}

void AutoRotate::ApplyLocked(bool rotated) {
    if (display_.Rotated180() == rotated) {
        return;
    }
    const esp_err_t status = display_.SetRotated180(rotated);
    if (status != ESP_OK) {
        ESP_LOGW(kTag, "could not turn the screen: %s", esp_err_to_name(status));
        return;
    }
    sensors_.SetScreenRotated180(rotated);
    // The panel now maps every pixel to the opposite corner: redraw everything.
    lv_obj_invalidate(lv_screen_active());
    lv_obj_invalidate(lv_layer_top());
    lv_obj_invalidate(lv_layer_sys());
}

}  // namespace micropixel::platform::cheeko_gotchi
