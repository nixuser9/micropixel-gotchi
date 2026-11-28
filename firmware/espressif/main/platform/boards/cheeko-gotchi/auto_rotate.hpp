// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <atomic>
#include <cstdint>

#include "esp_err.h"
#include "lvgl.h"

namespace micropixel::platform::cheeko_gotchi {

class DisplayHardware;
class SensorPeripheral;

// Turns the screen upside down, and back, when the board is held that way.
// The accelerometer is sampled from an LVGL timer, so the panel flip and the
// full redraw run on the LVGL task with its lock held. Only 0 and 180 degrees
// are supported: every Host screen and App is laid out for landscape 296x240.
class AutoRotate final {
   public:
    AutoRotate(DisplayHardware& display, SensorPeripheral& sensors) : display_(display), sensors_(sensors) {}
    AutoRotate(const AutoRotate&) = delete;
    AutoRotate& operator=(const AutoRotate&) = delete;

    // Called from the Host task. Turning it off returns the screen upright.
    [[nodiscard]] esp_err_t SetEnabled(bool enabled);
    [[nodiscard]] bool Enabled() const { return enabled_.load(std::memory_order_acquire); }

   private:
    static void TimerEntry(lv_timer_t* timer);
    void Sample();
    void ApplyLocked(bool rotated);

    DisplayHardware& display_;
    SensorPeripheral& sensors_;
    lv_timer_t* timer_{};
    std::atomic<bool> enabled_{};
    bool candidate_{};
    uint8_t candidate_ticks_{};
};

}  // namespace micropixel::platform::cheeko_gotchi
