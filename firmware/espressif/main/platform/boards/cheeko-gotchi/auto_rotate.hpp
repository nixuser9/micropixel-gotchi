// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <atomic>
#include <cstdint>

#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace micropixel::platform::cheeko_gotchi {

class DisplayHardware;
class SensorPeripheral;

// Turns the screen upside down, and back, when the board is held that way.
// A small task samples the accelerometer, then takes the LVGL adapter lock only
// to flip the panel and redraw. It must never read the sensor while holding
// that lock: the I2C worker takes the lock to deliver touch events, so a read
// made under it would wait on a worker that is waiting on the lock.
// Only 0 and 180 degrees are supported: every Host screen and App is laid out
// for landscape 296x240.
class AutoRotate final {
   public:
    AutoRotate(DisplayHardware& display, SensorPeripheral& sensors) : display_(display), sensors_(sensors) {}
    AutoRotate(const AutoRotate&) = delete;
    AutoRotate& operator=(const AutoRotate&) = delete;

    // Called from the Host task. Turning it off returns the screen upright.
    [[nodiscard]] esp_err_t SetEnabled(bool enabled);
    [[nodiscard]] bool Enabled() const { return enabled_.load(std::memory_order_acquire); }

   private:
    static void TaskEntry(void* context);
    void TaskLoop();
    // Returns true when the sampled orientation is settled and different.
    [[nodiscard]] bool Sample(bool& wanted_out);
    [[nodiscard]] esp_err_t TurnLocked(bool rotated);

    DisplayHardware& display_;
    SensorPeripheral& sensors_;
    TaskHandle_t task_{};
    std::atomic<bool> enabled_{};
    bool candidate_{};
    uint8_t candidate_ticks_{};
};

}  // namespace micropixel::platform::cheeko_gotchi
