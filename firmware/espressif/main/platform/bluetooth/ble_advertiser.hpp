#pragma once

#include <array>
#include <atomic>
#include <cstdint>

#include "esp_err.h"

struct ble_gap_event;

namespace micropixel::platform::bluetooth {

// Host-owned Bluetooth LE peripheral: brings up the NimBLE stack, exposes the
// standard GAP and GATT services and advertises the device as connectable
// under "<prefix>-XXXX" (last two MAC bytes). Advertising restarts after a
// central disconnects. No Guest API or pairing flow is attached yet. The
// stack can be stopped and started again at runtime.
class BleAdvertiser final {
   public:
    BleAdvertiser() = default;
    BleAdvertiser(const BleAdvertiser&) = delete;
    BleAdvertiser& operator=(const BleAdvertiser&) = delete;

    // Returns ESP_ERR_NOT_SUPPORTED when the firmware was built without
    // CONFIG_BT_NIMBLE_ENABLED. Start and Stop are called from one task.
    [[nodiscard]] esp_err_t Start(const char* name_prefix);
    // Shuts NimBLE and the controller down, returning their internal RAM.
    [[nodiscard]] esp_err_t Stop();
    [[nodiscard]] bool Started() const { return started_.load(std::memory_order_acquire); }
    [[nodiscard]] bool Advertising() const { return advertising_.load(std::memory_order_acquire); }
    [[nodiscard]] bool Connected() const { return connected_.load(std::memory_order_acquire); }
    [[nodiscard]] const char* DeviceName() const { return name_.data(); }

   private:
    static void OnSync();
    static void OnReset(int reason);
    static int OnGapEvent(::ble_gap_event* event, void* context);
    static void HostTask(void* context);
    void Advertise();

    std::array<char, 24U> name_{};
    uint8_t own_address_type_{};
    std::atomic<bool> started_{};
    std::atomic<bool> advertising_{};
    std::atomic<bool> connected_{};
};

}  // namespace micropixel::platform::bluetooth
