// SPDX-License-Identifier: Apache-2.0
#include "platform/boards/cheeko-gotchi/sensor_peripheral.hpp"

#include "esp_check.h"

namespace micropixel::platform::cheeko_gotchi {
namespace {

constexpr uint32_t kHostIntervalUs = 100000U;

}  // namespace

esp_err_t SensorPeripheral::Initialize(i2c_master_bus_handle_t bus, buses::I2cExecutor& i2c_executor) {
    bus_ = bus;
    executor_ = &i2c_executor;
    // Touch polling already owns the bus, so the probe runs on the I2C worker.
    const esp_err_t probe_status = i2c_executor.Invoke(
        buses::I2cExecutor::Priority::kHigh,
        [](void* context) {
            auto* sensors = static_cast<SensorPeripheral*>(context);
            return sensors->acceleration_.Initialize(sensors->bus_);
        },
        this);
    if (probe_status != ESP_OK) {
        return probe_status;
    }
    return peripheral_.Initialize(i2c_executor);
}

int32_t SensorPeripheral::GetInfo(device::PeripheralChannelId channel, micropixel_sensor_info_t& info_out) const {
    return peripheral_.GetInfo(channel, info_out);
}

int32_t SensorPeripheral::Start(device::PeripheralChannelId channel, uint32_t interval_us) {
    const int32_t status = peripheral_.Start(channel, interval_us);
    if (status == MICROPIXEL_STATUS_OK) {
        guest_active_.store(true, std::memory_order_release);
    }
    return status;
}

void SensorPeripheral::ToAppFrame(float (&values)[3]) {
    // The sensor sits on the back of the board, turned for the portrait
    // panel: raw X points to the bottom of the landscape screen, raw Y to
    // its left and raw Z into it. Apps expect X right, Y up, Z out of the
    // screen (measured: lying face up reads raw Z = -1 g).
    const float raw_x = values[0];
    const float raw_y = values[1];
    values[0] = -raw_y;
    values[1] = -raw_x;
    values[2] = -values[2];
}

esp_err_t SensorPeripheral::ReadHost(float (&values)[3]) {
    if (!acceleration_.available() || executor_ == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }
    if (guest_active_.load(std::memory_order_acquire)) {
        device::SensorValues sample{};
        if (peripheral_.Read(kAcceleration, sample) != MICROPIXEL_STATUS_OK) {
            return ESP_ERR_NOT_FINISHED;
        }
        values[0] = sample.values[0];
        values[1] = sample.values[1];
        values[2] = sample.values[2];
    } else {
        struct Request final {
            SensorPeripheral* sensors;
            float* values;
        } request{this, values};
        const esp_err_t status = executor_->Invoke(
            buses::I2cExecutor::Priority::kLow,
            [](void* context) {
                auto& requested = *static_cast<Request*>(context);
                SensorPeripheral& sensors = *requested.sensors;
                if (!sensors.host_configured_.load(std::memory_order_acquire)) {
                    ESP_RETURN_ON_ERROR(sensors.acceleration_.Configure(kHostIntervalUs), "gotchi_sensors",
                                        "configure accelerometer failed");
                    sensors.host_configured_.store(true, std::memory_order_release);
                }
                float raw[3]{};
                ESP_RETURN_ON_ERROR(sensors.acceleration_.Read(raw), "gotchi_sensors", "read accelerometer failed");
                requested.values[0] = raw[0];
                requested.values[1] = raw[1];
                requested.values[2] = raw[2];
                return ESP_OK;
            },
            &request);
        if (status != ESP_OK) {
            return status;
        }
    }
    ToAppFrame(values);
    return ESP_OK;
}

void SensorPeripheral::ReleaseHost() {
    if (executor_ == nullptr || guest_active_.load(std::memory_order_acquire) ||
        !host_configured_.exchange(false, std::memory_order_acq_rel)) {
        return;
    }
    (void)executor_->Invoke(
        buses::I2cExecutor::Priority::kLow,
        [](void* context) { return static_cast<SensorPeripheral*>(context)->acceleration_.Suspend(); }, this);
}

int32_t SensorPeripheral::Read(device::PeripheralChannelId channel, device::SensorValues& values_out) {
    const int32_t status = peripheral_.Read(channel, values_out);
    if (status == MICROPIXEL_STATUS_OK) {
        float values[3]{values_out.values[0], values_out.values[1], values_out.values[2]};
        ToAppFrame(values);
        if (screen_rotated_.load(std::memory_order_relaxed)) {
            values[0] = -values[0];
            values[1] = -values[1];
        }
        values_out.values[0] = values[0];
        values_out.values[1] = values[1];
        values_out.values[2] = values[2];
    }
    return status;
}

void SensorPeripheral::Stop(device::PeripheralChannelId channel) {
    peripheral_.Stop(channel);
    // Stopping powers the sensor down, so a Host reader configures it again.
    guest_active_.store(false, std::memory_order_release);
    host_configured_.store(false, std::memory_order_release);
}

}  // namespace micropixel::platform::cheeko_gotchi
