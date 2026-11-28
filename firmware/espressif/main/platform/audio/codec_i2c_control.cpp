#include "platform/audio/codec_i2c_control.hpp"

#include <cstddef>
#include <cstring>
#include <type_traits>

#include "esp_check.h"
#include "esp_codec_dev_types.h"
#include "platform/buses/i2c_executor.hpp"

namespace micropixel::platform::audio {
namespace {

constexpr char kTag[] = "codec_i2c";
constexpr int kI2cTimeoutMs = 100;

}  // namespace

CodecI2cControl::State& CodecI2cControl::FromInterface(const audio_codec_ctrl_if_t* interface) {
    static_assert(std::is_standard_layout_v<State>);
    static_assert(offsetof(State, interface) == 0U);
    return *reinterpret_cast<State*>(const_cast<audio_codec_ctrl_if_t*>(interface));
}

int CodecI2cControl::ControlOpen(const audio_codec_ctrl_if_t* interface, void*, int) {
    State& state = FromInterface(interface);
    state.open = state.executor != nullptr && state.device != nullptr;
    return state.open ? ESP_CODEC_DEV_OK : ESP_CODEC_DEV_WRONG_STATE;
}

bool CodecI2cControl::ControlIsOpen(const audio_codec_ctrl_if_t* interface) {
    return interface != nullptr && FromInterface(interface).open;
}

int CodecI2cControl::ControlRead(const audio_codec_ctrl_if_t* interface, int reg, int reg_len, void* data,
                                 int data_len) {
    if (interface == nullptr || data == nullptr || reg_len < 1 || reg_len > 2 || data_len < 1) {
        return ESP_CODEC_DEV_INVALID_ARG;
    }
    State& state = FromInterface(interface);
    if (!state.open || state.executor == nullptr || state.device == nullptr) {
        return ESP_CODEC_DEV_WRONG_STATE;
    }
    struct Request final {
        i2c_master_dev_handle_t device;
        uint8_t address[2];
        int address_length;
        void* data;
        int data_length;
    } request{
        .device = state.device,
        .address = {static_cast<uint8_t>(reg_len > 1 ? reg >> 8 : reg), static_cast<uint8_t>(reg)},
        .address_length = reg_len,
        .data = data,
        .data_length = data_len,
    };
    if (reg_len == 1) {
        request.address[0] = static_cast<uint8_t>(reg);
    }
    const esp_err_t status = state.executor->Invoke(
        buses::I2cExecutor::Priority::kHigh,
        [](void* context) {
            auto& requested = *static_cast<Request*>(context);
            return i2c_master_transmit_receive(requested.device, requested.address, requested.address_length,
                                               static_cast<uint8_t*>(requested.data), requested.data_length,
                                               kI2cTimeoutMs);
        },
        &request);
    return status == ESP_OK ? ESP_CODEC_DEV_OK : ESP_CODEC_DEV_READ_FAIL;
}

int CodecI2cControl::ControlWrite(const audio_codec_ctrl_if_t* interface, int reg, int reg_len, void* data,
                                  int data_len) {
    if (interface == nullptr || data == nullptr || reg_len < 1 || reg_len > 2 || data_len < 0 ||
        reg_len + data_len > 8) {
        return ESP_CODEC_DEV_INVALID_ARG;
    }
    State& state = FromInterface(interface);
    if (!state.open || state.executor == nullptr || state.device == nullptr) {
        return ESP_CODEC_DEV_WRONG_STATE;
    }
    struct Request final {
        i2c_master_dev_handle_t device;
        uint8_t bytes[8];
        int length;
    } request{.device = state.device, .bytes = {}, .length = reg_len + data_len};
    if (reg_len > 1) {
        request.bytes[0] = static_cast<uint8_t>(reg >> 8);
        request.bytes[1] = static_cast<uint8_t>(reg);
    } else {
        request.bytes[0] = static_cast<uint8_t>(reg);
    }
    std::memcpy(request.bytes + reg_len, data, static_cast<size_t>(data_len));
    const esp_err_t status = state.executor->Invoke(
        buses::I2cExecutor::Priority::kHigh,
        [](void* context) {
            auto& requested = *static_cast<Request*>(context);
            return i2c_master_transmit(requested.device, requested.bytes, requested.length, kI2cTimeoutMs);
        },
        &request);
    return status == ESP_OK ? ESP_CODEC_DEV_OK : ESP_CODEC_DEV_WRITE_FAIL;
}

int CodecI2cControl::ControlClose(const audio_codec_ctrl_if_t* interface) {
    if (interface == nullptr) {
        return ESP_CODEC_DEV_INVALID_ARG;
    }
    FromInterface(interface).open = false;
    return ESP_CODEC_DEV_OK;
}

esp_err_t CodecI2cControl::Probe(i2c_master_bus_handle_t bus, buses::I2cExecutor& executor, uint8_t address) {
    if (bus == nullptr || address == 0U) {
        return ESP_ERR_INVALID_ARG;
    }
    struct ProbeRequest final {
        i2c_master_bus_handle_t bus;
        uint16_t address;
    } request{.bus = bus, .address = address};
    return executor.Invoke(
        buses::I2cExecutor::Priority::kHigh,
        [](void* context) {
            const auto& requested = *static_cast<ProbeRequest*>(context);
            return i2c_master_probe(requested.bus, requested.address, kI2cTimeoutMs);
        },
        &request);
}

esp_err_t CodecI2cControl::Attach(i2c_master_bus_handle_t bus, buses::I2cExecutor& executor, uint8_t address, int port,
                                  uint32_t clock_hz) {
    if (bus == nullptr || address == 0U || clock_hz == 0U || state_.device != nullptr) {
        return ESP_ERR_INVALID_ARG;
    }
    i2c_device_config_t device_config{};
    device_config.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    device_config.device_address = address;
    device_config.scl_speed_hz = clock_hz;
    i2c_master_dev_handle_t device{};
    ESP_RETURN_ON_ERROR(i2c_master_bus_add_device(bus, &device_config, &device), kTag,
                        "attach codec control bus failed");
    state_.interface = {};
    state_.interface.open = ControlOpen;
    state_.interface.is_open = ControlIsOpen;
    state_.interface.read_reg = ControlRead;
    state_.interface.write_reg = ControlWrite;
    auto configure_optional_info = []<typename Interface>(Interface& interface) {
        if constexpr (requires { interface.get_info; }) {
            interface.get_info = [](const audio_codec_ctrl_if_t* raw, auto* info) -> int {
                if (raw == nullptr || info == nullptr) {
                    return ESP_CODEC_DEV_INVALID_ARG;
                }
                const State& state = FromInterface(raw);
                *info = {};
                info->type = static_cast<decltype(info->type)>(1);
                info->i2c.addr = static_cast<uint16_t>(state.address << 1U);
                info->i2c.port = static_cast<uint8_t>(state.port);
                return ESP_CODEC_DEV_OK;
            };
        }
    };
    configure_optional_info(state_.interface);
    state_.interface.close = ControlClose;
    state_.executor = &executor;
    state_.device = device;
    state_.address = address;
    state_.port = port;
    state_.open = true;
    return ESP_OK;
}

bool CodecI2cControl::Open() { return ControlOpen(&state_.interface, nullptr, 0) == ESP_CODEC_DEV_OK; }

}  // namespace micropixel::platform::audio
