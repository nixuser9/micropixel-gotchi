#pragma once

#include <cstdint>

#include "audio_codec_ctrl_if.h"
#include "driver/i2c_master.h"
#include "esp_err.h"

namespace micropixel::platform::buses {
class I2cExecutor;
}

namespace micropixel::platform::audio {

// esp_codec_dev register-control interface that routes every codec register
// access through the board's shared I2C executor. A codec driver receives
// Interface(); the object must outlive every codec created from it.
class CodecI2cControl final {
   public:
    CodecI2cControl() = default;
    CodecI2cControl(const CodecI2cControl&) = delete;
    CodecI2cControl& operator=(const CodecI2cControl&) = delete;

    // Probes the seven-bit address on the shared bus without attaching it.
    [[nodiscard]] static esp_err_t Probe(i2c_master_bus_handle_t bus, buses::I2cExecutor& executor, uint8_t address);

    // Attaches the codec once for the board lifetime and opens the interface.
    [[nodiscard]] esp_err_t Attach(i2c_master_bus_handle_t bus, buses::I2cExecutor& executor, uint8_t address, int port,
                                   uint32_t clock_hz);
    [[nodiscard]] bool Attached() const { return state_.device != nullptr; }
    // Reopens the interface after Close(); fails when it was never attached.
    [[nodiscard]] bool Open();
    void Close() { state_.open = false; }
    [[nodiscard]] const audio_codec_ctrl_if_t* Interface() const { return &state_.interface; }
    [[nodiscard]] uint8_t Address() const { return state_.address; }

   private:
    // esp_codec_dev hands the interface pointer back to every callback, so the
    // interface stays the first member of this standard-layout state.
    struct State final {
        audio_codec_ctrl_if_t interface{};
        buses::I2cExecutor* executor{};
        i2c_master_dev_handle_t device{};
        uint8_t address{};
        int port{};
        bool open{};
    };

    static State& FromInterface(const audio_codec_ctrl_if_t* interface);
    static int ControlOpen(const audio_codec_ctrl_if_t* interface, void*, int);
    static bool ControlIsOpen(const audio_codec_ctrl_if_t* interface);
    static int ControlRead(const audio_codec_ctrl_if_t* interface, int reg, int reg_len, void* data, int data_len);
    static int ControlWrite(const audio_codec_ctrl_if_t* interface, int reg, int reg_len, void* data, int data_len);
    static int ControlClose(const audio_codec_ctrl_if_t* interface);

    State state_{};
};

}  // namespace micropixel::platform::audio
