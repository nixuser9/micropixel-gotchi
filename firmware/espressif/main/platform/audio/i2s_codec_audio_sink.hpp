#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>

#include "audio_codec_ctrl_if.h"
#include "audio_codec_data_if.h"
#include "audio_codec_gpio_if.h"
#include "audio_codec_if.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/i2s_std.h"
#include "esp_codec_dev.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "platform/audio/audio_output_peripheral.hpp"
#include "platform/audio/codec_i2c_control.hpp"

namespace micropixel::platform::buses {
class I2cExecutor;
}

namespace micropixel::platform::audio {

struct I2sCodecAudioConfig final {
    using AmplifierSetter = esp_err_t (*)(void* context, bool enabled);

    const char* name{};
    const char* log_tag{};
    int i2c_port{};
    int i2s_port{};
    gpio_num_t master_clock{GPIO_NUM_NC};
    gpio_num_t bit_clock{GPIO_NUM_NC};
    gpio_num_t word_select{GPIO_NUM_NC};
    gpio_num_t data_out{GPIO_NUM_NC};
    // Optional capture line from an ADC that shares this bus's clocks. When
    // set, the sink opens the port full duplex and exposes the receive side.
    gpio_num_t data_in{GPIO_NUM_NC};
    gpio_num_t amplifier_enable{GPIO_NUM_NC};
    AmplifierSetter amplifier_setter{};
    void* amplifier_context{};
    // Seven-bit address as required by i2c_master_bus_add_device().
    uint8_t codec_i2c_address{};
    uint32_t sample_rate{16000U};
    uint32_t i2c_clock_hz{100000U};
    uint32_t amplifier_preroll_ms{24U};
    uint32_t dma_descriptor_count{6U};
    uint32_t dma_frame_count{240U};
    uint8_t output_channels{2U};
    bool amplifier_active_low{};
    // Always-on boards can reject a missing codec before publishing audio.
    // Power-gated boards leave this false and probe when the rail is enabled.
    bool probe_before_attach{};
};

// Shared transport and lifecycle base for register-controlled I2S codecs.
// Concrete codecs only create their codec interface; this class owns I2C
// serialization, I2S DMA, sample conversion and esp_codec_dev lifetime.
class I2sCodecAudioSink : public AudioOutputPeripheral {
   public:
    explicit I2sCodecAudioSink(I2sCodecAudioConfig config) : config_(config) {}

    [[nodiscard]] esp_err_t Configure(i2c_master_bus_handle_t bus, buses::I2cExecutor& executor);
    [[nodiscard]] esp_err_t Initialize() override;
    [[nodiscard]] esp_err_t Start(int32_t* scratch_frames, uint32_t frame_count) override;
    [[nodiscard]] esp_err_t Write(const int32_t* frames, uint32_t frame_count) override;
    [[nodiscard]] esp_err_t Stop() override;
    void Shutdown() override;
    [[nodiscard]] const char* Name() const override { return config_.name; }
    [[nodiscard]] uint32_t SampleRate() const override { return config_.sample_rate; }

    // Capture side of a full-duplex port. The receive channel shares the
    // transmit clocks, so enabling capture keeps transmit DMA running (it
    // sends silence while no App plays). CaptureAvailable() turns true once
    // Initialize() has finished; capture uses 16-bit stereo frames at
    // SampleRate().
    [[nodiscard]] bool CaptureAvailable() const { return capture_ready_.load(std::memory_order_acquire); }
    [[nodiscard]] esp_err_t SetCaptureEnabled(bool enabled);
    [[nodiscard]] esp_err_t ReadCapture(int16_t* frames, size_t capacity_bytes, size_t& read_bytes, TickType_t timeout);

   protected:
    [[nodiscard]] virtual const audio_codec_if_t* CreateCodec(const audio_codec_ctrl_if_t* control,
                                                              const audio_codec_gpio_if_t* gpio) = 0;
    [[nodiscard]] const I2sCodecAudioConfig& Config() const { return config_; }

   private:
    static constexpr uint32_t kMaximumChunkFrames = 128U;

    // Locks channel state transitions shared by the audio task (Start, Stop,
    // Shutdown) and a capture task (SetCaptureEnabled, ReadCapture).
    class ChannelLock final {
       public:
        explicit ChannelLock(SemaphoreHandle_t lock, TickType_t timeout = portMAX_DELAY)
            : lock_(lock), held_(lock != nullptr && xSemaphoreTake(lock, timeout) == pdTRUE) {}
        ~ChannelLock() {
            if (held_) {
                (void)xSemaphoreGive(lock_);
            }
        }
        ChannelLock(const ChannelLock&) = delete;
        ChannelLock& operator=(const ChannelLock&) = delete;
        [[nodiscard]] bool held() const { return held_; }  // NOLINT(readability-identifier-naming)

       private:
        SemaphoreHandle_t lock_;
        bool held_;
    };

    [[nodiscard]] int AmplifierLevel(bool enabled) const;
    [[nodiscard]] esp_err_t SetAmplifier(bool enabled) const;
    [[nodiscard]] esp_err_t FailInitialization(esp_err_t status);
    [[nodiscard]] esp_err_t EnableTransmitLocked();
    [[nodiscard]] esp_err_t InitializeChannels();

    I2sCodecAudioConfig config_{};
    CodecI2cControl control_{};
    StaticSemaphore_t channel_lock_storage_{};
    SemaphoreHandle_t channel_lock_{};
    i2s_chan_handle_t tx_{};
    i2s_chan_handle_t rx_{};
    const audio_codec_data_if_t* data_if_{};
    const audio_codec_gpio_if_t* gpio_if_{};
    const audio_codec_if_t* codec_if_{};
    esp_codec_dev_handle_t codec_{};
    bool codec_opened_{};
    bool output_enabled_{};
    bool playback_active_{};
    bool capture_enabled_{};
    std::atomic<bool> capture_ready_{};
    int16_t* converted_frames_{};
};

}  // namespace micropixel::platform::audio
