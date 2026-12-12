#pragma once

#include <atomic>
#include <cstdint>

#include "audio_codec_if.h"
#include "driver/i2c_master.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "platform/audio/codec_i2c_control.hpp"
#include "platform/audio/speech_detector.hpp"

namespace micropixel::platform::buses {
class I2cExecutor;
}

namespace micropixel::platform::audio {

class I2sCodecAudioSink;

struct Es7210MicrophoneConfig final {
    const char* name{};
    const char* log_tag{};
    int i2c_port{};
    uint32_t i2c_clock_hz{100000U};
    float gain_db{30.0F};
    // Logs a level line this often for self_test_seconds after capture starts.
    uint32_t self_test_report_ms{2000U};
    uint32_t self_test_seconds{60U};
};

// Level of the most recent capture window, in dBFS (0 = full scale).
struct MicrophoneLevel final {
    int16_t left_peak_dbfs{-96};
    int16_t right_peak_dbfs{-96};
    int16_t rms_dbfs{-96};
    uint32_t frames_captured{};
    // Always-on speech detection on the capture path (see SpeechDetector).
    bool speaking{};
    int16_t noise_floor_dbfs{-96};
    uint32_t speech_events{};  // Speech runs that have started since boot.
};

// ES7210 microphone ADC in I2S slave mode on the receive half of a
// full-duplex I2sCodecAudioSink. MIC1 lands in the left slot and MIC2 in the
// right. A Host-owned task records into a one-second PSRAM ring of mono
// samples and keeps the latest level; nothing here reaches Guest Apps yet.
class Es7210Microphone final {
   public:
    explicit Es7210Microphone(Es7210MicrophoneConfig config) : config_(config) {}
    Es7210Microphone(const Es7210Microphone&) = delete;
    Es7210Microphone& operator=(const Es7210Microphone&) = delete;

    // Finds the ADC at 0x40..0x43 and attaches it to the shared bus.
    [[nodiscard]] esp_err_t Configure(i2c_master_bus_handle_t bus, buses::I2cExecutor& executor);
    // Starts the capture task. It waits for the sink to finish Initialize().
    [[nodiscard]] esp_err_t Start(I2sCodecAudioSink& sink, uint32_t sample_rate, BaseType_t core);
    [[nodiscard]] bool Running() const { return running_.load(std::memory_order_acquire); }
    [[nodiscard]] uint8_t Address() const { return control_.Address(); }
    [[nodiscard]] MicrophoneLevel Level() const;
    // Copies up to frame_count of the most recent mono samples, oldest first.
    [[nodiscard]] uint32_t CopyRecent(int16_t* samples, uint32_t frame_count) const;

   private:
    static constexpr uint32_t kChunkFrames = 160U;  // 10 ms at 16 kHz.

    struct Workspace;

    static void TaskEntry(void* context);
    void TaskLoop();
    [[nodiscard]] esp_err_t OpenCodec();
    void LogGainRegisters() const;
    void Publish(const int16_t* frames, uint32_t frame_count);

    Es7210MicrophoneConfig config_{};
    CodecI2cControl control_{};
    I2sCodecAudioSink* sink_{};
    const audio_codec_if_t* codec_if_{};
    uint32_t sample_rate_{};
    TaskHandle_t task_{};
    Workspace* workspace_{};
    StaticSemaphore_t ring_lock_storage_{};
    SemaphoreHandle_t ring_lock_{};
    std::atomic<bool> running_{};
    std::atomic<int16_t> left_peak_dbfs_{-96};
    std::atomic<int16_t> right_peak_dbfs_{-96};
    std::atomic<int16_t> rms_dbfs_{-96};
    std::atomic<uint32_t> frames_captured_{};
    SpeechDetector detector_{};
    std::atomic<bool> speaking_{};
    std::atomic<int16_t> noise_floor_dbfs_{-96};
    std::atomic<uint32_t> speech_events_{};
};

}  // namespace micropixel::platform::audio
