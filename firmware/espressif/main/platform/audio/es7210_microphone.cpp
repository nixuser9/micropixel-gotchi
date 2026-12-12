#include "platform/audio/es7210_microphone.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>

#include "es7210_adc.h"
#include "esp_codec_dev_types.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "platform/audio/i2s_codec_audio_sink.hpp"
#include "work/task_policy.hpp"

namespace micropixel::platform::audio {
namespace {

constexpr uint8_t kFirstAddress = 0x40U;
constexpr uint8_t kLastAddress = 0x43U;
constexpr uint32_t kRingFrames = 16000U;  // One second at the 16 kHz board rate.
constexpr uint32_t kTaskStackBytes = 4096U;
constexpr TickType_t kReadTimeout = pdMS_TO_TICKS(100U);
constexpr TickType_t kSinkPollDelay = pdMS_TO_TICKS(50U);
constexpr uint32_t kSinkWaitPolls = 200U;  // Ten seconds.
constexpr uint32_t kMclkMultiple = 256U;
constexpr int16_t kSilenceDbfs = -96;
constexpr int kMic1GainRegister = 0x43;

int16_t ToDbfs(double magnitude) {
    if (magnitude < 1.0) {
        return kSilenceDbfs;
    }
    const double dbfs = 20.0 * std::log10(magnitude / 32768.0);
    return static_cast<int16_t>(std::clamp(dbfs, static_cast<double>(kSilenceDbfs), 0.0));
}

}  // namespace

struct Es7210Microphone::Workspace final {
    int16_t chunk[kChunkFrames * 2U];
    int16_t ring[kRingFrames];
    uint32_t ring_head;
    uint32_t ring_count;
};

esp_err_t Es7210Microphone::Configure(i2c_master_bus_handle_t bus, buses::I2cExecutor& executor) {
    if (config_.name == nullptr || config_.log_tag == nullptr || bus == nullptr || control_.Attached()) {
        return ESP_ERR_INVALID_ARG;
    }
    esp_err_t status = ESP_ERR_NOT_FOUND;
    uint8_t address = kFirstAddress;
    for (; address <= kLastAddress; ++address) {
        status = CodecI2cControl::Probe(bus, executor, address);
        if (status == ESP_OK) {
            break;
        }
    }
    if (status != ESP_OK) {
        ESP_LOGW(config_.log_tag, "%s did not acknowledge at I2C 0x%02x-0x%02x", config_.name, kFirstAddress,
                 kLastAddress);
        return ESP_ERR_NOT_FOUND;
    }
    return control_.Attach(bus, executor, address, config_.i2c_port, config_.i2c_clock_hz);
}

esp_err_t Es7210Microphone::Start(I2sCodecAudioSink& sink, uint32_t sample_rate, BaseType_t core) {
    if (!control_.Attached() || task_ != nullptr || sample_rate == 0U) {
        return ESP_ERR_INVALID_STATE;
    }
    workspace_ = static_cast<Workspace*>(heap_caps_calloc(1U, sizeof(Workspace), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (workspace_ == nullptr) {
        return ESP_ERR_NO_MEM;
    }
    ring_lock_ = xSemaphoreCreateMutexStatic(&ring_lock_storage_);
    sink_ = &sink;
    sample_rate_ = sample_rate;
    if (xTaskCreatePinnedToCore(TaskEntry, "mic_capture", kTaskStackBytes, this, task_policy::kAudioDecodePriority,
                                &task_, core) != pdPASS) {
        heap_caps_free(workspace_);
        workspace_ = nullptr;
        task_ = nullptr;
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

esp_err_t Es7210Microphone::OpenCodec() {
    es7210_codec_cfg_t codec_config{};
    codec_config.ctrl_if = control_.Interface();
    codec_config.master_mode = false;
    codec_config.mic_selected = ES7210_SEL_MIC1 | ES7210_SEL_MIC2;
    codec_config.mclk_src = ES7210_MCLK_FROM_PAD;
    codec_config.mclk_div = kMclkMultiple;
    codec_if_ = es7210_codec_new(&codec_config);
    if (codec_if_ == nullptr) {
        return ESP_FAIL;
    }
    esp_codec_dev_sample_info_t sample{};
    sample.bits_per_sample = 16U;
    sample.channel = 2U;
    sample.channel_mask = 0x03U;
    sample.sample_rate = sample_rate_;
    sample.mclk_multiple = kMclkMultiple;
    // Gain goes in after enable(), the order esp_codec_dev_open() followed by
    // esp_codec_dev_set_in_gain() uses. Raising the gain before enable() had no
    // audible effect on the Gotchi, so starting the ADC likely resets the PGA.
    if (codec_if_->set_fs(codec_if_, &sample) != ESP_CODEC_DEV_OK ||
        codec_if_->enable(codec_if_, true) != ESP_CODEC_DEV_OK ||
        codec_if_->set_mic_gain(codec_if_, config_.gain_db) != ESP_CODEC_DEV_OK) {
        return ESP_FAIL;
    }
    LogGainRegisters();
    return ESP_OK;
}

void Es7210Microphone::LogGainRegisters() const {
    const audio_codec_ctrl_if_t* control = control_.Interface();
    uint8_t gains[2]{};
    for (int channel = 0; channel < 2; ++channel) {
        if (control->read_reg(control, kMic1GainRegister + channel, 1, &gains[channel], 1) != ESP_CODEC_DEV_OK) {
            ESP_LOGW(config_.log_tag, "%s: could not read MIC%d gain register", config_.name, channel + 1);
            return;
        }
    }
    // Bits 3:0 hold the PGA step and bit 4 enables the PGA.
    ESP_LOGI(config_.log_tag, "%s gain registers: MIC1=0x%02x MIC2=0x%02x", config_.name, gains[0], gains[1]);
}

void Es7210Microphone::TaskEntry(void* context) {
    static_cast<Es7210Microphone*>(context)->TaskLoop();
    vTaskDelete(nullptr);
}

void Es7210Microphone::Publish(const int16_t* frames, uint32_t frame_count) {
    int32_t left_peak = 0;
    int32_t right_peak = 0;
    double sum_squares = 0.0;
    (void)xSemaphoreTake(ring_lock_, portMAX_DELAY);
    for (uint32_t frame = 0U; frame < frame_count; ++frame) {
        const int32_t left = frames[frame * 2U];
        const int32_t right = frames[frame * 2U + 1U];
        const auto mono = static_cast<int16_t>((left + right) / 2);
        workspace_->ring[workspace_->ring_head] = mono;
        workspace_->ring_head = (workspace_->ring_head + 1U) % kRingFrames;
        workspace_->ring_count = std::min(workspace_->ring_count + 1U, kRingFrames);
        left_peak = std::max(left_peak, std::abs(left));
        right_peak = std::max(right_peak, std::abs(right));
    }
    (void)xSemaphoreGive(ring_lock_);
    for (uint32_t frame = 0U; frame < frame_count; ++frame) {
        const double mono = (static_cast<double>(frames[frame * 2U]) + frames[frame * 2U + 1U]) / 2.0;
        sum_squares += mono * mono;
    }
    left_peak_dbfs_.store(ToDbfs(left_peak), std::memory_order_relaxed);
    right_peak_dbfs_.store(ToDbfs(right_peak), std::memory_order_relaxed);
    const int16_t rms_dbfs = ToDbfs(std::sqrt(sum_squares / std::max<uint32_t>(frame_count, 1U)));
    rms_dbfs_.store(rms_dbfs, std::memory_order_relaxed);
    frames_captured_.fetch_add(frame_count, std::memory_order_relaxed);

    // One detector step per capture chunk (10 ms), on the capture task only.
    const SpeechDetector::Event event = detector_.Update(static_cast<float>(rms_dbfs));
    noise_floor_dbfs_.store(static_cast<int16_t>(std::lround(detector_.NoiseFloorDbfs())), std::memory_order_relaxed);
    if (event == SpeechDetector::Event::kSpeechStart) {
        speaking_.store(true, std::memory_order_release);
        const uint32_t count = speech_events_.fetch_add(1U, std::memory_order_relaxed) + 1U;
        ESP_LOGI(config_.log_tag, "speech start (#%lu, floor %.0f dBFS)", static_cast<unsigned long>(count),
                 static_cast<double>(detector_.NoiseFloorDbfs()));
    } else if (event == SpeechDetector::Event::kSpeechEnd) {
        speaking_.store(false, std::memory_order_release);
        ESP_LOGI(config_.log_tag, "speech end (%lu ms)",
                 static_cast<unsigned long>(detector_.LastSpeechFrames() * 10U));
    }
}

void Es7210Microphone::TaskLoop() {
    uint32_t polls = 0U;
    while (!sink_->CaptureAvailable() && polls < kSinkWaitPolls) {
        vTaskDelay(kSinkPollDelay);
        ++polls;
    }
    if (!sink_->CaptureAvailable()) {
        ESP_LOGW(config_.log_tag, "%s: audio sink never offered a capture channel", config_.name);
        return;
    }
    esp_err_t status = OpenCodec();
    if (status == ESP_OK) {
        status = sink_->SetCaptureEnabled(true);
    }
    if (status != ESP_OK) {
        ESP_LOGE(config_.log_tag, "%s start failed: %s", config_.name, esp_err_to_name(status));
        return;
    }
    running_.store(true, std::memory_order_release);
    ESP_LOGI(config_.log_tag, "%s ready at I2C 0x%02x, %lu Hz, MIC1=left MIC2=right, gain %.0f dB", config_.name,
             control_.Address(), static_cast<unsigned long>(sample_rate_), static_cast<double>(config_.gain_db));

    const int64_t started_us = esp_timer_get_time();
    int64_t next_report_us = started_us + static_cast<int64_t>(config_.self_test_report_ms) * 1000;
    const int64_t self_test_end_us = started_us + static_cast<int64_t>(config_.self_test_seconds) * 1000000;
    uint32_t consecutive_errors = 0U;
    while (sink_->CaptureAvailable()) {
        size_t read_bytes = 0U;
        status = sink_->ReadCapture(workspace_->chunk, sizeof(workspace_->chunk), read_bytes, kReadTimeout);
        if (status != ESP_OK || read_bytes == 0U) {
            if (++consecutive_errors == 10U) {
                ESP_LOGW(config_.log_tag, "%s capture stalled: %s", config_.name, esp_err_to_name(status));
            }
            if (status != ESP_ERR_TIMEOUT) {
                vTaskDelay(kReadTimeout);
            }
            continue;
        }
        consecutive_errors = 0U;
        Publish(workspace_->chunk, static_cast<uint32_t>(read_bytes / (2U * sizeof(int16_t))));
        const int64_t now_us = esp_timer_get_time();
        if (config_.self_test_report_ms != 0U && now_us >= next_report_us && now_us < self_test_end_us) {
            next_report_us = now_us + static_cast<int64_t>(config_.self_test_report_ms) * 1000;
            const MicrophoneLevel level = Level();
            ESP_LOGI(config_.log_tag, "mic level: MIC1 peak %d dBFS, MIC2 peak %d dBFS, rms %d dBFS, frames %lu",
                     level.left_peak_dbfs, level.right_peak_dbfs, level.rms_dbfs,
                     static_cast<unsigned long>(level.frames_captured));
        }
    }
    running_.store(false, std::memory_order_release);
    ESP_LOGW(config_.log_tag, "%s stopped: audio sink shut down", config_.name);
}

MicrophoneLevel Es7210Microphone::Level() const {
    return {
        .left_peak_dbfs = left_peak_dbfs_.load(std::memory_order_relaxed),
        .right_peak_dbfs = right_peak_dbfs_.load(std::memory_order_relaxed),
        .rms_dbfs = rms_dbfs_.load(std::memory_order_relaxed),
        .frames_captured = frames_captured_.load(std::memory_order_relaxed),
        .speaking = speaking_.load(std::memory_order_acquire),
        .noise_floor_dbfs = noise_floor_dbfs_.load(std::memory_order_relaxed),
        .speech_events = speech_events_.load(std::memory_order_relaxed),
    };
}

uint32_t Es7210Microphone::CopyRecent(int16_t* samples, uint32_t frame_count) const {
    if (samples == nullptr || workspace_ == nullptr || ring_lock_ == nullptr ||
        xSemaphoreTake(ring_lock_, portMAX_DELAY) != pdTRUE) {
        return 0U;
    }
    const uint32_t count = std::min(frame_count, workspace_->ring_count);
    uint32_t index = (workspace_->ring_head + kRingFrames - count) % kRingFrames;
    for (uint32_t copied = 0U; copied < count; ++copied) {
        samples[copied] = workspace_->ring[index];
        index = (index + 1U) % kRingFrames;
    }
    (void)xSemaphoreGive(ring_lock_);
    return count;
}

}  // namespace micropixel::platform::audio
