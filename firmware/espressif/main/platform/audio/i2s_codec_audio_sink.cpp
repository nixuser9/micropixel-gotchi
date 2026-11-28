#include "platform/audio/i2s_codec_audio_sink.hpp"

#include <cstddef>
#include <cstring>

#include "esp_check.h"
#include "esp_codec_dev_defaults.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "platform/buses/i2c_executor.hpp"

namespace micropixel::platform::audio {
namespace {

constexpr uint32_t kMclkMultiple = 256U;

bool ValidConfig(const I2sCodecAudioConfig& config) {
    return config.name != nullptr && config.log_tag != nullptr && config.master_clock != GPIO_NUM_NC &&
           config.bit_clock != GPIO_NUM_NC && config.word_select != GPIO_NUM_NC && config.data_out != GPIO_NUM_NC &&
           config.codec_i2c_address != 0U && config.sample_rate != 0U && config.i2c_clock_hz != 0U &&
           config.dma_descriptor_count != 0U && config.dma_frame_count != 0U &&
           (config.output_channels == 1U || config.output_channels == 2U);
}

}  // namespace

esp_err_t I2sCodecAudioSink::Configure(i2c_master_bus_handle_t bus, buses::I2cExecutor& executor) {
    if (!ValidConfig(config_) || bus == nullptr || control_.Attached()) {
        return ESP_ERR_INVALID_ARG;
    }
    if (config_.probe_before_attach) {
        const esp_err_t probe_status = CodecI2cControl::Probe(bus, executor, config_.codec_i2c_address);
        if (probe_status != ESP_OK) {
            ESP_LOGW(config_.log_tag, "%s did not acknowledge at I2C 0x%02x: %s", config_.name,
                     config_.codec_i2c_address, esp_err_to_name(probe_status));
            return probe_status;
        }
    }
    if (channel_lock_ == nullptr) {
        channel_lock_ = xSemaphoreCreateMutexStatic(&channel_lock_storage_);
    }
    return control_.Attach(bus, executor, config_.codec_i2c_address, config_.i2c_port, config_.i2c_clock_hz);
}

int I2sCodecAudioSink::AmplifierLevel(bool enabled) const { return enabled != config_.amplifier_active_low ? 1 : 0; }

esp_err_t I2sCodecAudioSink::SetAmplifier(bool enabled) const {
    if (config_.amplifier_setter != nullptr) {
        return config_.amplifier_setter(config_.amplifier_context, enabled);
    }
    if (config_.amplifier_enable == GPIO_NUM_NC) {
        return ESP_OK;
    }
    // Set the latch before esp_codec_dev claims/configures the PA pin, avoiding
    // an audible pulse without registering a second GPIO owner.
    return gpio_set_level(config_.amplifier_enable, AmplifierLevel(enabled));
}

esp_err_t I2sCodecAudioSink::FailInitialization(esp_err_t status) {
    Shutdown();
    return status;
}

esp_err_t I2sCodecAudioSink::InitializeChannels() {
    const bool full_duplex = config_.data_in != GPIO_NUM_NC;
    i2s_chan_config_t channel_config = I2S_CHANNEL_DEFAULT_CONFIG(config_.i2s_port, I2S_ROLE_MASTER);
    channel_config.dma_desc_num = config_.dma_descriptor_count;
    channel_config.dma_frame_num = config_.dma_frame_count;
    channel_config.auto_clear_after_cb = true;
    esp_err_t status = i2s_new_channel(&channel_config, &tx_, full_duplex ? &rx_ : nullptr);
    if (status != ESP_OK) {
        return status;
    }
    i2s_std_config_t standard_config{};
    standard_config.clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(config_.sample_rate);
    standard_config.clk_cfg.mclk_multiple = I2S_MCLK_MULTIPLE_256;
    standard_config.slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(
        I2S_DATA_BIT_WIDTH_16BIT, config_.output_channels == 1U ? I2S_SLOT_MODE_MONO : I2S_SLOT_MODE_STEREO);
    standard_config.gpio_cfg.mclk = config_.master_clock;
    standard_config.gpio_cfg.bclk = config_.bit_clock;
    standard_config.gpio_cfg.ws = config_.word_select;
    standard_config.gpio_cfg.dout = config_.data_out;
    standard_config.gpio_cfg.din = full_duplex ? config_.data_in : I2S_GPIO_UNUSED;
    status = i2s_channel_init_std_mode(tx_, &standard_config);
    if (status != ESP_OK || !full_duplex) {
        return status;
    }
    // Capture is always 16-bit stereo: one slot per selected microphone.
    standard_config.slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO);
    return i2s_channel_init_std_mode(rx_, &standard_config);
}

esp_err_t I2sCodecAudioSink::Initialize() {
    if (!control_.Attached() || channel_lock_ == nullptr || tx_ != nullptr || codec_ != nullptr) {
        return ESP_ERR_INVALID_STATE;
    }
    if (!control_.Open()) {
        return ESP_ERR_INVALID_STATE;
    }
    esp_err_t status = SetAmplifier(false);
    if (status != ESP_OK) {
        return FailInitialization(status);
    }
    converted_frames_ = static_cast<int16_t*>(
        heap_caps_aligned_calloc(16U, kMaximumChunkFrames * config_.output_channels, sizeof(*converted_frames_),
                                 MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (converted_frames_ == nullptr) {
        ESP_LOGE(config_.log_tag, "%s requires a PSRAM audio conversion block", config_.name);
        return FailInitialization(ESP_ERR_NO_MEM);
    }
    {
        ChannelLock lock(channel_lock_);
        status = InitializeChannels();
    }
    if (status != ESP_OK) {
        return FailInitialization(status);
    }

    audio_codec_i2s_cfg_t i2s_config{};
    i2s_config.port = config_.i2s_port;
    i2s_config.tx_handle = tx_;
    data_if_ = audio_codec_new_i2s_data(&i2s_config);
    gpio_if_ = audio_codec_new_gpio();
    if (data_if_ == nullptr || gpio_if_ == nullptr) {
        return FailInitialization(ESP_ERR_NO_MEM);
    }
    codec_if_ = CreateCodec(control_.Interface(), gpio_if_);
    if (codec_if_ == nullptr) {
        return FailInitialization(ESP_FAIL);
    }
    esp_codec_dev_cfg_t device_config{};
    device_config.dev_type = ESP_CODEC_DEV_TYPE_OUT;
    device_config.codec_if = codec_if_;
    device_config.data_if = data_if_;
    codec_ = esp_codec_dev_new(&device_config);
    if (codec_ == nullptr) {
        return FailInitialization(ESP_ERR_NO_MEM);
    }
    esp_codec_dev_sample_info_t sample_config{};
    sample_config.bits_per_sample = 16U;
    sample_config.channel = config_.output_channels;
    sample_config.channel_mask = config_.output_channels == 1U ? 0x01U : 0x03U;
    sample_config.sample_rate = config_.sample_rate;
    sample_config.mclk_multiple = kMclkMultiple;
    // esp_codec_dev 1.x reconfigures by disabling the channel without checking
    // its initial state. Prime it once so that operation remains a clean state
    // transition on IDF's strict I2S driver.
    {
        ChannelLock lock(channel_lock_);
        status = i2s_channel_enable(tx_);
        output_enabled_ = status == ESP_OK;
    }
    if (status != ESP_OK) {
        return FailInitialization(status);
    }
    if (esp_codec_dev_open(codec_, &sample_config) != ESP_CODEC_DEV_OK) {
        return FailInitialization(ESP_FAIL);
    }
    codec_opened_ = true;
    if (esp_codec_dev_set_out_vol(codec_, 100) != ESP_CODEC_DEV_OK ||
        esp_codec_dev_set_out_mute(codec_, true) != ESP_CODEC_DEV_OK) {
        return FailInitialization(ESP_FAIL);
    }
    status = SetAmplifier(false);
    if (status != ESP_OK) {
        return FailInitialization(status);
    }
    {
        ChannelLock lock(channel_lock_);
        if (data_if_->enable(data_if_, ESP_CODEC_DEV_TYPE_OUT, false) != ESP_CODEC_DEV_OK) {
            status = ESP_FAIL;
        } else {
            output_enabled_ = false;
        }
    }
    if (status != ESP_OK) {
        return FailInitialization(status);
    }
    if (rx_ != nullptr) {
        capture_ready_.store(true, std::memory_order_release);
    }
    ESP_LOGI(config_.log_tag, "%s ready at I2C 0x%02x, %lu Hz %s I2S%s", config_.name, config_.codec_i2c_address,
             static_cast<unsigned long>(config_.sample_rate), config_.output_channels == 1U ? "mono" : "stereo",
             rx_ != nullptr ? " (full duplex)" : "");
    return ESP_OK;
}

esp_err_t I2sCodecAudioSink::EnableTransmitLocked() {
    if (output_enabled_) {
        return ESP_OK;
    }
    if (data_if_->enable(data_if_, ESP_CODEC_DEV_TYPE_OUT, true) != ESP_CODEC_DEV_OK) {
        return ESP_FAIL;
    }
    output_enabled_ = true;
    return ESP_OK;
}

esp_err_t I2sCodecAudioSink::Start(int32_t* scratch_frames, uint32_t frame_count) {
    if (codec_ == nullptr || data_if_ == nullptr || scratch_frames == nullptr || frame_count == 0U ||
        frame_count > kMaximumChunkFrames) {
        return ESP_ERR_INVALID_STATE;
    }
    {
        ChannelLock lock(channel_lock_);
        // Capture may already keep transmit DMA running for the shared clocks.
        const esp_err_t enable_status = EnableTransmitLocked();
        if (enable_status != ESP_OK) {
            return enable_status;
        }
        playback_active_ = true;
    }
    std::memset(scratch_frames, 0, static_cast<size_t>(frame_count) * 2U * sizeof(*scratch_frames));
    esp_err_t status = Write(scratch_frames, frame_count);
    if (status == ESP_OK && esp_codec_dev_set_out_mute(codec_, false) != ESP_CODEC_DEV_OK) {
        status = ESP_FAIL;
    }
    if (status == ESP_OK) {
        status = SetAmplifier(true);
    }
    const uint32_t preroll_chunks =
        (config_.amplifier_preroll_ms * config_.sample_rate + frame_count * 1000U - 1U) / (frame_count * 1000U);
    for (uint32_t chunk = 0U; status == ESP_OK && chunk < preroll_chunks; ++chunk) {
        status = Write(scratch_frames, frame_count);
    }
    if (status != ESP_OK) {
        (void)SetAmplifier(false);
        (void)esp_codec_dev_set_out_mute(codec_, true);
        // Leave the data interface in its current state. AudioEngine follows a
        // failed Start() with Shutdown(), and esp_codec_dev_close() owns the
        // single disable transition for an opened codec.
    }
    return status;
}

esp_err_t I2sCodecAudioSink::Write(const int32_t* frames, uint32_t frame_count) {
    if (tx_ == nullptr || converted_frames_ == nullptr || frames == nullptr || frame_count == 0U ||
        frame_count > kMaximumChunkFrames) {
        return ESP_ERR_INVALID_ARG;
    }
    for (uint32_t frame = 0U; frame < frame_count; ++frame) {
        if (config_.output_channels == 1U) {
            converted_frames_[frame] = static_cast<int16_t>(frames[frame * 2U] >> 16U);
        } else {
            converted_frames_[frame * 2U] = static_cast<int16_t>(frames[frame * 2U] >> 16U);
            converted_frames_[frame * 2U + 1U] = static_cast<int16_t>(frames[frame * 2U + 1U] >> 16U);
        }
    }
    const size_t bytes = static_cast<size_t>(frame_count) * config_.output_channels * sizeof(converted_frames_[0]);
    size_t written = 0U;
    const esp_err_t status = i2s_channel_write(tx_, converted_frames_, bytes, &written, pdMS_TO_TICKS(500));
    return status == ESP_OK && written == bytes ? ESP_OK : (status == ESP_OK ? ESP_FAIL : status);
}

esp_err_t I2sCodecAudioSink::Stop() {
    if (codec_ == nullptr || data_if_ == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }
    const esp_err_t amplifier_status = SetAmplifier(false);
    const int mute_status = esp_codec_dev_set_out_mute(codec_, true);
    int disable_status = ESP_CODEC_DEV_OK;
    {
        ChannelLock lock(channel_lock_);
        playback_active_ = false;
        // Transmit DMA keeps the shared clocks alive while capture runs; it
        // sends the zeroed buffers left by auto_clear_after_cb.
        if (!capture_enabled_) {
            disable_status = data_if_->enable(data_if_, ESP_CODEC_DEV_TYPE_OUT, false);
            if (disable_status == ESP_CODEC_DEV_OK) {
                output_enabled_ = false;
            }
        }
    }
    if (amplifier_status != ESP_OK || mute_status != ESP_CODEC_DEV_OK || disable_status != ESP_CODEC_DEV_OK) {
        return ESP_FAIL;
    }
    return ESP_OK;
}

esp_err_t I2sCodecAudioSink::SetCaptureEnabled(bool enabled) {
    if (!CaptureAvailable()) {
        return ESP_ERR_INVALID_STATE;
    }
    ChannelLock lock(channel_lock_);
    if (!lock.held() || rx_ == nullptr || data_if_ == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }
    if (enabled == capture_enabled_) {
        return ESP_OK;
    }
    if (enabled) {
        esp_err_t status = EnableTransmitLocked();
        if (status != ESP_OK) {
            return status;
        }
        status = i2s_channel_enable(rx_);
        if (status != ESP_OK) {
            return status;
        }
        capture_enabled_ = true;
        return ESP_OK;
    }
    esp_err_t status = i2s_channel_disable(rx_);
    capture_enabled_ = false;
    if (!playback_active_ && output_enabled_ &&
        data_if_->enable(data_if_, ESP_CODEC_DEV_TYPE_OUT, false) == ESP_CODEC_DEV_OK) {
        output_enabled_ = false;
    }
    return status;
}

esp_err_t I2sCodecAudioSink::ReadCapture(int16_t* frames, size_t capacity_bytes, size_t& read_bytes,
                                         TickType_t timeout) {
    read_bytes = 0U;
    if (frames == nullptr || capacity_bytes == 0U) {
        return ESP_ERR_INVALID_ARG;
    }
    // A bounded read keeps Shutdown() from waiting on a stalled bus for long.
    ChannelLock lock(channel_lock_, timeout);
    if (!lock.held()) {
        return ESP_ERR_TIMEOUT;
    }
    if (rx_ == nullptr || !capture_enabled_) {
        return ESP_ERR_INVALID_STATE;
    }
    return i2s_channel_read(rx_, frames, capacity_bytes, &read_bytes, timeout);
}

void I2sCodecAudioSink::Shutdown() {
    capture_ready_.store(false, std::memory_order_release);
    if (config_.amplifier_enable != GPIO_NUM_NC || config_.amplifier_setter != nullptr) {
        (void)SetAmplifier(false);
    }
    ChannelLock lock(channel_lock_);
    if (rx_ != nullptr && capture_enabled_) {
        (void)i2s_channel_disable(rx_);
    }
    capture_enabled_ = false;
    playback_active_ = false;
    if (codec_ != nullptr) {
        (void)esp_codec_dev_set_out_mute(codec_, true);
        if (codec_opened_) {
            // esp_codec_dev_close() owns the data-interface disable for an
            // opened codec. Callers that tear down a power-gated sink must not
            // call Stop() first, otherwise IDF sees the same channel disabled
            // twice.
            (void)esp_codec_dev_close(codec_);
            codec_opened_ = false;
            output_enabled_ = false;
        } else if (output_enabled_ && data_if_ != nullptr &&
                   data_if_->enable(data_if_, ESP_CODEC_DEV_TYPE_OUT, false) == ESP_CODEC_DEV_OK) {
            output_enabled_ = false;
        }
        esp_codec_dev_delete(codec_);
        codec_ = nullptr;
    }
    if (codec_if_ != nullptr) {
        (void)audio_codec_delete_codec_if(codec_if_);
        codec_if_ = nullptr;
    }
    if (data_if_ != nullptr) {
        (void)audio_codec_delete_data_if(data_if_);
        data_if_ = nullptr;
    }
    if (gpio_if_ != nullptr) {
        (void)audio_codec_delete_gpio_if(gpio_if_);
        gpio_if_ = nullptr;
    }
    if (rx_ != nullptr) {
        (void)i2s_del_channel(rx_);
        rx_ = nullptr;
    }
    if (tx_ != nullptr) {
        if (output_enabled_) {
            (void)i2s_channel_disable(tx_);
            output_enabled_ = false;
        }
        (void)i2s_del_channel(tx_);
        tx_ = nullptr;
    }
    if (converted_frames_ != nullptr) {
        heap_caps_free(converted_frames_);
        converted_frames_ = nullptr;
    }
    // Keep the board-lifetime I2C attachment/executor binding. Mosaico powers
    // the codec down while idle and must be able to Initialize() this sink
    // again without re-running Board::Initialize().
    control_.Close();
}

}  // namespace micropixel::platform::audio
