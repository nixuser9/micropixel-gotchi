// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <cstdint>

namespace micropixel::platform::audio {

// Tells speech from background noise using frame loudness alone, so it is cheap
// enough to run on every 10 ms capture chunk, all the time. It follows the room's
// noise floor (falling quickly, rising slowly) and reports speech when frames
// stay well above it, then reports its end after a short hangover. It does not
// recognise words: a wake word engine sits on top of the start event.
class SpeechDetector final {
   public:
    struct Config final {
        // Loudness above the noise floor that counts as speech.
        float onset_margin_db{12.0F};
        // Loudness above the floor that still keeps speech going once started.
        float sustain_margin_db{6.0F};
        // Loud frames in a row before speech is reported (150 ms at 10 ms frames).
        uint32_t onset_frames{15U};
        // Quiet frames in a row before speech is reported over (600 ms).
        uint32_t hangover_frames{60U};
        // A longer run is closed and a new one starts, so a fan or TV cannot hold it open.
        uint32_t max_frames{3000U};
        float floor_min_dbfs{-80.0F};
        float floor_max_dbfs{-30.0F};
        float floor_initial_dbfs{-55.0F};
        // Share of the gap closed per frame when the room gets quieter, and louder.
        float floor_fall_rate{0.05F};
        float floor_rise_rate{0.002F};
        // The same while speech is going on, so a steady noise that starts loud
        // fades into the floor instead of holding speech open until max_frames.
        float floor_rise_speaking_rate{0.0004F};
    };

    enum class Event : uint8_t { kNone, kSpeechStart, kSpeechEnd };

    SpeechDetector() = default;
    explicit SpeechDetector(const Config& config) : config_(config), floor_dbfs_(config.floor_initial_dbfs) {}

    // Feeds one frame's loudness (RMS, dBFS) and returns what changed.
    Event Update(float rms_dbfs);

    [[nodiscard]] bool Speaking() const { return speaking_; }
    [[nodiscard]] float NoiseFloorDbfs() const { return floor_dbfs_; }
    // Length of the speech that just ended, valid after kSpeechEnd; in frames.
    [[nodiscard]] uint32_t LastSpeechFrames() const { return last_speech_frames_; }

   private:
    Config config_{};
    float floor_dbfs_{config_.floor_initial_dbfs};
    bool speaking_{};
    uint32_t loud_run_{};
    uint32_t quiet_run_{};
    uint32_t speech_frames_{};
    uint32_t last_speech_frames_{};
};

inline SpeechDetector::Event SpeechDetector::Update(float rms_dbfs) {
    const float margin = rms_dbfs - floor_dbfs_;
    if (!speaking_) {
        // Learn the room only while nobody is talking.
        const float rate = rms_dbfs < floor_dbfs_ ? config_.floor_fall_rate : config_.floor_rise_rate;
        floor_dbfs_ += (rms_dbfs - floor_dbfs_) * rate;
        if (floor_dbfs_ < config_.floor_min_dbfs) {
            floor_dbfs_ = config_.floor_min_dbfs;
        } else if (floor_dbfs_ > config_.floor_max_dbfs) {
            floor_dbfs_ = config_.floor_max_dbfs;
        }
        loud_run_ = margin >= config_.onset_margin_db ? loud_run_ + 1U : 0U;
        if (loud_run_ < config_.onset_frames) {
            return Event::kNone;
        }
        speaking_ = true;
        loud_run_ = 0U;
        quiet_run_ = 0U;
        speech_frames_ = config_.onset_frames;
        return Event::kSpeechStart;
    }
    ++speech_frames_;
    if (margin > 0.0F) {
        floor_dbfs_ += margin * config_.floor_rise_speaking_rate;
        if (floor_dbfs_ > config_.floor_max_dbfs) {
            floor_dbfs_ = config_.floor_max_dbfs;
        }
    }
    quiet_run_ = margin >= config_.sustain_margin_db ? 0U : quiet_run_ + 1U;
    if (quiet_run_ < config_.hangover_frames && speech_frames_ < config_.max_frames) {
        return Event::kNone;
    }
    speaking_ = false;
    quiet_run_ = 0U;
    last_speech_frames_ = speech_frames_;
    speech_frames_ = 0U;
    return Event::kSpeechEnd;
}

}  // namespace micropixel::platform::audio
