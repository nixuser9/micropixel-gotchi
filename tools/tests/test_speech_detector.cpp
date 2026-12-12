#include <cstdint>
#include <cstdlib>
#include <iostream>

#include "platform/audio/speech_detector.hpp"

namespace {

using micropixel::platform::audio::SpeechDetector;
using Event = SpeechDetector::Event;

void Check(bool condition, const char* message) {
    if (!condition) {
        std::cerr << "FAIL: " << message << '\n';
        std::exit(1);
    }
}

// Feeds `frames` identical frames and returns the number of start and end events.
struct Counts final {
    int starts{};
    int ends{};
};

Counts Feed(SpeechDetector& detector, float dbfs, uint32_t frames) {
    Counts counts;
    for (uint32_t frame = 0U; frame < frames; ++frame) {
        const Event event = detector.Update(dbfs);
        counts.starts += event == Event::kSpeechStart ? 1 : 0;
        counts.ends += event == Event::kSpeechEnd ? 1 : 0;
    }
    return counts;
}

void QuietRoomNeverReportsSpeech() {
    SpeechDetector detector;
    const Counts counts = Feed(detector, -50.0F, 6000U);
    Check(counts.starts == 0 && counts.ends == 0, "a steady quiet room is not speech");
    Check(!detector.Speaking(), "quiet room is not speaking");
}

void SpeechStartsAfterOnsetAndEndsAfterHangover() {
    SpeechDetector detector;
    (void)Feed(detector, -50.0F, 500U);
    Counts counts = Feed(detector, -20.0F, 14U);
    Check(counts.starts == 0, "a burst shorter than the onset is not speech");
    counts = Feed(detector, -20.0F, 1U);
    Check(counts.starts == 1 && detector.Speaking(), "the 15th loud frame starts speech");
    counts = Feed(detector, -20.0F, 100U);
    Check(counts.starts == 0 && counts.ends == 0, "loud frames keep speech going");
    counts = Feed(detector, -50.0F, 59U);
    Check(counts.ends == 0 && detector.Speaking(), "a short pause does not end speech");
    counts = Feed(detector, -50.0F, 1U);
    Check(counts.ends == 1 && !detector.Speaking(), "the 60th quiet frame ends speech");
    Check(detector.LastSpeechFrames() >= 115U, "the ended speech reports its length");
}

void ShortClickIsIgnored() {
    SpeechDetector detector;
    (void)Feed(detector, -50.0F, 500U);
    for (int click = 0; click < 20; ++click) {
        const Counts counts = Feed(detector, -15.0F, 5U);
        Check(counts.starts == 0, "a 50 ms click is not speech");
        (void)Feed(detector, -50.0F, 20U);
    }
}

void PauseResetsOnsetCount() {
    SpeechDetector detector;
    (void)Feed(detector, -50.0F, 500U);
    Counts counts = Feed(detector, -20.0F, 10U);
    (void)Feed(detector, -50.0F, 1U);
    counts = Feed(detector, -20.0F, 10U);
    Check(counts.starts == 0, "loud frames split by a quiet one do not add up");
}

void NoiseFloorFollowsTheRoom() {
    SpeechDetector detector;
    (void)Feed(detector, -60.0F, 1000U);
    Check(detector.NoiseFloorDbfs() < -58.0F, "floor falls to a quiet room");
    // A room that stays louder is first heard as speech, then becomes the floor.
    Counts counts = Feed(detector, -40.0F, 20U);
    Check(counts.starts == 1, "a sudden loud room is reported once");
    counts = Feed(detector, -40.0F, 3000U);
    Check(counts.ends == 1, "the over-long run ends");
    (void)Feed(detector, -40.0F, 6000U);
    Check(!detector.Speaking(), "a steady loud room stops counting as speech");
    Check(detector.NoiseFloorDbfs() > -45.0F, "floor rises to the new room");
}

void FloorIsClamped() {
    SpeechDetector detector;
    (void)Feed(detector, -96.0F, 5000U);
    Check(detector.NoiseFloorDbfs() >= -80.0F, "floor does not fall below its minimum");
    SpeechDetector loud;
    (void)Feed(loud, -5.0F, 30U);
    (void)Feed(loud, -5.0F, 20000U);
    Check(loud.NoiseFloorDbfs() <= -30.0F, "floor does not rise above its maximum");
}

}  // namespace

int main() {
    QuietRoomNeverReportsSpeech();
    SpeechStartsAfterOnsetAndEndsAfterHangover();
    ShortClickIsIgnored();
    PauseResetsOnsetCount();
    NoiseFloorFollowsTheRoom();
    FloorIsClamped();
    std::cout << "speech detector tests passed\n";
    return 0;
}
