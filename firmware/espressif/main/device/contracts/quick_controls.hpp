#ifndef MICROPIXEL_DEVICE_QUICK_CONTROLS_HPP
#define MICROPIXEL_DEVICE_QUICK_CONTROLS_HPP

#include <atomic>

namespace micropixel::device {

struct QuickControlsSnapshot final {
    bool bluetooth_available{};
    bool bluetooth_enabled{};
    bool bluetooth_connected{};
    bool auto_rotate_available{};
    bool auto_rotate_enabled{};
};

// Optional board switches shown on the quick-settings sheet. The Host owns the
// saved preference and applies it at boot; the board only carries it out. Both
// setters are called from the Host task and may block briefly.
class QuickControls {
   public:
    virtual ~QuickControls() = default;
    QuickControls(const QuickControls&) = delete;
    QuickControls& operator=(const QuickControls&) = delete;

    [[nodiscard]] virtual QuickControlsSnapshot Snapshot() const = 0;
    [[nodiscard]] virtual bool SetBluetoothEnabled(bool enabled) = 0;
    [[nodiscard]] virtual bool SetAutoRotateEnabled(bool enabled) = 0;

   protected:
    QuickControls() = default;
};

namespace detail {
inline std::atomic<QuickControls*>& QuickControlsSlot() {
    static std::atomic<QuickControls*> slot{};
    return slot;
}
}  // namespace detail

// A board registers its controls once during composition, before the Host runs.
inline void RegisterQuickControls(QuickControls& controls) {
    detail::QuickControlsSlot().store(&controls, std::memory_order_release);
}

// Null on boards without any optional switch.
[[nodiscard]] inline QuickControls* RegisteredQuickControls() {
    return detail::QuickControlsSlot().load(std::memory_order_acquire);
}

}  // namespace micropixel::device

#endif
