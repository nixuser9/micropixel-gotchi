#pragma once

#include "esp_err.h"

namespace micropixel::platform::cheeko_gotchi {

// Bring-up diagnostic that finds the power-key and battery-sense wiring. It
// only reads: spare GPIOs become floating inputs (their reset state) and two
// spare ADC1 pins are sampled. Level changes and per-window ADC ranges are
// logged under the "gotchi_probe" tag. Built only with
// CONFIG_MICROPIXEL_GOTCHI_PIN_PROBE.
[[nodiscard]] esp_err_t StartPinProbe();

}  // namespace micropixel::platform::cheeko_gotchi
