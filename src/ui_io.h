#pragma once
// Switch (PIN_SW, to GND) and WS2812 status LED (PIN_LED, FastLED)

#include <stdint.h>

namespace ui_io {

enum class SwEvent : uint8_t { None, Click, DoubleClick, LongPress };

void begin();
SwEvent pollSwitch();           // call often (every loop)
void setLed(uint32_t rgb);      // 0xRRGGBB, written only when it changes

}  // namespace ui_io
