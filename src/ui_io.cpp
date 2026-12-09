#include "ui_io.h"

#include <Arduino.h>
#include <FastLED.h>

#include "config.h"

namespace ui_io {

static CRGB s_led[1];
static uint32_t s_rgb = 0xFFFFFFFF;

// switch state machine
static bool s_raw = false, s_stable = false;
static uint32_t s_raw_ms = 0, s_down_ms = 0, s_up_ms = 0;
static uint8_t s_clicks = 0;
static bool s_long_done = false;

void begin() {
    pinMode(PIN_SW, INPUT_PULLUP);
    FastLED.addLeds<WS2812, PIN_LED, GRB>(s_led, 1);
    FastLED.setBrightness(LED_BRIGHTNESS);
    setLed(0);
}

void setLed(uint32_t rgb) {
    if (rgb == s_rgb) return;
    s_rgb = rgb;
    s_led[0] = CRGB((rgb >> 16) & 0xFF, (rgb >> 8) & 0xFF, rgb & 0xFF);
    FastLED.show();
}

SwEvent pollSwitch() {
    uint32_t now = millis();
    bool raw = digitalRead(PIN_SW) == LOW;
    if (raw != s_raw) {
        s_raw = raw;
        s_raw_ms = now;
    }
    if (s_raw != s_stable && now - s_raw_ms >= SW_DEBOUNCE_MS) {
        s_stable = s_raw;
        if (s_stable) {  // pressed
            s_down_ms = now;
            s_long_done = false;
        } else {         // released
            if (!s_long_done) {
                s_clicks++;
                s_up_ms = now;
                if (s_clicks >= 2) {
                    s_clicks = 0;
                    return SwEvent::DoubleClick;
                }
            }
        }
    }
    if (s_stable && !s_long_done && now - s_down_ms >= SW_LONG_MS) {
        s_long_done = true;
        s_clicks = 0;
        return SwEvent::LongPress;
    }
    if (!s_stable && s_clicks == 1 && now - s_up_ms > SW_DOUBLE_MS) {
        s_clicks = 0;
        return SwEvent::Click;
    }
    return SwEvent::None;
}

}  // namespace ui_io
