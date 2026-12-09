#pragma once
// USB Audio microphone (NUM_CH, isochronous IN, asynchronous), composite device CDC (Serial) + UAC.
// Implemented as a TinyUSB "application class driver" on top of the Arduino-ESP32 USB stack
// (USB_INTERFACE_CUSTOM).
//
//   src/p4/usb_audio.cpp : Stamp-P4, UAC2, high speed (USB2 OTG HS). 8ch up to 48 kHz / 32bit.

#include <stdint.h>

namespace usb_audio {

bool available();           // compiled in (USB_AUDIO_AVAILABLE)
bool streaming();           // host selected the streaming alternate setting (recording app is open)
void setActive(bool on);    // true: send ring data, false: send silence (ring is not touched)
bool active();

uint32_t underruns();       // packets with not enough data
uint32_t packets();         // packets sent

}  // namespace usb_audio
