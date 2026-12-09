#pragma once
// Wi-Fi access point (Stamp-AddOn C6, ESP-Hosted over SDIO) + web page for a phone:
// status (time, recording, GPS, IMU), schedule setting, GPS/IMU measurement now, Wi-Fi off.
// The SD card must be unmounted before start() (the SDIO link uses the one SDMMC host).

#include <Arduino.h>
#include <time.h>

namespace web_ui {

struct Callbacks {
    void (*statusJson)(String& out);    // GET /api/status
    void (*measure)();                  // POST /api/measure: GPS + IMU now
    bool (*setTime)(time_t utc);        // POST /api/time?t=<unix s>: phone clock (when there is no GPS time)
    void (*scheduleSaved)();            // POST /api/schedule saved a new table
    void (*exitRequest)();              // POST /api/exit: Wi-Fi off
};

bool start(const Callbacks& cb);        // Wi-Fi on, access point, web server
void stop();                            // web server + Wi-Fi off
void poll();                            // handle requests (from loop)
bool active();
uint32_t lastRequestMs();               // millis() of the last page / API request
const char* ssid();

}  // namespace web_ui
