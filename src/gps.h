#pragma once
// GPS (M5Stack GPS Unit v1.1, NMEA over UART on PIN_GPS_RX). The sentences are read all the time
// (poll() from loop); RMC gives the UTC time / date and the position, GGA the altitude / satellites.

#include <Print.h>
#include <stdint.h>
#include <time.h>

namespace gps {

struct Fix {
    bool valid = false;         // last RMC status 'A' (position fix)
    time_t utc = 0;             // date + time of the last valid RMC (UTC)
    uint16_t utc_ms = 0;        // fraction of the RMC time
    uint32_t rx_ms = 0;         // millis() when that RMC was received
    double lat = 0, lon = 0;    // degrees (+N / +E)
    float alt = 0;              // m above mean sea level (GGA)
    float hdop = 0;
    uint8_t sats = 0;           // satellites used (GGA)
    uint8_t quality = 0;        // GGA fix quality (0 = none)
};

void begin();                   // GPS powered off (low power) until setPower(true)
void poll();                    // read the UART, parse complete sentences
// Low power between measurements (PIN_GPS_PWR / GPS_STANDBY_CMD in config.h).
// off: standby_sec = time until the receiver should wake by itself (standby command only)
void setPower(bool on, uint32_t standby_sec = 0);
bool powered();                 // false: off / standby (latest().valid is false then)
bool lowPowerAvailable();       // a power switch or the standby command is configured
void keepOff();                 // USE_GPS 0: switch the GPS off (if PIN_GPS_PWR is fitted)
const Fix& latest();
uint32_t validCount();          // valid RMC sentences since begin()
uint32_t sentences();           // sentences with a correct checksum since begin()
uint32_t baud();
void setEcho(Print* out);       // copy the raw NMEA to out (nullptr: off)

// days since 1970-01-01 (proleptic Gregorian) -> UTC time_t
time_t makeUtc(int year, int mon, int day, int h, int m, int s);

}  // namespace gps
