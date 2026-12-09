#include "gps.h"

#include <Arduino.h>
#include <stdlib.h>
#include <string.h>

#include "config.h"
#include "log.h"

namespace gps {

static HardwareSerial& s_uart = Serial2;
static Fix s_fix;
static uint32_t s_valid = 0, s_sentences = 0;
static uint32_t s_baud = GPS_BAUD;
static uint32_t s_baud_since = 0;   // millis() of the last baud change
static Print* s_echo = nullptr;
static char s_line[100];
static int s_len = 0;

time_t makeUtc(int y, int mon, int d, int h, int m, int s) {
    // days from civil (H. Hinnant)
    y -= mon <= 2;
    const int era = (y >= 0 ? y : y - 399) / 400;
    const unsigned yoe = (unsigned)(y - era * 400);
    const unsigned doy = (153 * (mon + (mon > 2 ? -3 : 9)) + 2) / 5 + d - 1;
    const unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    const long days = (long)era * 146097 + (long)doe - 719468;
    return (time_t)days * 86400 + h * 3600 + m * 60 + s;
}

#if GPS_STANDBY_CMD
static_assert(PIN_GPS_TX >= 0, "GPS_STANDBY_CMD needs PIN_GPS_TX (P4 -> GPS RXD)");
#endif
static constexpr bool kLowPower = PIN_GPS_PWR >= 0 || GPS_STANDBY_CMD;
static bool s_on = true;
static bool s_uart_open = false;

static void openUart() {
    s_uart.end();
    s_uart.setRxBufferSize(2048);
    s_uart.begin(s_baud, SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);
    s_uart_open = true;
    s_baud_since = millis();
}

// one CASIC / NMEA command: "$<body>*CS\r\n"
[[maybe_unused]] static void sendCmd(const char* body) {
    if (PIN_GPS_TX < 0 || !s_uart_open) return;
    uint8_t cs = 0;
    for (const char* p = body; *p; p++) cs ^= (uint8_t)*p;
    char s[48];
    snprintf(s, sizeof(s), "$%s*%02X\r\n", body, cs);
    s_uart.print(s);
    s_uart.flush();
}

bool lowPowerAvailable() { return kLowPower; }
bool powered() { return s_on; }

void setPower(bool on, uint32_t standby_sec) {
    if (!kLowPower || on == s_on) return;
    s_on = on;
    s_len = 0;
    if (on) {
#if PIN_GPS_PWR >= 0
        digitalWrite(PIN_GPS_PWR, GPS_PWR_ON_LEVEL);
#endif
        openUart();
#if GPS_STANDBY_CMD
        sendCmd("PCAS10,0");  // hot start: wakes the receiver if it is still in standby
#endif
        logf("GPS: power on");
    } else {
        s_fix.valid = false;
#if GPS_STANDBY_CMD
        if (standby_sec) {
            char b[24];
            snprintf(b, sizeof(b), "PCAS12,%lu", (unsigned long)standby_sec);
            sendCmd(b);
        }
#else
        (void)standby_sec;
#endif
#if PIN_GPS_PWR >= 0
        // no current into the unpowered GPS through its UART pins
        s_uart.end();
        s_uart_open = false;
        pinMode(PIN_GPS_RX, INPUT);
        if (PIN_GPS_TX >= 0) pinMode(PIN_GPS_TX, INPUT);
        digitalWrite(PIN_GPS_PWR, !GPS_PWR_ON_LEVEL);
        logf("GPS: power off");
#else
        if (standby_sec) logf("GPS: standby %lu s", (unsigned long)standby_sec);
#endif
    }
}

void begin() {
#if PIN_GPS_PWR >= 0
    pinMode(PIN_GPS_PWR, OUTPUT);
    digitalWrite(PIN_GPS_PWR, GPS_PWR_ON_LEVEL);
#endif
    openUart();
    logf("GPS: UART RX=G%d TX=G%d %lu baud, low power: %s", PIN_GPS_RX, PIN_GPS_TX, (unsigned long)s_baud,
         PIN_GPS_PWR >= 0 ? "power switch" : GPS_STANDBY_CMD ? "standby command" : "none (always on)");
    setPower(false, 0);  // the first measurement turns it on
}

// USE_GPS 0 with a power switch fitted: keep the GPS off
void keepOff() {
#if PIN_GPS_PWR >= 0
    pinMode(PIN_GPS_PWR, OUTPUT);
    digitalWrite(PIN_GPS_PWR, !GPS_PWR_ON_LEVEL);
#endif
}

const Fix& latest() { return s_fix; }
uint32_t validCount() { return s_valid; }
uint32_t sentences() { return s_sentences; }
uint32_t baud() { return s_baud; }
void setEcho(Print* out) { s_echo = out; }

// split a sentence (without '$' and '*hh') into comma separated fields, in place
static int splitFields(char* s, char** f, int max) {
    int n = 0;
    f[n++] = s;
    for (char* p = s; *p && n < max; p++) {
        if (*p == ',') {
            *p = 0;
            f[n++] = p + 1;
        }
    }
    return n;
}

// ddmm.mmmm + hemisphere -> degrees
static double toDeg(const char* v, const char* hemi) {
    if (!*v) return 0;
    double x = atof(v);
    int deg = (int)(x / 100);
    double d = deg + (x - deg * 100) / 60.0;
    return (*hemi == 'S' || *hemi == 'W') ? -d : d;
}

static int two(const char* p) { return (p[0] - '0') * 10 + (p[1] - '0'); }

static void parseRmc(char** f, int n) {
    // 1 time hhmmss.sss, 2 status, 3 lat, 4 N/S, 5 lon, 6 E/W, 7 speed, 8 course, 9 date ddmmyy
    if (n < 10) return;
    if (f[2][0] != 'A') {
        s_fix.valid = false;
        return;
    }
    if (strlen(f[1]) < 6 || strlen(f[9]) < 6) return;
    int hh = two(f[1]), mm = two(f[1] + 2), ss = two(f[1] + 4);
    const char* dot = strchr(f[1], '.');
    uint16_t ms = dot ? (uint16_t)(atof(dot) * 1000 + 0.5) : 0;
    int day = two(f[9]), mon = two(f[9] + 2), yr = 2000 + two(f[9] + 4);
    s_fix.utc = makeUtc(yr, mon, day, hh, mm, ss);
    s_fix.utc_ms = ms;
    s_fix.rx_ms = millis();
    s_fix.lat = toDeg(f[3], f[4]);
    s_fix.lon = toDeg(f[5], f[6]);
    s_fix.valid = true;
    s_valid++;
}

static void parseGga(char** f, int n) {
    // 6 quality, 7 satellites, 8 HDOP, 9 altitude
    if (n < 10) return;
    s_fix.quality = (uint8_t)atoi(f[6]);
    s_fix.sats = (uint8_t)atoi(f[7]);
    s_fix.hdop = (float)atof(f[8]);
    if (s_fix.quality) s_fix.alt = (float)atof(f[9]);
}

static int hexVal(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

static void handleLine() {
    s_line[s_len] = 0;
    if (s_echo) s_echo->println(s_line);
    if (s_line[0] != '$') return;
    char* star = strrchr(s_line, '*');
    if (!star || star[1] == 0 || star[2] == 0) return;
    uint8_t cs = 0;
    for (char* p = s_line + 1; p < star; p++) cs ^= (uint8_t)*p;
    int h = hexVal(star[1]), l = hexVal(star[2]);
    if (h < 0 || l < 0 || cs != (uint8_t)(h * 16 + l)) return;
    *star = 0;
    s_sentences++;
    char* f[20];
    int n = splitFields(s_line + 1, f, 20);
    const char* type = f[0];
    if (strlen(type) < 5) return;
    type += strlen(type) - 3;  // any talker: GP / GN / BD / GL ...
    if (!strcmp(type, "RMC")) parseRmc(f, n);
    else if (!strcmp(type, "GGA")) parseGga(f, n);
}

void poll() {
    if (!s_uart_open) return;
    int budget = 512;
    while (budget-- > 0 && s_uart.available()) {
        int c = s_uart.read();
        if (c < 0) break;
        if (c == '\r') continue;
        if (c == '\n') {
            if (s_len) handleLine();
            s_len = 0;
        } else if (c == '$') {  // start of a sentence: drop a partial one
            s_len = 0;
            s_line[s_len++] = (char)c;
        } else if (s_len < (int)sizeof(s_line) - 1) {
            s_line[s_len++] = (char)c;
        } else {
            s_len = 0;  // too long: not NMEA
        }
    }
    // nothing valid at this rate within 3 s: try the other one (v1.1 115200 <-> v1.0 9600)
    if (s_on && s_sentences == 0 && millis() - s_baud_since > 3000) {
        s_baud = s_baud == 115200 ? 9600 : 115200;
        openUart();
    }
}

}  // namespace gps
