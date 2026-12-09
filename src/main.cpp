// MA8 : ES7210 x 2, 8ch simultaneous sampling recorder
//   CH1..4 : ES7210 A (I2S0 master)   CH5..8 : ES7210 B (I2S1 slave)
//   SINGLE_ES7210 : ES7210 A only, 4ch (test build)
//   Board  : M5Stack Stamp-P4 (ESP32-P4)
//   Output : SD (WAV) / USB serial (binary) / USB Audio (UAC2 HS) / debug UART
//   Extras : GPS (time + position), IMU (level), scheduled SD recording set from a phone over Wi-Fi,
//            switch (long press: Wi-Fi), WS2812 status LED

#include <Arduino.h>
#include <SD_MMC.h>
#include <esp_system.h>
#include <sys/time.h>
#include <time.h>

#include "capture.h"
#include "config.h"
#include "gps.h"
#include "imu.h"
#include "log.h"
#include "schedule.h"
#include "serial_stream.h"
#include "ui_io.h"
#include "usb_audio.h"
#include "wav_writer.h"
#include "web_ui.h"

static fs::FS& g_fs = SD_MMC;
// On-board USB-C = USB Serial/JTAG (Arduino defines HWCDCSerial only with ARDUINO_USB_MODE=1)
static HWCDC JtagSerial;

#if ARDUINO_USB_MODE != 0
#error "Build with -DARDUINO_USB_MODE=0 (TinyUSB). See platformio.ini"
#endif

// ============================================================================ state
static uint8_t g_mode = DEFAULT_OUT_MODE;
static bool g_running = false;           // SD recording / serial streaming / debug UART
static uint32_t g_start_ms = 0;
static char g_msg[64] = "";

static const char* modeName(uint8_t m) {
    switch (m) {
        case OUT_MODE_SD: return "SD";
        case OUT_MODE_SERIAL: return "SERIAL";
        case OUT_MODE_USB_AUDIO: return "USB AUDIO";
        case OUT_MODE_DEBUG_UART: return "UART DBG";
    }
    return "?";
}

// Logs go to the USB CDC (HS), except while binary data is streamed on it,
// and to the on-board USB-C (USB Serial/JTAG), which works without the HS connector.
void logf(const char* fmt, ...) {
    char buf[160];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (!(g_mode == OUT_MODE_SERIAL && g_running)) Serial.println(buf);
    JtagSerial.println(buf);
}

static void setMsg(const char* s) {
    strncpy(g_msg, s, sizeof(g_msg) - 1);
    g_msg[sizeof(g_msg) - 1] = 0;
    logf("%s", s);
}

static uint32_t g_err_led_until = 0;  // LED error blink (SD failure) until this millis()
static void errorBlink() { g_err_led_until = millis() + 3000; }

// ============================================================================ clock
// The system clock runs in UTC and is set from GPS (or, without GPS time, from the phone).
// Local time (TIME_ZONE) is used for the file names and the schedule.
enum : uint8_t { TS_NONE, TS_KEPT, TS_PHONE, TS_GPS };
static uint8_t g_tsrc = TS_NONE;
static time_t g_gps_sync = 0;  // last time set from GPS

static const char* timeSrcName() {
    switch (g_tsrc) {
        case TS_KEPT: return "RTC (kept over reset)";
        case TS_PHONE: return "phone";
        case TS_GPS: return "GPS";
    }
    return "not set";
}

static bool timeValid() { return time(nullptr) > 1704067200; }  // after 2024-01-01

static void fmtLocal(time_t t, char* buf, size_t len, const char* fmt = "%Y-%m-%d %H:%M:%S") {
    struct tm lt;
    localtime_r(&t, &lt);
    strftime(buf, len, fmt, &lt);
}

// ============================================================================ SD (WAV)
static bool g_sd_ok = false;
static WavWriter g_wav;
static uint32_t g_session = 0;
static uint32_t g_part = 0;
static uint64_t g_file_frames = 0;
static uint32_t g_last_flush = 0;
static char g_path[40] = "";
static time_t g_rec_t0 = 0;  // clock at the recording start (0: clock not set)

static bool sdMount() {
    if (g_sd_ok) return true;
    if (web_ui::active()) return false;  // the SDMMC host is used by the Wi-Fi add-on
    // SDMMC slot 1 through the GPIO matrix, 4bit, card powered from 3.3V (no on-chip LDO)
    SD_MMC.setPins(PIN_SD_CLK, PIN_SD_CMD, PIN_SD_D0, PIN_SD_D1, PIN_SD_D2, PIN_SD_D3);
    g_sd_ok = SD_MMC.begin("/sdcard", false, false, SD_MMC_KHZ);
    if (g_sd_ok && !g_fs.exists(SD_DIR)) g_fs.mkdir(SD_DIR);
    return g_sd_ok;
}

static void sdUnmount() {
    if (!g_sd_ok) return;
    SD_MMC.end();
    g_sd_ok = false;
}

// ---- GPS / IMU results (kept for the WAV comment, the sensor log and the web page)
static gps::Fix g_fix;           // fix of the last successful GPS measurement
static bool g_fix_ok = false;
static imu::Result g_imu;        // last IMU measurement

// WAV INFO comment: settings, clock source, last GPS fix, last IMU level
static void buildComment(char* s, size_t len) {
    int k = snprintf(s, len, "MA8 %dHz %dbit %dch gain %.1fdB; clock %s", SAMPLE_RATE_HZ, SAMPLE_BITS, NUM_CH,
                     capture::gain(), timeSrcName());
    if (g_fix_ok && k < (int)len)
        k += snprintf(s + k, len - k, "; GPS %.6f,%.6f alt %.1fm sats %u hdop %.1f", g_fix.lat, g_fix.lon,
                      g_fix.alt, g_fix.sats, g_fix.hdop);
    if (g_imu.ok && k < (int)len)
        snprintf(s + k, len - k, "; IMU pitch %.2f roll %.2f tilt %.2f deg", g_imu.pitch, g_imu.roll, g_imu.tilt);
}

static uint32_t nextSession() {
    uint32_t mx = 0;
    File dir = g_fs.open(SD_DIR);
    if (!dir) return 1;
    for (File f = dir.openNextFile(); f; f = dir.openNextFile()) {
        const char* n = f.name();
        const char* b = strrchr(n, '/');
        b = b ? b + 1 : n;
        if (b[0] == 'R' && isdigit((unsigned char)b[1])) {
            uint32_t s = strtoul(b + 1, nullptr, 10);
            if (s > mx) mx = s;
        }
        f.close();
    }
    dir.close();
    return mx + 1;
}

// File name = local start time of the file: /MA8/YYYYMMDD_hhmmss.WAV
// (the start of part n is t0 + n x FILE_SPLIT_SEC, counted in samples, so a clock step from a GPS sync
//  while recording does not move it). Without a clock: /MA8/Rssss_pp.WAV (session, part).
// The WAV also carries LIST/INFO: ICRD = start time with the UTC offset, ICMT = settings / GPS / IMU.
static bool openPart() {
    char icrd[32] = "", icmt[190];
    if (g_rec_t0) {
        time_t t = g_rec_t0 + (time_t)g_part * FILE_SPLIT_SEC;
        char base[24];
        fmtLocal(t, base, sizeof(base), "%Y%m%d_%H%M%S");
        snprintf(g_path, sizeof(g_path), SD_DIR "/%s.WAV", base);
        for (int k = 1; k < 100 && g_fs.exists(g_path); k++)
            snprintf(g_path, sizeof(g_path), SD_DIR "/%s_%d.WAV", base, k);
        fmtLocal(t, icrd, sizeof(icrd), "%Y-%m-%dT%H:%M:%S%z");
    } else {
        snprintf(g_path, sizeof(g_path), SD_DIR "/R%04lu_%02lu.WAV", (unsigned long)g_session,
                 (unsigned long)g_part);
    }
    buildComment(icmt, sizeof(icmt));
    g_file_frames = 0;
    g_last_flush = millis();
    return g_wav.open(g_fs, g_path, SAMPLE_RATE_HZ, NUM_CH, SAMPLE_BITS, icrd, icmt);
}

static bool sdStart() {
    if (!sdMount()) {
        setMsg("SD mount failed");
        return false;
    }
    g_rec_t0 = timeValid() ? time(nullptr) : 0;
    g_session = g_rec_t0 ? 0 : nextSession();
    g_part = 0;
    if (!openPart()) {
        setMsg("WAV open failed");
        return false;
    }
    capture::ring().discard();
    capture::resetCounters();
    capture::setSink(true);
    setMsg(g_path);
    logf("SD rec: start -> %s (%d Hz, %d bit, %d ch WAV)", g_path, SAMPLE_RATE_HZ, SAMPLE_BITS, NUM_CH);
    return true;
}

// write up to max_chunks chunks; flush_all: write everything that is left
static void sdService(bool flush_all) {
    FrameRing& r = capture::ring();
    const uint64_t split = (uint64_t)FILE_SPLIT_SEC * SAMPLE_RATE_HZ;
    int chunks = flush_all ? 100000 : 4;
    while (chunks-- > 0) {
        size_t avail = r.available();
        if (avail == 0) break;
        if (!flush_all && avail < SD_WRITE_FRAMES) break;
        const uint8_t* p;
        size_t n = r.peek(&p);
        if (n > SD_WRITE_FRAMES) n = SD_WRITE_FRAMES;
        if (split && g_file_frames + n > split) n = (size_t)(split - g_file_frames);
        size_t w = g_wav.write(p, n * FRAME_BYTES);
        if (w != n * FRAME_BYTES) setMsg("SD write error");
        r.consume(n);
        g_file_frames += n;
        if (split && g_file_frames >= split) {
            g_wav.close();
            g_part++;
            if (!openPart()) setMsg("WAV open failed");
            else logf("SD rec: next file %s", g_path);
        }
    }
    if (millis() - g_last_flush > FILE_FLUSH_MS) {
        g_wav.updateHeader();
        g_last_flush = millis();
    }
}

static void sdStop() {
    capture::setSink(false);
    sdService(true);
    g_wav.close();
    char m[64];
    snprintf(m, sizeof(m), "saved %s", g_path);
    setMsg(m);
    logf("SD rec: stop, %.1f s, %lu files, dropped %lu frames", (millis() - g_start_ms) / 1000.0f,
         (unsigned long)(g_part + 1), (unsigned long)capture::droppedFrames());
}

// ============================================================================ serial stream
static uint32_t g_seq = 0;
static uint8_t g_pkt_frames[SERIAL_PKT_FRAMES * FRAME_BYTES];

static void serialStart() {
    capture::ring().discard();
    capture::resetCounters();
    g_seq = 0;
    Serial.flush();
    capture::setSink(true);
}

static void serialStop() { capture::setSink(false); }

static void serialService() {
    FrameRing& r = capture::ring();
    int budget = 16;
    while (budget-- > 0 && r.available() >= SERIAL_PKT_FRAMES) {
        size_t n = r.read(g_pkt_frames, SERIAL_PKT_FRAMES);
        if (!serial_stream::sendPacket(g_pkt_frames, n, g_seq++)) break;
    }
}

// ============================================================================ debug UART (text, ~1 kHz)
// Output: hardware UART on PIN_DEBUG_UART_TX with UART_G43, otherwise the USB CDC (same as the logs)
#ifdef UART_G43
static HardwareSerial& g_dbg = Serial1;
static void dbgWrite(const char* s, size_t len) { g_dbg.write((const uint8_t*)s, len); }
#else
static void dbgWrite(const char* s, size_t len) {
    Serial.write((const uint8_t*)s, len);
    JtagSerial.write((const uint8_t*)s, len);
}
#endif
static uint32_t g_dbg_n = 0;
#ifdef OUT_MODE_DEBUG_UART_PEAK
static int32_t g_dbg_max[DEBUG_CH], g_dbg_min[DEBUG_CH];
#define DBG_LINE_MAX (DEBUG_CH * 12 + 2)      // room for one more line: 12 chars per ch
static void dbgResetAcc() {
    for (int c = 0; c < DEBUG_CH; c++) {
        g_dbg_max[c] = INT32_MIN;
        g_dbg_min[c] = INT32_MAX;
    }
}
#else
static int64_t g_dbg_acc[DEBUG_CH];
#define DBG_LINE_MAX (DEBUG_CH * 12 + 2)      // room for one more line: 12 chars per ch
static void dbgResetAcc() { memset(g_dbg_acc, 0, sizeof(g_dbg_acc)); }
#endif

static inline int32_t sampleAt(const uint8_t* p) {
#if OUT_BYTES == 2
    return *(const int16_t*)p;
#elif OUT_BYTES == 3
    return (int32_t)((uint32_t)p[0] << 8 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 24) >> 8;
#else
    int32_t v;
    memcpy(&v, p, 4);
    return v;
#endif
}

static void dbgStart() {
#ifdef UART_G43
    static bool begun = false;
    if (!begun) {
        g_dbg.setTxBufferSize(4096);
        g_dbg.begin(DEBUG_UART_BAUD, SERIAL_8N1, PIN_DEBUG_UART_RX, PIN_DEBUG_UART_TX);
        begun = true;
    }
    logf("debug UART: TX=G%d %d baud, CH%d-%d, %.1f Hz (Fs %d / %d, %s)", PIN_DEBUG_UART_TX, DEBUG_UART_BAUD,
#else
    logf("debug UART: USB serial, CH%d-%d, %.1f Hz (Fs %d / %d, %s)",
#endif
         DEBUG_CH_FIRST + 1, DEBUG_CH_FIRST + DEBUG_CH, SAMPLE_RATE_HZ / (float)DEBUG_DECIM, SAMPLE_RATE_HZ,
         DEBUG_DECIM,
#ifdef OUT_MODE_DEBUG_UART_PEAK
         "max-min"
#else
         DEBUG_AVERAGE == 2 ? "peak" : DEBUG_AVERAGE ? "mean" : "pick"
#endif
    );
    capture::ring().discard();
    capture::resetCounters();
    dbgResetAcc();
    g_dbg_n = 0;
    // label line (Arduino serial plotter etc.), after the log line
    char label[DEBUG_CH * 16 + 1];
    size_t len = 0;
    for (int c = 0; c < DEBUG_CH; c++) {
        char sep = c + 1 < DEBUG_CH ? ',' : '\n';
        int ch = DEBUG_CH_FIRST + c + 1;
#ifdef OUT_MODE_DEBUG_UART_PEAK
        len += snprintf(label + len, sizeof(label) - len, "CH%dpp%c", ch, sep);  // pp = max - min
#else
        len += snprintf(label + len, sizeof(label) - len, "CH%d%c", ch, sep);
#endif
    }
    dbgWrite(label, len);
    capture::setSink(true);
}

static void dbgStop() { capture::setSink(false); }

static void dbgService() {
    FrameRing& r = capture::ring();
    char line[512];
    size_t len = 0;
    size_t budget = 4096;  // frames per call
    while (budget > 0) {
        const uint8_t* p;
        size_t n = r.peek(&p);
        if (n == 0) break;
        if (n > budget) n = budget;
        for (size_t i = 0; i < n; i++, p += FRAME_BYTES) {
            const uint8_t* s = p + DEBUG_CH_FIRST * OUT_BYTES;
            g_dbg_n++;
#ifdef OUT_MODE_DEBUG_UART_PEAK
            // max / min of each channel over DEBUG_PEAK_MS
            for (int c = 0; c < DEBUG_CH; c++) {
                int32_t x = sampleAt(s + c * OUT_BYTES);
                if (x > g_dbg_max[c]) g_dbg_max[c] = x;
                if (x < g_dbg_min[c]) g_dbg_min[c] = x;
            }
            if (g_dbg_n < DEBUG_DECIM) continue;
            for (int c = 0; c < DEBUG_CH; c++)  // amplitude (peak to peak); int64: 32bit max - min overflows int32
                len += snprintf(line + len, sizeof(line) - len, "%lld%c",
                                (long long)((int64_t)g_dbg_max[c] - g_dbg_min[c]), c + 1 < DEBUG_CH ? ',' : '\n');
            dbgResetAcc();
#else
            for (int c = 0; c < DEBUG_CH; c++) {
                int64_t x = sampleAt(s + c * OUT_BYTES);
#if DEBUG_AVERAGE == 2
                if (x < 0) x = -x;
                if (x > g_dbg_acc[c]) g_dbg_acc[c] = x;
#elif DEBUG_AVERAGE
                g_dbg_acc[c] += x;
#else
                if (g_dbg_n == DEBUG_DECIM) g_dbg_acc[c] = x;
#endif
            }
            if (g_dbg_n < DEBUG_DECIM) continue;
            for (int c = 0; c < DEBUG_CH; c++) {
                int64_t v = (DEBUG_AVERAGE == 1) ? g_dbg_acc[c] / DEBUG_DECIM : g_dbg_acc[c];
                if (v > INT32_MAX) v = INT32_MAX;  // peak of -2^31
                len += snprintf(line + len, sizeof(line) - len, "%ld%c", (long)v, c + 1 < DEBUG_CH ? ',' : '\n');
                g_dbg_acc[c] = 0;
            }
#endif
            g_dbg_n = 0;
            if (len > sizeof(line) - DBG_LINE_MAX) {
                dbgWrite(line, len);
                len = 0;
            }
        }
        r.consume(n);
        budget -= n;
    }
    if (len) dbgWrite(line, len);
}

// ============================================================================ run control
static void startRun() {
    if (g_running) return;
    bool ok = false;
    if (g_mode == OUT_MODE_SD) ok = sdStart();
    else if (g_mode == OUT_MODE_SERIAL) {
        serialStart();
        ok = true;
    } else if (g_mode == OUT_MODE_DEBUG_UART) {
        dbgStart();
        ok = true;
    }
    if (ok) {
        g_running = true;
        g_start_ms = millis();
    }
}

static void stopRun() {
    if (!g_running) return;
    if (g_mode == OUT_MODE_SD) sdStop();
    else if (g_mode == OUT_MODE_SERIAL) serialStop();
    else if (g_mode == OUT_MODE_DEBUG_UART) dbgStop();
    g_running = false;
}

static void setMode(uint8_t m) {
    if (g_running) stopRun();
    if (g_mode == OUT_MODE_USB_AUDIO && m != OUT_MODE_USB_AUDIO) {
        usb_audio::setActive(false);
        delay(5);                    // let the USB task finish the current packet
        capture::setSink(false);
        capture::ring().discard();   // loop task is the ring consumer again
    }
    g_mode = m;
    if (g_mode == OUT_MODE_USB_AUDIO) {
        capture::setSink(false);
        usb_audio::setActive(true);
        if (!usb_audio::available()) setMsg("USB audio: rate/bits too high");
    }
    char s[48];
    snprintf(s, sizeof(s), "mode: %s", modeName(g_mode));
    setMsg(s);
}

[[maybe_unused]] static void nextMode() { setMode((g_mode + 1) % NUM_OUT_MODES); }

// ============================================================================ SD recording (switch / schedule / 'r')
// The mode before the recording (e.g. USB AUDIO) is restored when it stops.
static uint8_t g_rec_return_mode = 0xFF;
static bool g_sched_rec = false;     // the running recording was started by the schedule
static bool g_sched_hold = false;    // stopped by hand inside a window: no restart until the window ends
static uint32_t g_sched_fail_ms = 0; // last failed scheduled start (0: none)

static bool recording() { return g_running && g_mode == OUT_MODE_SD; }

static bool recStart(bool by_sched) {
    if (web_ui::active()) {
        setMsg("rec: Wi-Fi is on (SD not available)");
        return false;
    }
    if (recording()) return true;
    if (g_running) stopRun();  // serial stream / debug UART
    uint8_t prev = g_mode;
    if (g_mode != OUT_MODE_SD) setMode(OUT_MODE_SD);
    startRun();
    if (!g_running) {
        errorBlink();
        if (prev != OUT_MODE_SD) setMode(prev);
        return false;
    }
    g_rec_return_mode = prev;
    g_sched_rec = by_sched;
    return true;
}

static void recStop() {
    if (recording()) stopRun();
    g_sched_rec = false;
    if (g_rec_return_mode != 0xFF && g_rec_return_mode != g_mode) setMode(g_rec_return_mode);
    g_rec_return_mode = 0xFF;
}

// stop from the switch / serial: a scheduled recording is not restarted inside the same window
static void recStopByUser() {
    if (g_sched_rec) g_sched_hold = true;
    recStop();
}

// ============================================================================ GPS / IMU measurement
// Every SENSOR_INTERVAL_SEC (and on request): IMU level at once, then wait for a GPS fix
// (GPS_SETTLE_FIXES valid RMC) -> set the clock, keep the position. Result -> /MA8/SENSORS.CSV.
static bool g_acq = false;           // waiting for the GPS fix
static uint32_t g_acq_t0 = 0, g_acq_seq0 = 0;
static uint32_t g_acq_due = 0;       // millis() of the next periodic measurement
static uint32_t g_acq_led_until = 0; // keep the LED blinking at least until then

static void syncClockFromGps(const gps::Fix& f) {
    uint32_t ms = f.utc_ms + (millis() - f.rx_ms);  // time since the sentence arrived
    struct timeval tv;
    tv.tv_sec = f.utc + ms / 1000;
    tv.tv_usec = (ms % 1000) * 1000;
    time_t before = time(nullptr);
    settimeofday(&tv, nullptr);
    char s[24];
    fmtLocal(tv.tv_sec, s, sizeof(s));
    if (g_tsrc != TS_NONE) logf("clock: set from GPS %s (step %+lld s)", s, (long long)(tv.tv_sec - before));
    else logf("clock: set from GPS %s", s);
    g_tsrc = TS_GPS;
    g_gps_sync = tv.tv_sec;
}

static void writeSensorLog() {
    if (!sdMount()) return;  // no card / Wi-Fi on: not logged
    static const char* path = SD_DIR "/SENSORS.CSV";
    bool header = !g_fs.exists(path);
    File f = g_fs.open(path, FILE_APPEND);
    if (!f) return;
    if (header)
        f.println("local_time,clock,gps_fix,lat,lon,alt_m,sats,hdop,imu,pitch_deg,roll_deg,tilt_deg,ax_g,ay_g,az_g,"
                  "temp_c");
    char t[24] = "";
    if (timeValid()) fmtLocal(time(nullptr), t, sizeof(t));
    f.printf("%s,%s,%d,%.6f,%.6f,%.1f,%u,%.1f,%d,%.2f,%.2f,%.2f,%.4f,%.4f,%.4f,%.1f\n", t, timeSrcName(),
             g_fix_ok ? 1 : 0, g_fix.lat, g_fix.lon, g_fix.alt, g_fix.sats, g_fix.hdop, g_imu.ok ? 1 : 0,
             g_imu.pitch, g_imu.roll, g_imu.tilt, g_imu.ax, g_imu.ay, g_imu.az, g_imu.temp);
    f.close();
}

static void finishAcquire(bool gps_ok) {
    g_acq = false;
    uint32_t next = SENSOR_INTERVAL_SEC;
#if USE_GPS
    if (!gps_ok && g_tsrc != TS_GPS) next = GPS_RETRY_SEC;  // no GPS time yet: try again soon
    // low power until the next measurement (standby: wake by itself GPS_WAKE_LEAD_SEC before it)
    gps::setPower(false, next > GPS_WAKE_LEAD_SEC ? next - GPS_WAKE_LEAD_SEC : 0);
#else
    (void)gps_ok;
#endif
    g_acq_due = millis() + next * 1000UL;
    writeSensorLog();
}

static void startAcquire(const char* why) {
#if USE_GPS || USE_IMU
    logf("GPS/IMU: measure (%s)", why);
    g_acq_led_until = millis() + 1500;
#if USE_IMU
    imu::Result r;
    if (imu::measure(r, IMU_SAMPLES)) {
        g_imu = r;
        logf("IMU: pitch %.2f  roll %.2f  tilt %.2f deg  (%.3f, %.3f, %.3f g)  %.1f C", r.pitch, r.roll, r.tilt,
             r.ax, r.ay, r.az, r.temp);
    } else {
        logf("IMU: no answer");
    }
#endif
#if USE_GPS
    gps::setPower(true);
    g_acq = true;
    g_acq_t0 = millis();
    g_acq_seq0 = gps::validCount();
#else
    finishAcquire(false);
#endif
#else
    (void)why;
#endif
}

static void acquireService() {
#if USE_GPS || USE_IMU
#if USE_GPS
    if (g_acq) {
        if (gps::validCount() >= g_acq_seq0 + GPS_SETTLE_FIXES) {
            const gps::Fix& f = gps::latest();
            g_fix = f;
            g_fix_ok = true;
            syncClockFromGps(f);
            logf("GPS: %.6f, %.6f  alt %.1f m  sats %u  hdop %.1f  (%lu s)", f.lat, f.lon, f.alt, f.sats, f.hdop,
                 (unsigned long)((millis() - g_acq_t0) / 1000));
            finishAcquire(true);
        } else if (millis() - g_acq_t0 > GPS_FIX_TIMEOUT_SEC * 1000UL) {
            logf("GPS: no fix in %d s (%lu sentences, %lu baud)", GPS_FIX_TIMEOUT_SEC,
                 (unsigned long)gps::sentences(), (unsigned long)gps::baud());
            finishAcquire(false);
        }
    }
#endif
    if (!g_acq && (int32_t)(millis() - g_acq_due) >= 0) startAcquire("periodic");
#endif
}

// ============================================================================ schedule
static void scheduleService() {
    if (!timeValid() || web_ui::active()) return;
    bool act = schedule::active(time(nullptr));
    if (!act) {
        g_sched_hold = false;
        g_sched_fail_ms = 0;
        if (g_sched_rec) {
            logf("schedule: window end");
            recStop();
        }
        return;
    }
    if (g_sched_rec || g_sched_hold || g_running) return;  // running, stopped by hand, or busy (manual / stream)
    if (g_sched_fail_ms && millis() - g_sched_fail_ms < SCHED_RETRY_SEC * 1000UL) return;
    logf("schedule: window start");
    if (recStart(true)) g_sched_fail_ms = 0;
    else g_sched_fail_ms = millis() | 1;
}

// ============================================================================ Wi-Fi (phone UI)
// SD and Wi-Fi share the one SDMMC host: recording stops and the card is unmounted while Wi-Fi is on.
static bool g_sd_before_wifi = false;
static bool g_wifi_exit_req = false;

static void statusJson(String& out);
static void sdAfterWifi();
static bool setClockFromPhone(time_t utc) {
    if (g_tsrc == TS_GPS) return false;  // GPS time is used
    struct timeval tv = {utc, 0};
    settimeofday(&tv, nullptr);
    g_tsrc = TS_PHONE;
    char s[24];
    fmtLocal(utc, s, sizeof(s));
    logf("clock: set from the phone %s", s);
    return true;
}

static void wifiOn() {
    if (web_ui::active()) return;
    if (recording()) {
        logf("Wi-Fi: recording stopped (SD and Wi-Fi are not used together)");
        recStop();  // a scheduled window resumes after Wi-Fi off
    }
    g_acq_led_until = 0;
    g_sd_before_wifi = sdMount();
    sdUnmount();
    web_ui::Callbacks cb;
    cb.statusJson = statusJson;
    cb.measure = []() { startAcquire("phone"); };
    cb.setTime = setClockFromPhone;
    cb.scheduleSaved = []() { g_sched_hold = false; };
    cb.exitRequest = []() { g_wifi_exit_req = true; };
    g_wifi_exit_req = false;
    if (!web_ui::start(cb)) {
        setMsg("Wi-Fi start failed");
        errorBlink();
        sdAfterWifi();
    }
}

// Is the SDMMC host free again after Wi-Fi? If the card cannot be mounted although it could before,
// restart (the clock and the schedule are kept over a software reset).
static void sdAfterWifi() {
    if (g_sd_before_wifi && !sdMount()) {
        logf("SD: mount failed after Wi-Fi -> restart");
        delay(200);
        ESP.restart();
    }
}

static void wifiOff() {
    if (!web_ui::active()) return;
    web_ui::stop();
    sdAfterWifi();
}

static void wifiService() {
    if (!web_ui::active()) return;
    web_ui::poll();
    if (g_wifi_exit_req) {
        g_wifi_exit_req = false;
        delay(100);  // let the reply go out
        wifiOff();
    } else if (millis() - web_ui::lastRequestMs() > WIFI_IDLE_OFF_MIN * 60000UL) {
        logf("Wi-Fi: no request for %d min", WIFI_IDLE_OFF_MIN);
        wifiOff();
    }
}

// ============================================================================ switch / LED
static void switchService() {
    switch (ui_io::pollSwitch()) {
        case ui_io::SwEvent::LongPress:
            if (web_ui::active()) wifiOff();
            else wifiOn();
            break;
#ifdef SW_DEBUG_ACTIONS
        case ui_io::SwEvent::Click:
            if (recording()) recStopByUser();
            else recStart(false);
            break;
        case ui_io::SwEvent::DoubleClick:
            startAcquire("switch");
            break;
#endif
        default: break;
    }
}

// blue: Wi-Fi on   red: SD recording   yellow blink: GPS / IMU measurement   cyan: USB audio streaming
// purple: serial / debug UART running   green: idle (clock set)   orange: idle (clock not set yet)
// magenta fast blink: error (SD / Wi-Fi start failed)
static void ledService() {
    uint32_t now = millis();
    uint32_t c;
    if (web_ui::active()) c = 0x0000FF;
    else if (recording()) c = 0xFF0000;
    else if (g_running) c = 0x8000FF;
    else if (g_mode == OUT_MODE_USB_AUDIO && usb_audio::streaming()) c = 0x00FFFF;
    else c = timeValid() ? 0x00A000 : 0xFF6000;
    if ((g_acq || (int32_t)(g_acq_led_until - now) > 0) && (now / 250) % 2) c = 0xFFC000;
    if ((int32_t)(g_err_led_until - now) > 0) c = (now / 100) % 2 ? 0xFF00FF : 0;
    ui_io::setLed(c);
}

// ============================================================================ status (web page / serial 't')
static void statusJson(String& out) {
    char t[24] = "", nx[24] = "", sync[24] = "", at[24] = "", list[SCHED_MAX * 20 + 1];
    time_t now = time(nullptr);
    if (timeValid()) fmtLocal(now, t, sizeof(t));
    time_t n = timeValid() ? schedule::next(now) : 0;
    if (n) fmtLocal(n, nx, sizeof(nx), "%m/%d(%a) %H:%M");
    if (timeValid() && schedule::active(now)) strcpy(nx, "now (in a window)");
    if (g_gps_sync) fmtLocal(g_gps_sync, sync, sizeof(sync));
    schedule::toText(list, sizeof(list));
    // IMU: a fresh reading for the page (the logged one is g_imu)
    imu::Result im;
#if USE_IMU
    if (imu::present()) imu::measure(im, 16);
#endif
    if (g_imu.t) fmtLocal(g_imu.t, at, sizeof(at));
    // GPS: live while it is on, otherwise the last measurement (it is in low power)
    const bool gps_on = gps::powered();
    const gps::Fix& f = gps_on ? gps::latest() : g_fix;
    const bool f_valid = gps_on ? f.valid : g_fix_ok;
    long next_s = g_acq ? 0 : (long)((int32_t)(g_acq_due - millis()) / 1000);
    char b[1100];
    snprintf(b, sizeof(b),
             "{\"time\":\"%s\",\"tvalid\":%d,\"tsrc\":\"%s\",\"mode\":\"%s\",\"rec\":%d,\"file\":\"%s\",\"acq\":%d,"
             "\"sched\":{\"en\":%d,\"list\":\"%s\",\"next\":\"%s\"},"
             "\"gps\":{\"use\":%d,\"on\":%d,\"nextS\":%ld,\"baud\":%lu,\"nmea\":%lu,\"valid\":%d,\"lat\":%.6f,"
             "\"lon\":%.6f,\"alt\":%.1f,\"sats\":%u,\"hdop\":%.1f,\"sync\":\"%s\"},"
             "\"imu\":{\"use\":%d,\"ok\":%d,\"pitch\":%.2f,\"roll\":%.2f,\"tilt\":%.2f,\"ax\":%.4f,\"ay\":%.4f,"
             "\"az\":%.4f,\"temp\":%.1f,\"at\":\"%s\"}}",
             t, timeValid() ? 1 : 0, timeSrcName(), modeName(g_mode), recording() ? 1 : 0,
             recording() ? g_path : "", g_acq ? 1 : 0, schedule::table().enabled, list, nx, USE_GPS,
             gps_on ? 1 : 0, next_s, (unsigned long)gps::baud(), (unsigned long)gps::sentences(), f_valid ? 1 : 0,
             f.lat, f.lon, f.alt,
             f.sats, f.hdop, sync, USE_IMU, im.ok ? 1 : 0, im.pitch, im.roll, im.tilt, im.ax, im.ay, im.az, im.temp,
             at);
    out = b;
}

static void printStatus(Print& out) {
    char t[24] = "not set", s[24] = "";
    if (timeValid()) fmtLocal(time(nullptr), t, sizeof(t));
    out.printf("clock: %s (%s, TZ %s)\n", t, timeSrcName(), TIME_ZONE);
    if (g_gps_sync) {
        fmtLocal(g_gps_sync, s, sizeof(s));
        out.printf("  last GPS sync %s\n", s);
    }
#if USE_GPS
    const gps::Fix& f = gps::latest();
    out.printf("GPS: %s, %s  %.6f, %.6f  alt %.1f m  sats %u  hdop %.1f  (%lu sentences, %lu baud)%s\n",
               gps::powered() ? "on" : "low power", f.valid ? "fix" : "no fix", f.lat, f.lon, f.alt, f.sats,
               f.hdop, (unsigned long)gps::sentences(), (unsigned long)gps::baud(), g_acq ? "  [measuring]" : "");
    if (g_fix_ok)
        out.printf("  last fix: %.6f, %.6f  alt %.1f m  sats %u  hdop %.1f\n", g_fix.lat, g_fix.lon, g_fix.alt,
                   g_fix.sats, g_fix.hdop);
    if (!g_acq) out.printf("  next measurement in %ld s\n", (long)((int32_t)(g_acq_due - millis()) / 1000));
#else
    out.println("GPS: not used (USE_GPS 0)");
#endif
#if USE_IMU
    if (g_imu.ok)
        out.printf("IMU: pitch %.2f  roll %.2f  tilt %.2f deg  %.1f C\n", g_imu.pitch, g_imu.roll, g_imu.tilt,
                   g_imu.temp);
    else
        out.printf("IMU: %s\n", imu::present() ? "not measured yet" : "no answer");
#else
    out.println("IMU: not used (USE_IMU 0)");
#endif
    char list[SCHED_MAX * 20 + 1];
    schedule::toText(list, sizeof(list));
    out.printf("schedule: %s  [%s]", schedule::table().enabled ? "on" : "off", list);
    time_t n = timeValid() ? schedule::next(time(nullptr)) : 0;
    if (n) {
        fmtLocal(n, s, sizeof(s), "%m/%d %H:%M");
        out.printf("  next %s", s);
    }
    out.printf("%s\n", g_sched_rec ? "  [recording]" : g_sched_hold ? "  [held]" : "");
    out.printf("Wi-Fi: %s%s\n", web_ui::active() ? "on, " : "off", web_ui::active() ? web_ui::ssid() : "");
}

static float g_peak[NUM_CH];

static void printInfo(Print& out) {
    const auto& st = capture::status();
    out.printf(
        "{\"device\":\"MA8\",\"board\":\"Stamp-P4\",\"rate\":%d,\"bits\":%d,\"channels\":%d,\"bytes\":%d,"
        "\"gain\":%.1f,\"es7210_a\":%s,\"es7210_b\":%s,\"bclk_stops\":%s,\"mode\":\"%s\",\"usb_audio\":%s}\n",
        SAMPLE_RATE_HZ, SAMPLE_BITS, NUM_CH, OUT_BYTES, capture::gain(), st.es_a ? "true" : "false",
        st.es_b ? "true" : "false", st.bclk_stops ? "true" : "false", modeName(g_mode),
        usb_audio::available() ? "true" : "false");
}

// one status line with the peak level of each channel since the last UI update [dBFS]
static void printLevels(Print& out) {
    char s[160];
    int len = snprintf(s, sizeof(s), "%s %s drop:%lu ur:%lu pk:%lu |", modeName(g_mode),
                       g_running ? "RUN" : (usb_audio::streaming() ? "STREAM" : "IDLE"),
                       (unsigned long)capture::droppedFrames(), (unsigned long)usb_audio::underruns(),
                       (unsigned long)usb_audio::packets());
    for (int c = 0; c < NUM_CH && len < (int)sizeof(s) - 8; c++) {
        float db = g_peak[c] > 1e-6f ? 20.0f * log10f(g_peak[c]) : -120.0f;
        len += snprintf(s + len, sizeof(s) - len, " %.0f", db < -99 ? -99.0f : db);
    }
    out.println(s);
}

// commands from the PC (one character, newline optional):
//   s: SERIAL start   r: SD record start   d: debug UART start   u: USB AUDIO mode   x: stop
//   i: info (JSON)    l: levels             g<dB>\n: gain
//   R: ES7210 register dump + check against the written values   S: I2C bus scan
//   (R / S / C also work while the ES7210 init is being retried)
//   C: why the last boot ended (reset reason)
//   t: clock / GPS / IMU / schedule status   a: GPS + IMU measurement now   n: NMEA echo on / off
//   w: Wi-Fi on / off (same as a long press)
//   p<en>:<list>\n : set the schedule, e.g. p1:1,62,300,90;1,65,1080,60  (on,days,start min,length min;
//                    days bit0 = Sun .. bit6 = Sat; 62 = Mon-Fri, 65 = Sat+Sun, 127 = every day)
static void printCrashReport(Print& out);
static void handleCommands(Stream& in) {
    static char line[SCHED_MAX * 20 + 8];
    static int len = 0;
    while (in.available()) {
        int ch = in.read();
        if (ch < 0) break;
        if (ch == 's') {
            if (g_mode != OUT_MODE_SERIAL) setMode(OUT_MODE_SERIAL);
            startRun();
            len = 0;
        } else if (ch == 'd') {
            if (g_mode != OUT_MODE_DEBUG_UART) setMode(OUT_MODE_DEBUG_UART);
            startRun();
            len = 0;
        } else if (ch == 'r') {
            recStart(false);
            len = 0;
        } else if (ch == 'u') {
            if (g_mode != OUT_MODE_USB_AUDIO) setMode(OUT_MODE_USB_AUDIO);
            len = 0;
        } else if (ch == 'x') {
            if (recording()) recStopByUser();
            else stopRun();
            len = 0;
        } else if (ch == 't' && !(g_mode == OUT_MODE_SERIAL && g_running)) {
            printStatus(in);
            len = 0;
        } else if (ch == 'a') {
            startAcquire("command");
            len = 0;
        } else if (ch == 'n') {
            static bool echo = false;
            echo = !echo;
            gps::setEcho(echo ? &JtagSerial : nullptr);
            logf("NMEA echo (USB-C): %s", echo ? "on" : "off");
            len = 0;
        } else if (ch == 'w') {
            if (web_ui::active()) wifiOff();
            else wifiOn();
            len = 0;
        } else if (ch == 'i' && !g_running) {
            printInfo(in);
            len = 0;
        } else if (ch == 'l' && !(g_mode == OUT_MODE_SERIAL && g_running)) {
            printLevels(in);
            len = 0;
        } else if (ch == 'R' && !(g_mode == OUT_MODE_SERIAL && g_running)) {
            capture::dumpRegs();
            len = 0;
        } else if (ch == 'S' && !(g_mode == OUT_MODE_SERIAL && g_running)) {
            capture::scanI2C();
            len = 0;
        } else if (ch == 'C' && !(g_mode == OUT_MODE_SERIAL && g_running)) {
            printCrashReport(in);
            len = 0;
        } else if (ch == '\n' || ch == '\r') {
            line[len] = 0;
            if (len > 1 && line[0] == 'g') capture::setGain(atof(line + 1));
            if (len > 2 && line[0] == 'p' && line[2] == ':') {
                if (schedule::fromText(line + 3, line[1] == '1') && schedule::save()) {
                    g_sched_hold = false;
                    printStatus(in);
                } else {
                    in.println("schedule: format error (p<0|1>:on,days,start,len;...)");
                }
            }
            len = 0;
        } else if (len < (int)sizeof(line) - 1) {
            line[len++] = (char)ch;
        }
    }
}

static void handleSerialCommands() {
    handleCommands(Serial);
    handleCommands(JtagSerial);
    // host closed the port while streaming
    if (g_mode == OUT_MODE_SERIAL && g_running && !serial_stream::connected()) stopRun();
}

// While capture::begin() retries the ES7210 init (setup() has not returned): debug commands only
static void handleInitCommands(Stream& in) {
    while (in.available()) {
        int ch = in.read();
        if (ch == 'R') capture::dumpRegs();
        else if (ch == 'S') capture::scanI2C();
        else if (ch == 'C') printCrashReport(in);
    }
}

static void initIdle() {
    handleInitCommands(Serial);
    handleInitCommands(JtagSerial);
}

// ============================================================================ setup / loop
// ---- why the last boot ended (a panic is printed on UART0 = G37 at 115200 baud only)
static char g_crash[80] = "";

static const char* resetReasonName(esp_reset_reason_t r) {
    switch (r) {
        case ESP_RST_POWERON: return "power on";
        case ESP_RST_EXT: return "external pin";
        case ESP_RST_SW: return "software (esp_restart)";
        case ESP_RST_PANIC: return "PANIC (exception / abort)";
        case ESP_RST_INT_WDT: return "INTERRUPT WATCHDOG";
        case ESP_RST_TASK_WDT: return "TASK WATCHDOG";
        case ESP_RST_WDT: return "other watchdog";
        case ESP_RST_DEEPSLEEP: return "deep sleep";
        case ESP_RST_BROWNOUT: return "BROWNOUT (supply voltage)";
        case ESP_RST_SDIO: return "SDIO";
        default: return "unknown";
    }
}

static void readCrashReport() {
    esp_reset_reason_t r = esp_reset_reason();
    snprintf(g_crash, sizeof(g_crash), "last reset: %s (%d)", resetReasonName(r), (int)r);
}

static void printCrashReport(Print& out) { out.println(g_crash); }

void setup() {
    readCrashReport();
    Serial.begin(115200);
    JtagSerial.begin(115200);
    setenv("TZ", TIME_ZONE, 1);
    tzset();
    ui_io::begin();
    ui_io::setLed(0x404040);  // white: starting (stays while the ES7210 init is retried)
    delay(300);

    logf("MA8: %d Hz, %d bit, %d ch, %d bytes/s", SAMPLE_RATE_HZ, SAMPLE_BITS, NUM_CH, BYTES_PER_SEC);
    printCrashReport(Serial);  // (can be longer than a logf line)
    capture::setInitIdle(initIdle);
    bool cap_ok = capture::begin();
    if (!cap_ok) logf("capture init failed");
    const auto& st = capture::status();
#ifdef SINGLE_ES7210
    logf("SINGLE_ES7210: ES7210 A only (CH1..4), I2S1 / ES7210 B not used");
    logf("ES7210 A(0x%02X): %s", ES7210_ADDR_A, st.es_a ? "OK" : "NG");
#else
    logf("ES7210 A(0x%02X): %s  B(0x%02X): %s", ES7210_ADDR_A, st.es_a ? "OK" : "NG", ES7210_ADDR_B,
         st.es_b ? "OK" : "NG");
    logf("BCLK stops while I2S0 stopped: %s (A/B start alignment %s)", st.bclk_stops ? "yes" : "no",
         st.bclk_stops ? "guaranteed" : "NOT guaranteed - check with tools/ma8_serial_rx.py --sync-check");
#endif
    logf("MCLK = %d x Fs", MCLK_MULTIPLE);
    logf("ring: %u frames (%.2f s)", (unsigned)capture::ring().capacity(),
         capture::ring().capacity() / (float)SAMPLE_RATE_HZ);
    logf("USB audio: %s (max packet %d bytes)", usb_audio::available() ? "available" : "disabled",
         UAC_MAX_PKT_BYTES);

    if (DEFAULT_OUT_MODE == OUT_MODE_SD) sdMount();
    setMode(DEFAULT_OUT_MODE);

    // clock: survives a software reset (e.g. the restart after Wi-Fi), lost at power off -> GPS
    if (timeValid()) {
        g_tsrc = TS_KEPT;
        char t[24];
        fmtLocal(time(nullptr), t, sizeof(t));
        logf("clock: %s (kept over reset, TZ %s)", t, TIME_ZONE);
    } else {
        logf("clock: not set (waits for GPS)");
    }
    schedule::load();
    char list[SCHED_MAX * 20 + 1];
    schedule::toText(list, sizeof(list));
    logf("schedule: %s [%s]", schedule::table().enabled ? "on" : "off", list);
#if USE_IMU
    imu::begin();
#endif
#if USE_GPS
    gps::begin();
#else
    gps::keepOff();
#endif
    g_acq_due = millis() + 2000;  // first GPS / IMU measurement shortly after boot
    logf("switch G%d: long press = Wi-Fi%s, LED G%d", PIN_SW,
#ifdef SW_DEBUG_ACTIONS
         ", click = SD rec start/stop, double click = GPS/IMU",
#else
         "",
#endif
         PIN_LED);
}

void loop() {
    handleSerialCommands();
#if USE_GPS
    gps::poll();
#endif
    acquireService();
    switchService();
    wifiService();
    static uint32_t last_sched = 0;
    if (millis() - last_sched >= 1000) {
        last_sched = millis();
        scheduleService();
    }
    ledService();

    if (g_running) {
        if (g_mode == OUT_MODE_SD) sdService(false);
        else if (g_mode == OUT_MODE_SERIAL) serialService();
        else if (g_mode == OUT_MODE_DEBUG_UART) dbgService();
    }
    if (g_mode == OUT_MODE_USB_AUDIO) {
        // ring is fed only while the host is recording
        bool want = usb_audio::streaming();
        if (want != capture::sink()) capture::setSink(want);
    }

    static uint32_t last_ui = 0;
    if (millis() - last_ui >= UI_UPDATE_MS) {
        last_ui = millis();
        capture::takePeaks(g_peak);
    }
    delay(1);
}
