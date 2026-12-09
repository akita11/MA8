// Test firmware (pio run -e sd-wifi-test -t upload), serial commands on the on-board USB-C, 115200 baud.
//
// Questions:
//   1. Do the Wi-Fi add-on (ESP32-C6, ESP-Hosted over SDIO, GPIO43-48) and the SD card in SDMMC
//      4-bit mode (slot 1, GPIO matrix) work together? Both need the one SDMMC host of the ESP32-P4.
//   2. How fast is the SD card in SPI mode (same socket wiring: CLK=G12, CMD/MOSI=G10, D0/MISO=G8,
//      D3/CS=G23)? MA8 needs 48 kHz x 8 ch x 3 bytes = 1.152 MB/s sustained, written in 48 KB blocks.
//
// Commands (one character):
//   w : Wi-Fi on (ESP-Hosted) and scan          a : Wi-Fi access point "MA8-TEST" (password ma8test123)
//   o : Wi-Fi off (WiFi.mode(WIFI_OFF))
//   m : SD mount, SDMMC 4-bit 20 MHz             1 / 2 / 4 : SD mount, SPI 10 / 20 / 40 MHz
//   t : write test on the mounted card (16 MB in 48 KB blocks, then read back the first block)
//   u : unmount SD                               i : status            r : restart
// MA8 decision (2026-12-07): SD and Wi-Fi are not used at the same time. Time sharing to check:
//   m t u w a o m t   (SD 4-bit -> unmount -> Wi-Fi AP -> Wi-Fi off -> SD 4-bit again)
// Other checks: m t w t   (restart)   w m t   (restart)   2 t 4 t
#include <Arduino.h>
#include <FS.h>
#include <SD.h>
#include <SD_MMC.h>
#include <SPI.h>
#include <WiFi.h>
#include <esp_heap_caps.h>

#include "config.h"

static fs::FS* s_fs = nullptr;
static bool s_mmc = false, s_spi = false, s_wifi = false;
static const size_t kBlock = 2048 * 24;  // 49152 bytes = SD_WRITE_FRAMES x 8 ch x 3 bytes
static const size_t kTotal = 16u * 1024 * 1024;
static const double kNeed = 48000.0 * 8 * 3;  // bytes/s

static void status() {
    Serial.printf("SD: %s  Wi-Fi: %s  heap %u  PSRAM %u\n",
                  s_mmc ? "SDMMC 4-bit" : s_spi ? "SPI" : "not mounted", s_wifi ? "on" : "off",
                  (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL), (unsigned)ESP.getFreePsram());
}

static void unmount() {
    if (s_mmc) SD_MMC.end();
    if (s_spi) {
        SD.end();
        SPI.end();
    }
    s_mmc = s_spi = false;
    s_fs = nullptr;
}

static void mountMmc() {
    unmount();
    SD_MMC.setPins(PIN_SD_CLK, PIN_SD_CMD, PIN_SD_D0, PIN_SD_D1, PIN_SD_D2, PIN_SD_D3);
    uint32_t t0 = millis();
    s_mmc = SD_MMC.begin("/sdcard", false, false, SD_MMC_KHZ);
    Serial.printf("SDMMC 4-bit %d kHz mount: %s (%lu ms)\n", SD_MMC_KHZ, s_mmc ? "OK" : "FAILED",
                  (unsigned long)(millis() - t0));
    if (s_mmc) {
        s_fs = &SD_MMC;
        Serial.printf("  card %llu MB, type %d\n", SD_MMC.cardSize() >> 20, (int)SD_MMC.cardType());
    }
}

static void mountSpi(uint32_t hz) {
    unmount();
    SPI.begin(PIN_SD_CLK, PIN_SD_D0, PIN_SD_CMD, PIN_SD_D3);  // SCK, MISO, MOSI, SS
    uint32_t t0 = millis();
    s_spi = SD.begin(PIN_SD_D3, SPI, hz, "/sd", 5);
    Serial.printf("SD SPI %lu MHz mount: %s (%lu ms)\n", (unsigned long)(hz / 1000000), s_spi ? "OK" : "FAILED",
                  (unsigned long)(millis() - t0));
    if (s_spi) {
        s_fs = &SD;
        Serial.printf("  card %llu MB, type %d\n", SD.cardSize() >> 20, (int)SD.cardType());
    } else {
        SPI.end();
    }
}

static void writeTest() {
    if (!s_fs) {
        Serial.println("no card mounted");
        return;
    }
    uint8_t* buf = (uint8_t*)heap_caps_malloc(kBlock, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
    if (!buf) {
        Serial.println("buffer alloc failed");
        return;
    }
    for (size_t i = 0; i < kBlock; i++) buf[i] = (uint8_t)(i * 7 + 3);
    const char* path = "/sdtest.bin";
    File f = s_fs->open(path, FILE_WRITE);
    if (!f) {
        Serial.println("open for write failed");
        free(buf);
        return;
    }
    Serial.printf("write test: %u MB in %u-byte blocks (%s, Wi-Fi %s)...\n", (unsigned)(kTotal >> 20),
                  (unsigned)kBlock, s_mmc ? "SDMMC" : "SPI", s_wifi ? "on" : "off");
    uint32_t n = kTotal / kBlock, slow = 0, max_us = 0, fails = 0;
    uint64_t t_start = esp_timer_get_time();
    for (uint32_t k = 0; k < n; k++) {
        uint64_t t0 = esp_timer_get_time();
        if (f.write(buf, kBlock) != kBlock) fails++;
        uint32_t dt = (uint32_t)(esp_timer_get_time() - t0);
        if (dt > max_us) max_us = dt;
        if (dt > 100000) slow++;
    }
    uint64_t t_flush = esp_timer_get_time();
    f.close();
    uint64_t t_end = esp_timer_get_time();
    double sec = (t_end - t_start) / 1e6;
    double rate = n * (double)kBlock / sec;
    Serial.printf("  %.2f s, %.3f MB/s (need %.3f MB/s -> %s), close %.0f ms\n", sec, rate / 1e6, kNeed / 1e6,
                  rate >= kNeed * 1.5 ? "OK (margin >= 1.5x)" : rate >= kNeed ? "barely" : "TOO SLOW",
                  (t_end - t_flush) / 1e3);
    Serial.printf("  block write: avg %.1f ms, max %.1f ms, >100 ms: %lu, write errors: %lu\n",
                  sec * 1e3 / n, max_us / 1e3, (unsigned long)slow, (unsigned long)fails);
    // ring buffer needed to ride over the slowest block: 1.152 MB/s x max latency
    Serial.printf("  buffer to cover the slowest block: %.0f KB (MA8 ring: 8 MB)\n", kNeed * max_us / 1e6 / 1024);
    f = s_fs->open(path, FILE_READ);
    bool ok = f && f.read(buf, kBlock) == kBlock;
    for (size_t i = 0; ok && i < kBlock; i++) ok = buf[i] == (uint8_t)(i * 7 + 3);
    if (f) f.close();
    Serial.printf("  read back first block: %s\n", ok ? "OK" : "MISMATCH / read error");
    s_fs->remove(path);
    free(buf);
}

static void wifiOn() {
    if (s_wifi) {
        Serial.println("Wi-Fi already on");
        return;
    }
    Serial.println("Wi-Fi on (ESP-Hosted SDIO: CLK43 CMD44 D0-D3 45-48 RST42)...");
    uint32_t t0 = millis();
    WiFi.setPins(PIN_WIFI_SDIO_CLK, PIN_WIFI_SDIO_CMD, PIN_WIFI_SDIO_D0, PIN_WIFI_SDIO_D1, PIN_WIFI_SDIO_D2,
                 PIN_WIFI_SDIO_D3, PIN_WIFI_RESET);
    s_wifi = WiFi.mode(WIFI_STA);
    Serial.printf("  WiFi.mode(STA): %s (%lu ms)\n", s_wifi ? "OK" : "FAILED", (unsigned long)(millis() - t0));
    if (!s_wifi) return;
    Serial.printf("  MAC %s\n", WiFi.macAddress().c_str());
    int n = WiFi.scanNetworks();
    Serial.printf("  scan: %d networks\n", n);
    for (int i = 0; i < n && i < 5; i++) Serial.printf("    %s (%d dBm)\n", WiFi.SSID(i).c_str(), WiFi.RSSI(i));
}

static void wifiOff() {
    uint32_t t0 = millis();
    bool ok = WiFi.mode(WIFI_OFF);
    s_wifi = false;
    Serial.printf("Wi-Fi off: %s (%lu ms)\n", ok ? "OK" : "FAILED", (unsigned long)(millis() - t0));
}

static void wifiAp() {
    if (!s_wifi) wifiOn();
    if (!s_wifi) return;
    bool ok = WiFi.mode(WIFI_AP_STA) && WiFi.softAP("MA8-TEST", "ma8test123");
    Serial.printf("access point MA8-TEST: %s, IP %s\n", ok ? "OK" : "FAILED", WiFi.softAPIP().toString().c_str());
}

void setup() {
    Serial.begin(115200);
    delay(1500);
    Serial.println("\nMA8 SD / Wi-Fi test. Commands: w a o m 1 2 4 t u i r");
    status();
}

void loop() {
    if (!Serial.available()) {
        delay(10);
        return;
    }
    switch (Serial.read()) {
        case 'w': wifiOn(); break;
        case 'a': wifiAp(); break;
        case 'o': wifiOff(); break;
        case 'm': mountMmc(); break;
        case '1': mountSpi(10000000); break;
        case '2': mountSpi(20000000); break;
        case '4': mountSpi(40000000); break;
        case 't': writeTest(); break;
        case 'u': unmount(); Serial.println("unmounted"); break;
        case 'i': status(); break;
        case 'r': ESP.restart(); break;
        default: break;
    }
}
