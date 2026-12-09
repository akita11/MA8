#pragma once
// Minimal multi-channel PCM WAV writer (16 / 24 / 32 bit, integer).
// The header sizes are rewritten by updateHeader() / close(), so a file stays readable
// up to the last flush even if power is lost.

#include <FS.h>
#include <stdint.h>

class WavWriter {
public:
    // info: optional LIST/INFO texts placed between "fmt " and "data" (fixed at open):
    //   icrd = creation date ("2026-12-08T09:30:00+09:00"), icmt = comment (GPS / IMU / settings)
    bool open(fs::FS& fs, const char* path, uint32_t sample_rate, uint16_t channels, uint16_t bits,
              const char* icrd = nullptr, const char* icmt = nullptr);
    size_t write(const uint8_t* data, size_t bytes);
    void updateHeader();  // write current sizes into the header and flush
    void close();
    bool isOpen() const { return (bool)file_; }
    uint32_t dataBytes() const { return data_bytes_; }

private:
    void writeHeader();
    File file_;
    uint8_t info_[256];      // LIST chunk (complete), written after "fmt "
    uint16_t info_len_ = 0;
    uint32_t data_bytes_ = 0;
    uint32_t sample_rate_ = 0;
    uint16_t channels_ = 1;
    uint16_t bits_ = 16;
};
