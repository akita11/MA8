#include "wav_writer.h"

#include <string.h>

static void put16(uint8_t* p, uint16_t v) {
    p[0] = v;
    p[1] = v >> 8;
}
static void put32(uint8_t* p, uint32_t v) {
    p[0] = v;
    p[1] = v >> 8;
    p[2] = v >> 16;
    p[3] = v >> 24;
}

// one INFO sub-chunk: id, size, text + NUL (+ pad byte to an even size)
static size_t putInfo(uint8_t* p, size_t room, const char* id, const char* text) {
    size_t n = strlen(text) + 1;
    size_t padded = (n + 1) & ~(size_t)1;
    if (8 + padded > room) return 0;
    memcpy(p, id, 4);
    put32(p + 4, n);
    memcpy(p + 8, text, n);
    if (padded > n) p[8 + n] = 0;
    return 8 + padded;
}

bool WavWriter::open(fs::FS& fs, const char* path, uint32_t sample_rate, uint16_t channels, uint16_t bits,
                     const char* icrd, const char* icmt) {
    close();
    file_ = fs.open(path, FILE_WRITE);
    if (!file_) return false;
    sample_rate_ = sample_rate;
    channels_ = channels;
    bits_ = bits;
    data_bytes_ = 0;
    info_len_ = 0;
    if ((icrd && *icrd) || (icmt && *icmt)) {
        size_t k = 12;  // "LIST" size "INFO"
        if (icrd && *icrd) k += putInfo(info_ + k, sizeof(info_) - k, "ICRD", icrd);
        if (icmt && *icmt) k += putInfo(info_ + k, sizeof(info_) - k, "ICMT", icmt);
        if (k > 12) {
            memcpy(info_, "LIST", 4);
            put32(info_ + 4, k - 8);
            memcpy(info_ + 8, "INFO", 4);
            info_len_ = k;
        }
    }
    writeHeader();
    return true;
}

void WavWriter::writeHeader() {
    uint8_t h[36];
    uint16_t block = channels_ * (bits_ / 8);
    memcpy(h + 0, "RIFF", 4);
    put32(h + 4, 36 + info_len_ + data_bytes_);
    memcpy(h + 8, "WAVE", 4);
    memcpy(h + 12, "fmt ", 4);
    put32(h + 16, 16);
    put16(h + 20, 1);  // PCM
    put16(h + 22, channels_);
    put32(h + 24, sample_rate_);
    put32(h + 28, sample_rate_ * block);
    put16(h + 32, block);
    put16(h + 34, bits_);
    uint8_t d[8];
    memcpy(d, "data", 4);
    put32(d + 4, data_bytes_);
    file_.seek(0);
    file_.write(h, sizeof(h));
    if (info_len_) file_.write(info_, info_len_);
    file_.write(d, sizeof(d));
}

size_t WavWriter::write(const uint8_t* data, size_t bytes) {
    if (!file_) return 0;
    size_t n = file_.write(data, bytes);
    data_bytes_ += n;
    return n;
}

void WavWriter::updateHeader() {
    if (!file_) return;
    size_t pos = 44 + info_len_ + data_bytes_;
    writeHeader();
    file_.seek(pos);
    file_.flush();
}

void WavWriter::close() {
    if (!file_) return;
    writeHeader();
    file_.close();
}
