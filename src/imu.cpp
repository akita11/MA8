#include "imu.h"

#include <Arduino.h>
#include <Wire.h>
#include <math.h>

#include "config.h"
#include "log.h"

namespace imu {

// MPU6886 registers
static constexpr uint8_t SMPLRT_DIV = 0x19, CONFIG = 0x1A, GYRO_CONFIG = 0x1B, ACCEL_CONFIG = 0x1C,
                         ACCEL_CONFIG2 = 0x1D, ACCEL_XOUT_H = 0x3B, PWR_MGMT_1 = 0x6B, PWR_MGMT_2 = 0x6C,
                         WHO_AM_I = 0x75;
static constexpr uint8_t kWhoAmI = 0x19;
static bool s_present = false;

static bool wr(uint8_t reg, uint8_t v) {
    Wire.beginTransmission(IMU_I2C_ADDR);
    Wire.write(reg);
    Wire.write(v);
    return Wire.endTransmission() == 0;
}

static bool rd(uint8_t reg, uint8_t* buf, size_t n) {
    Wire.beginTransmission(IMU_I2C_ADDR);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom((uint8_t)IMU_I2C_ADDR, (uint8_t)n) != n) return false;
    for (size_t i = 0; i < n; i++) buf[i] = Wire.read();
    return true;
}

static void sleepChip() { wr(PWR_MGMT_1, 0x40); }  // SLEEP

bool begin() {
    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, I2C_FREQ_HZ);  // already begun by capture: no change
    uint8_t id = 0;
    if (!rd(WHO_AM_I, &id, 1)) {
        logf("IMU: no answer at 0x%02X", IMU_I2C_ADDR);
        s_present = false;
        return false;
    }
    if (id != kWhoAmI) logf("IMU: WHO_AM_I 0x%02X (MPU6886: 0x%02X), used anyway", id, kWhoAmI);
    wr(PWR_MGMT_1, 0x80);  // reset
    delay(20);
    wr(PWR_MGMT_1, 0x01);  // clock: auto
    delay(10);
    wr(PWR_MGMT_2, 0x07);       // accelerometer on, gyro off (not used)
    wr(ACCEL_CONFIG, 0x00);     // +-2 g
    wr(ACCEL_CONFIG2, 0x03);    // accel DLPF 44.8 Hz
    wr(CONFIG, 0x03);
    wr(GYRO_CONFIG, 0x18);
    wr(SMPLRT_DIV, 0x01);       // 500 Hz
    sleepChip();
    s_present = true;
    logf("IMU: MPU6886 at 0x%02X (WHO_AM_I 0x%02X)", IMU_I2C_ADDR, id);
    return true;
}

bool present() { return s_present; }

bool measure(Result& r, int samples) {
    r.ok = false;
    if (!s_present && !begin()) return false;
    if (!wr(PWR_MGMT_1, 0x01)) return false;  // wake
    delay(30);                                 // accelerometer start-up + filter settling
    double sx = 0, sy = 0, sz = 0, st = 0;
    int n = 0;
    for (int i = 0; i < samples; i++) {
        uint8_t b[8];  // ACCEL_X/Y/Z, TEMP (big endian)
        if (!rd(ACCEL_XOUT_H, b, sizeof(b))) continue;
        sx += (int16_t)(b[0] << 8 | b[1]);
        sy += (int16_t)(b[2] << 8 | b[3]);
        sz += (int16_t)(b[4] << 8 | b[5]);
        st += (int16_t)(b[6] << 8 | b[7]);
        n++;
        delay(2);
    }
    sleepChip();
    if (n == 0) return false;
    const float lsb_g = 16384.0f;  // +-2 g
    r.ax = (float)(sx / n / lsb_g);
    r.ay = (float)(sy / n / lsb_g);
    r.az = (float)(sz / n / lsb_g);
    r.temp = (float)(st / n / 326.8 + 25.0);
    const float rad = 180.0f / (float)M_PI;
    r.roll = atan2f(r.ay, r.az) * rad;
    r.pitch = atan2f(-r.ax, sqrtf(r.ay * r.ay + r.az * r.az)) * rad;
    float g = sqrtf(r.ax * r.ax + r.ay * r.ay + r.az * r.az);
    r.tilt = g > 0.1f ? acosf(fminf(1.0f, fabsf(r.az) / g)) * rad : 0;
    time_t now = time(nullptr);
    r.t = now > 1704067200 ? now : 0;
    r.ok = true;
    return true;
}

}  // namespace imu
