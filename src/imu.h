#pragma once
// IMU: M5Stack 6-Axis IMU Unit (MPU6886) on the ES7210 I2C bus (Wire, begun by capture::begin()).
// Used to measure the tilt of the array (level). The chip sleeps between measurements.

#include <stdint.h>
#include <time.h>

namespace imu {

struct Result {
    bool ok = false;
    float ax = 0, ay = 0, az = 0;   // g, averaged
    float pitch = 0, roll = 0;      // degrees: roll = rotation about X, pitch = about Y
    float tilt = 0;                 // angle between the Z axis and the vertical, degrees
    float temp = 0;                 // chip temperature, deg C
    time_t t = 0;                   // time of the measurement (0: clock not set)
};

bool begin();                       // false: no MPU6886 at IMU_I2C_ADDR
bool present();
bool measure(Result& r, int samples);  // wakes the chip, averages `samples` readings (~2 ms each)

}  // namespace imu
