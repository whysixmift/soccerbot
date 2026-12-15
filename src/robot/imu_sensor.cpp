#include "robot/imu_sensor.h"
#include "robot/config_robot.h"
#include "common/logging.h"

#include <math.h>
#include <string.h>

#ifdef ARDUINO
#include <Arduino.h>
#include <Wire.h>
#endif

static const char* TAG = "IMU";

// MPU6050 / MPU6500 Register Map
static constexpr uint8_t REG_SMPLRT_DIV   = 0x19;
static constexpr uint8_t REG_CONFIG       = 0x1A;
static constexpr uint8_t REG_GYRO_CONFIG  = 0x1B;
static constexpr uint8_t REG_ACCEL_CONFIG = 0x1C;
static constexpr uint8_t REG_ACCEL_XOUT_H = 0x3B;
static constexpr uint8_t REG_PWR_MGMT_1   = 0x6B;
static constexpr uint8_t REG_WHO_AM_I     = 0x75;

// Scale factors for ±4g accel and ±500 deg/s gyro
static constexpr float ACCEL_LSB_PER_G   = 8192.0f;
static constexpr float GYRO_LSB_PER_DPS  = 65.5f;
static constexpr float RAD_TO_DEG_F      = 57.2957795f;

ImuSensor::ImuSensor()
    : _available(false),
      _who_am_i(0),
      _gyro_bias_x(0.0f),
      _gyro_bias_y(0.0f),
      _gyro_bias_z(0.0f),
      _last_poll_ms(0),
      _last_integ_ms(0) {
    memset(&_pins, 0, sizeof(_pins));
    _pins.sda = -1;
    _pins.scl = -1;
    _pins.int_pin = -1;
    _pins.i2c_addr = 0x68;
    memset(&_data, 0, sizeof(_data));
}

bool ImuSensor::init(const ImuPinConfig& pins, uint32_t i2c_freq_hz) {
    _error = "init";
    _pins = pins;
    _available = false;
    _who_am_i = 0;
    memset(&_data, 0, sizeof(_data));

    if (_pins.sda < 0 || _pins.scl < 0) {
        LOG_WARN(TAG, "Invalid I2C pins (SDA=%d, SCL=%d); IMU disabled.", _pins.sda, _pins.scl);
        return false;
    }

#ifdef ARDUINO
    if (_pins.int_pin >= 0) {
        pinMode(_pins.int_pin, INPUT);
    }

    if (!Wire.begin(_pins.sda, _pins.scl, i2c_freq_hz)) {
        LOG_ERROR(TAG, "I2C initialization failed.");
        return false;
    }
    Wire.setTimeOut(20);

    uint8_t who = 0;
    auto findMpu = [&]() {
        for (int i = 0; i < 2; ++i) {
            _pins.i2c_addr = pins.i2c_addr ^ i; // AD0 selects 0x68 or 0x69
            if (!readRegisters(REG_WHO_AM_I, &who, 1)) continue;
            // MPU6050, MPU6500, MPU9250, MPU9255 and MPU6515 respectively.
            if (who == 0x68 || who == 0x70 || who == 0x71 || who == 0x73 || who == 0x74)
                return true;
            LOG_WARN(TAG, "Unsupported WHO_AM_I=0x%02X at 0x%02X", who, _pins.i2c_addr);
        }
        return false;
    };
    bool found = findMpu();
    if (!found && i2c_freq_hz > 100000 && Wire.setClock(100000)) {
        LOG_WARN(TAG, "Retrying 0x68 and 0x69 at 100 kHz.");
        found = findMpu();
    }
    // Only during startup, with motors idle. Avoid a full scan on a stuck bus.
    for (int attempt = 0; !found && attempt < 3; ++attempt) {
        Wire.end();
        delay(100);
        if (!Wire.begin(pins.sda, pins.scl, 100000)) continue;
        Wire.setTimeOut(20);
        found = findMpu();
    }
    if (!found) {
        _error = !digitalRead(pins.sda) ? "sda" : !digitalRead(pins.scl) ? "scl" :
                 who ? "id" : "offline";
        LOG_WARN(TAG, "IMU failure: %s (SDA GPIO%d, SCL GPIO%d)", _error, pins.sda, pins.scl);
        return false;
    }
    _who_am_i = who;

    // Wake up device and select PLL with X-axis gyro reference
    if (!writeRegister(REG_PWR_MGMT_1, 0x01)) {
        LOG_ERROR(TAG, "Failed to wake IMU.");
        return false;
    }
    delay(50);

    // Configure 1 kHz / (1 + 4) = 200 Hz internal sample rate, DLPF ~44 Hz
    bool ok = true;
    ok &= writeRegister(REG_SMPLRT_DIV, 0x04);
    ok &= writeRegister(REG_CONFIG, 0x03);
    ok &= writeRegister(REG_GYRO_CONFIG, 0x08);  // ±500 deg/s
    ok &= writeRegister(REG_ACCEL_CONFIG, 0x08); // ±4 g
    if (!ok) {
        LOG_ERROR(TAG, "Failed to configure IMU registers.");
        return false;
    }

    _available = true;
    LOG_INFO(TAG, "IMU detected (WHO_AM_I=0x%02X, Addr=0x%02X, SDA=GPIO%d, SCL=GPIO%d). Calibrating...",
             _who_am_i, _pins.i2c_addr, _pins.sda, _pins.scl);

    _available = calibrate(IMU_CALIBRATION_SAMPLES);
    _error = _available ? "ok" : "cal";
    return _available;
#else
    return false;
#endif
}

bool ImuSensor::calibrate(uint16_t samples) {
    if (!_available || samples == 0) {
        return false;
    }

#ifdef ARDUINO
    double sum_gx = 0.0;
    double sum_gy = 0.0;
    double sum_gz = 0.0;
    double sum_ax = 0.0;
    double sum_ay = 0.0;
    double sum_az = 0.0;
    uint16_t valid_count = 0;

    for (uint16_t i = 0; i < samples; i++) {
        int16_t ax, ay, az, temp, gx, gy, gz;
        if (readRawSample(ax, ay, az, temp, gx, gy, gz)) {
            sum_gx += (double)gx / GYRO_LSB_PER_DPS;
            sum_gy += (double)gy / GYRO_LSB_PER_DPS;
            sum_gz += (double)gz / GYRO_LSB_PER_DPS;
            sum_ax += (double)ax / ACCEL_LSB_PER_G;
            sum_ay += (double)ay / ACCEL_LSB_PER_G;
            sum_az += (double)az / ACCEL_LSB_PER_G;
            valid_count++;
        }
        delay(2);
    }

    if (valid_count == 0) {
        LOG_WARN(TAG, "IMU calibration failed: no valid samples.");
        return false;
    }

    _gyro_bias_x = (float)(sum_gx / valid_count);
    _gyro_bias_y = (float)(sum_gy / valid_count);
    _gyro_bias_z = (float)(sum_gz / valid_count);

    float avg_ax = (float)(sum_ax / valid_count);
    float avg_ay = (float)(sum_ay / valid_count);
    float avg_az = (float)(sum_az / valid_count);

    _data.roll  = atan2f(avg_ay, avg_az) * RAD_TO_DEG_F;
    _data.pitch = atan2f(-avg_ax, sqrtf(avg_ay * avg_ay + avg_az * avg_az)) * RAD_TO_DEG_F;
    _data.yaw   = 0.0f;

    uint32_t now = millis();
    _last_poll_ms = now;
    _last_integ_ms = now;

    LOG_INFO(TAG, "IMU calibrated (%u samples) | Bias (dps): X=%.2f Y=%.2f Z=%.2f",
             valid_count, _gyro_bias_x, _gyro_bias_y, _gyro_bias_z);
    return true;
#else
    (void)samples;
    return false;
#endif
}

void ImuSensor::resetYaw() {
    _data.yaw = 0.0f;
}

void ImuSensor::update(uint32_t now_ms) {
    if (!_available) {
        return;
    }

    if (now_ms - _last_poll_ms < IMU_UPDATE_INTERVAL_MS) {
        return;
    }
    _last_poll_ms = now_ms;

    int16_t raw_ax, raw_ay, raw_az, raw_temp, raw_gx, raw_gy, raw_gz;
    if (!readRawSample(raw_ax, raw_ay, raw_az, raw_temp, raw_gx, raw_gy, raw_gz)) {
        _data.valid = false;
        return;
    }

    _data.accel_x = (float)raw_ax / ACCEL_LSB_PER_G;
    _data.accel_y = (float)raw_ay / ACCEL_LSB_PER_G;
    _data.accel_z = (float)raw_az / ACCEL_LSB_PER_G;
    _data.temp_c  = ((float)raw_temp / 340.0f) + 36.53f;

    _data.gyro_x = ((float)raw_gx / GYRO_LSB_PER_DPS) - _gyro_bias_x;
    _data.gyro_y = ((float)raw_gy / GYRO_LSB_PER_DPS) - _gyro_bias_y;
    float gz_dps = ((float)raw_gz / GYRO_LSB_PER_DPS) - _gyro_bias_z;
    if (fabsf(gz_dps) < IMU_GYRO_DEADBAND_DPS) {
        gz_dps = 0.0f;
    }
    _data.gyro_z = gz_dps;

    uint32_t dt_ms = now_ms - _last_integ_ms;
    _last_integ_ms = now_ms;
    if (dt_ms > 0 && dt_ms <= 200) {
        float dt_sec = (float)dt_ms * 0.001f;

        float accel_roll  = atan2f(_data.accel_y, _data.accel_z) * RAD_TO_DEG_F;
        float accel_pitch = atan2f(-_data.accel_x,
                                   sqrtf(_data.accel_y * _data.accel_y + _data.accel_z * _data.accel_z)) * RAD_TO_DEG_F;

        const float alpha = IMU_COMPLEMENTARY_ALPHA;
        _data.roll  = alpha * (_data.roll  + _data.gyro_x * dt_sec) + (1.0f - alpha) * accel_roll;
        _data.pitch = alpha * (_data.pitch + _data.gyro_y * dt_sec) + (1.0f - alpha) * accel_pitch;
        _data.yaw   = wrapAngle180(_data.yaw + _data.gyro_z * dt_sec);
    }

    _data.last_update_ms = now_ms;
    _data.valid = true;
}

bool ImuSensor::writeRegister(uint8_t reg, uint8_t value) {
#ifdef ARDUINO
    Wire.beginTransmission(_pins.i2c_addr);
    Wire.write(reg);
    Wire.write(value);
    return (Wire.endTransmission() == 0);
#else
    (void)reg;
    (void)value;
    return false;
#endif
}

bool ImuSensor::readRegisters(uint8_t start_reg, uint8_t* buffer, size_t len) {
#ifdef ARDUINO
    Wire.beginTransmission(_pins.i2c_addr);
    Wire.write(start_reg);
    if (Wire.endTransmission(false) != 0) {
        return false;
    }

    size_t received = Wire.requestFrom((int)_pins.i2c_addr, (int)len, (int)true);
    if (received != len) {
        return false;
    }

    for (size_t i = 0; i < len; i++) {
        buffer[i] = (uint8_t)Wire.read();
    }
    return true;
#else
    (void)start_reg;
    (void)buffer;
    (void)len;
    return false;
#endif
}

bool ImuSensor::readRawSample(int16_t& ax, int16_t& ay, int16_t& az,
                              int16_t& temp,
                              int16_t& gx, int16_t& gy, int16_t& gz) {
    uint8_t buf[14];
    if (!readRegisters(REG_ACCEL_XOUT_H, buf, sizeof(buf))) {
        return false;
    }

    ax   = (int16_t)((buf[0] << 8) | buf[1]);
    ay   = (int16_t)((buf[2] << 8) | buf[3]);
    az   = (int16_t)((buf[4] << 8) | buf[5]);
    temp = (int16_t)((buf[6] << 8) | buf[7]);
    gx   = (int16_t)((buf[8] << 8) | buf[9]);
    gy   = (int16_t)((buf[10] << 8) | buf[11]);
    gz   = (int16_t)((buf[12] << 8) | buf[13]);
    return true;
}

float ImuSensor::wrapAngle180(float angle_deg) {
    while (angle_deg > 180.0f)  angle_deg -= 360.0f;
    while (angle_deg < -180.0f) angle_deg += 360.0f;
    return angle_deg;
}
