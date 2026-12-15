#pragma once

#include <stddef.h>

#include <stdint.h>
#include <stdbool.h>
#include "robot/hardware_pins.h"

/**
 * @brief Filtered 6-axis IMU telemetry and orientation estimate.
 */
struct ImuData {
    float accel_x;          // Acceleration X (g)
    float accel_y;          // Acceleration Y (g)
    float accel_z;          // Acceleration Z (g)
    float gyro_x;           // Angular rate X (deg/s, bias-compensated)
    float gyro_y;           // Angular rate Y (deg/s, bias-compensated)
    float gyro_z;           // Angular rate Z (deg/s, bias-compensated)
    float roll;             // Estimated roll angle (deg)
    float pitch;            // Estimated pitch angle (deg)
    float yaw;              // Integrated yaw angle (deg, wrapped [-180, +180])
    float temp_c;           // Sensor die temperature (deg C)
    uint32_t last_update_ms;
    bool valid;
};

/**
 * @brief Dependency-free I2C driver for MPU6050 / MPU6500 6-axis IMU sensors.
 *
 * Uses Arduino Wire (I2C) directly and degrades gracefully if no IMU is attached.
 */
class ImuSensor {
public:
    ImuSensor();

    /**
     * @brief Initializes I2C bus, probes WHO_AM_I, configures sensor ranges,
     *        and runs stationary gyro bias calibration.
     *
     * @param pins I2C pin and address configuration.
     * @param i2c_freq_hz I2C clock frequency (e.g. 400000 Hz).
     * @return true if a supported IMU responded and initialized; false otherwise.
     */
    bool init(const ImuPinConfig& pins, uint32_t i2c_freq_hz = 400000);

    /**
     * @brief Samples stationary gyroscope bias and resets orientation angles.
     *        Robot must remain still while calibrating.
     */
    bool calibrate(uint16_t samples = 200);

    /**
     * @brief Polls IMU registers at the configured interval and updates orientation.
     */
    void update(uint32_t now_ms);

    /**
     * @brief Resets the integrated yaw heading to 0 degrees.
     */
    void resetYaw();

    const char* error() const { return _error; }
    bool isAvailable() const { return _available; }
    uint8_t getWhoAmI() const { return _who_am_i; }
    const ImuData& getData() const { return _data; }

private:
    bool writeRegister(uint8_t reg, uint8_t value);
    bool readRegisters(uint8_t start_reg, uint8_t* buffer, size_t len);
    bool readRawSample(int16_t& ax, int16_t& ay, int16_t& az,
                       int16_t& temp,
                       int16_t& gx, int16_t& gy, int16_t& gz);
    static float wrapAngle180(float angle_deg);

    const char* _error = "offline";
    ImuPinConfig _pins;
    ImuData      _data;
    bool         _available;
    uint8_t      _who_am_i;
    float        _gyro_bias_x;
    float        _gyro_bias_y;
    float        _gyro_bias_z;
    uint32_t     _last_poll_ms;
    uint32_t     _last_integ_ms;
};
