#pragma once

#include <stdint.h>

/**
 * @brief Pin configuration for a single BTS7960 / IBT-2 dual half-bridge driver channel.
 */
struct BTS7960ChannelPins {
    int lpwm; // Left PWM pin (Forward)
    int rpwm; // Right PWM pin (Reverse)
    int lis;  // Left current alarm / sense pin
    int ris;  // Right current alarm / sense pin
};

/**
 * @brief Pin and I2C address configuration for the 6-axis IMU sensor (MPU6050/MPU6500).
 */
struct ImuPinConfig {
    int sda;          // I2C SDA pin
    int scl;          // I2C SCL pin
    int int_pin;      // Optional interrupt pin (-1 if not connected)
    uint8_t i2c_addr; // 7-bit I2C address (default 0x68 when AD0=GND)
};

/**
 * @brief Robot motor driver and sensor pin assignment.
 */
struct RobotPinConfig {
    BTS7960ChannelPins ch1_left;
    BTS7960ChannelPins ch2_right;
    ImuPinConfig       imu;
};

// Define variant configurations
#if defined(BOT_VARIANT_C3_SUPERMINI)
    #define CURRENT_BOT_VARIANT_NAME "C3_SUPERMINI"
    static const RobotPinConfig HARDWARE_PINS = {
        // Channel 1 — LEFT (C3 SuperMini: LPWM=GPIO0, RPWM=GPIO1)
        .ch1_left = {
            .lpwm = 0,   // GPIO0 -> LPWM
            .rpwm = 1,   // GPIO1 -> RPWM
            .lis  = -1,  // Not connected
            .ris  = -1   // Not connected
        },
        // Channel 2 — RIGHT (C3 SuperMini: LPWM=GPIO3, RPWM=GPIO4)
        .ch2_right = {
            .lpwm = 3,   // GPIO3 -> LPWM
            .rpwm = 4,   // GPIO4 -> RPWM
            .lis  = -1,  // Not connected
            .ris  = -1   // Not connected
        },
        // IMU (I2C on C3 SuperMini: SDA=GPIO8, SCL=GPIO9)
        .imu = {
            .sda      = 8,
            .scl      = 9,
            .int_pin  = -1,
            .i2c_addr = 0x68
        }
    };
#else
    // Classic ESP32. BTS 1 (under the ESP32) is assumed to drive the left side.
    // Channel field order: LPWM, RPWM, L_IS, R_IS.
    #if defined(BOT_VARIANT_BOT_2)
        #define CURRENT_BOT_VARIANT_NAME "BOT_2"
        static constexpr ImuPinConfig IMU_PINS = {21, 22, -1, 0x68}; // SDA=21, SCL=22
        static constexpr BTS7960ChannelPins BTS1_PINS = {27, 14, 32, 33};
        static constexpr BTS7960ChannelPins BTS2_PINS = {19, 18, 26, 25};
    #else
        #define CURRENT_BOT_VARIANT_NAME "BOT_1"
        static constexpr ImuPinConfig IMU_PINS = {22, 21, -1, 0x68}; // SDA=22, SCL=21
        // Rewire BTS 2 LPWM to GPIO32 before use. Classic ESP32 has no GPIO24.
        static constexpr int BOT1_BTS2_LPWM = 32;
        static constexpr BTS7960ChannelPins BTS1_PINS = {5, 18, 25, 26};
        static constexpr BTS7960ChannelPins BTS2_PINS = {BOT1_BTS2_LPWM, 27, 19, 23};
    #endif

    static constexpr RobotPinConfig HARDWARE_PINS = {
        BTS1_PINS, BTS2_PINS, IMU_PINS
    };
#endif
