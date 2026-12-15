#pragma once

#include "common/config_common.h"
#include "robot/hardware_pins.h"

// ==============================================================================
// ROBOT FIRMWARE CONFIGURATION (DUALSHOCK 4 + BLUEPAD32)
// ==============================================================================

#ifndef ROBOT_ID
#if defined(BOT_VARIANT_BOT_2)
#define ROBOT_ID 2
#else
#define ROBOT_ID 1
#endif
#endif

// Controller Watchdog Timeout (ms)
// If no controller update is received within this time, motors immediately stop.
// 350ms provides resilience against 2.4GHz RF packet drops while ensuring rapid safety cutoff
#ifndef CONTROLLER_TIMEOUT_MS
#define CONTROLLER_TIMEOUT_MS   350
#endif

// Optional Target DualShock 4 Controller Bluetooth MAC Allow-list
// If defined, the robot will reject any controller whose MAC does not match.
// Example: #define ALLOWED_CONTROLLER_MAC { 0x1C, 0xA0, 0xB8, 0x12, 0x34, 0x56 }
// If left undefined, the robot will accept the first paired DualShock 4 controller.
// #define ALLOWED_CONTROLLER_MAC { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 }

// Motor PWM Parameters (LEDC)
#define MOTOR_PWM_FREQ_HZ       20000   // 20 kHz ultrasonic frequency (prevents audible whine)
#define MOTOR_PWM_RESOLUTION_BITS 10     // 10-bit resolution (duty: 0 to 1023)
#define MOTOR_PWM_MAX_DUTY      ((1 << MOTOR_PWM_RESOLUTION_BITS) - 1) // 1023

// Motor Speed Limits (-1000 to +1000 range)
#define MOTOR_MAX_ALLOWED_SPEED 1000    // Top speed limit (1000 = 100%)

// Acceleration & Deceleration Slew Rate Limiter (Speed units per second)
// Eliminates jerky movements ("kaku"), wheel slip, and inductive back-EMF spikes
#define MOTOR_ACCEL_RAMP_RATE   1000    // Smooth acceleration (0 to 280 in ~280ms)
#define MOTOR_DECEL_RAMP_RATE   1600    // Smooth braking (280 to 0 in ~175ms)

// Kinematics and Joystick Deadzones (Tuned for responsive, smooth micro-control)
#define JOYSTICK_DEADZONE       70      // 7% deadzone: suppresses stick drift at center
#define JOYSTICK_EXPO_PERCENT   40      // 40% exponential curve: gentle micro-aiming near center

// Speed and Sensitivity Scaling (0 to 1000 range)
#define LINEAR_SPEED_SCALE      280     // 28% cruising speed: controllable and smooth for soccer bot
#define TURN_SPEED_SCALE        150     // 15% smooth turning speed: gentle, anti-twitch
#define BOOST_LINEAR_SPEED_SCALE 650    // 65% power when R2 / Boost is pulled
#define BOOST_TURN_SPEED_SCALE   300    // 30% max turning speed in Boost mode


// Axis Inversions (Standard reference frame: Stick UP = +1000, Stick RIGHT = +1000)
#define INVERT_AXIS_LX          true    // Invert Left Stick X
#define INVERT_AXIS_LY          true    // Invert Left Stick Y (stick forward = robot forward)
#define INVERT_AXIS_RX          true    // Invert Right Stick X (stick right = turn right)

// Motor Channel Inversions (Physical orientation calibration)
// In a 2-wheel differential chassis, motors face opposite directions.
// Setting CH1 (Left) = true and CH2 (Right) = false aligns forward rotation with forward joystick.
#ifndef INVERT_CH1_LEFT
#define INVERT_CH1_LEFT         true
#endif

#ifndef INVERT_CH2_RIGHT
#define INVERT_CH2_RIGHT        false
#endif

// Mecanum Individual Wheel Inversions (if used in 4-wheel kinematics)
#define INVERT_WHEEL_FL         false
#define INVERT_WHEEL_FR         false
#define INVERT_WHEEL_RL         false
#define INVERT_WHEEL_RR         false

// Motor Diagnostic Test Mode (Disabled by default for safety)
#define MOTOR_TEST_ON_BOOT      false   // MUST be false for safety
#define MOTOR_TEST_SAFE_DUTY    200     // ~20% PWM for bench testing
#define MOTOR_TEST_STEP_MS      1000    // 1 second per phase

// IMU Configuration (MPU6050 / MPU6500 over Hardware I2C)
#define IMU_ENABLED             true    // Enable IMU initialization & telemetry
#define IMU_I2C_FREQ_HZ         400000  // 400 kHz Fast I2C
#define IMU_UPDATE_INTERVAL_MS  10      // 100 Hz sensor polling rate
#define IMU_CALIBRATION_SAMPLES 200     // Stationary gyro bias samples at boot
#define IMU_GYRO_DEADBAND_DPS   0.6f    // Suppress micro-drift below 0.6 deg/s
#define IMU_COMPLEMENTARY_ALPHA 0.98f   // Complementary filter weight (gyro vs accel)

// Optional IMU Yaw-Rate Damping Assist (stabilizes straight driving)
#define IMU_YAW_ASSIST_ENABLED  false   // Set true after verifying IMU orientation
#define IMU_YAW_ASSIST_KP       8.0f    // Proportional yaw-rate damping gain
#define IMU_YAW_ASSIST_MAX      150     // Max steering correction (-1000..+1000 scale)

