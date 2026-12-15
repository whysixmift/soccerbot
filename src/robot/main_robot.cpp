#ifdef TARGET_ROBOT

#include <Arduino.h>
#include "robot/phone.h"
#include "common/logging.h"
#include "common/protocol.h"
#include "robot/config_robot.h"
#include "robot/hardware_pins.h"
#include "robot/motor_controller.h"
#include "robot/kinematics.h"
#include "robot/failsafe.h"
#include "robot/imu_sensor.h"

#include "robot/bluepad32_receiver.h"

static const char* TAG = "ROBOT_MAIN";

// Core subsystems
static MotorController    s_motor_ctrl;
static FailsafeManager    s_failsafe;
static Bluepad32Receiver  s_rx;
static ImuSensor          s_imu;
static KinematicsConfig   s_kinematics_cfg;
static bool               s_prev_cal_btn = false;

#if defined(CONFIG_IDF_TARGET_ESP32C3) || defined(BOT_VARIANT_BOT_2) || defined(BOT_VARIANT_C3_SUPERMINI)
#define RECEIVER_TYPE_NAME "Bluetooth BLE Gamepad Host (Bluepad32 BLE)"
#else
#define RECEIVER_TYPE_NAME "Bluetooth Classic Gamepad Host (DualShock 4)"
#endif


// Periodic telemetry timer
static uint32_t s_last_telemetry_time = 0;

static void printBanner() {
    LOG_INFO(TAG, "==================================================");
    LOG_INFO(TAG, "  MINI SOCCER ROBOT - MULTI-CONTROLLER FIRMWARE   ");
    LOG_INFO(TAG, "==================================================");
    LOG_INFO(TAG, " Bot Variant   : %s", CURRENT_BOT_VARIANT_NAME);
    LOG_INFO(TAG, " Robot ID      : %d", ROBOT_ID);
    LOG_INFO(TAG, " Control Mode  : %s", RECEIVER_TYPE_NAME);
    LOG_INFO(TAG, " Safe Timeout  : %d ms", CONTROLLER_TIMEOUT_MS);
    LOG_INFO(TAG, " PWM Freq/Res  : %d Hz, %d bits", MOTOR_PWM_FREQ_HZ, MOTOR_PWM_RESOLUTION_BITS);
    LOG_INFO(TAG, " Max Speed     : %d / 1000", MOTOR_MAX_ALLOWED_SPEED);
    LOG_INFO(TAG, " Hardware Map  : BTS7960 %s", CURRENT_BOT_VARIANT_NAME);
    LOG_INFO(TAG, " Ch1 (Left)    : LPWM=GPIO%d, RPWM=GPIO%d, L_IS=%d, R_IS=%d",
             HARDWARE_PINS.ch1_left.lpwm, HARDWARE_PINS.ch1_left.rpwm,
             HARDWARE_PINS.ch1_left.lis, HARDWARE_PINS.ch1_left.ris);
    LOG_INFO(TAG, " Ch2 (Right)   : LPWM=GPIO%d, RPWM=GPIO%d, L_IS=%d, R_IS=%d",
             HARDWARE_PINS.ch2_right.lpwm, HARDWARE_PINS.ch2_right.rpwm,
             HARDWARE_PINS.ch2_right.lis, HARDWARE_PINS.ch2_right.ris);
    LOG_INFO(TAG, " IMU (I2C)     : SDA=GPIO%d, SCL=GPIO%d, Addr=0x%02X",
             HARDWARE_PINS.imu.sda, HARDWARE_PINS.imu.scl, HARDWARE_PINS.imu.i2c_addr);
    LOG_INFO(TAG, "==================================================");
}

static void handleSerialCommands() {
    for (int budget = 32; budget > 0 && Serial.available() > 0; --budget) {
        char c = (char)Serial.read();
        if (s_motor_ctrl.isMotorTestRunning() && c != 'x' && c != 'X') continue;
        if (Phone::driving() && c != 'x' && c != 'X') continue;
        switch (c) {
            case '1':
            case '2':
            case '3':
            case 't':
            case 'T':
                if (s_rx.isConnected() || s_failsafe.getState() != STATE_WAITING_FOR_CONTROLLER) {
                    LOG_WARN(TAG, "Test blocked. Disconnect gamepad and check E-stop.");
                    break;
                }
                s_motor_ctrl.startMotorTest(c == 'T' ? 't' : c, millis());
                break;
            case 'x':
            case 'X':
                LOG_INFO(TAG, "Serial command: Emergency Stop");
                s_motor_ctrl.stopMotorTest();
                s_failsafe.triggerEmergencyStop();
                break;
            case 'c':
            case 'C':
                LOG_INFO(TAG, "Serial command: Clear Emergency Stop");
                s_failsafe.clearEmergencyStop();
                break;
            case 'f':
            case 'F':
#if !defined(BOT_VARIANT_C3_SUPERMINI)
                LOG_WARN(TAG, "Serial command: Forget Bluetooth Keys (Factory Reset)");
                s_rx.forgetBluetoothKeys();
#endif
                break;
            case 's':
            case 'S': {
                LOG_INFO(TAG, "--- Detailed Status ---");
                LOG_INFO(TAG, " State: %s, Gamepad Connected: %s, Failsafe Triggers: %lu",
                         s_failsafe.getStateString(),
                         s_rx.isConnected() ? "YES" : "NO",
                         (unsigned long)s_failsafe.getFailsafeCount());
                LOG_INFO(TAG, " Motor Ch1 Speed: %d, Ch2 Speed: %d",
                         s_motor_ctrl.getCh1Speed(), s_motor_ctrl.getCh2Speed());
                if (s_imu.isAvailable()) {
                    const ImuData& imu = s_imu.getData();
                    LOG_INFO(TAG, " IMU (0x%02X): Roll=%.1f Pitch=%.1f Yaw=%.1f deg | Gz=%.1f dps",
                             s_imu.getWhoAmI(), imu.roll, imu.pitch, imu.yaw, imu.gyro_z);
                } else {
                    LOG_INFO(TAG, " IMU: Not available");
                }
                break;
            }
            case 'i':
            case 'I':
                if (s_imu.isAvailable()) {
                    LOG_INFO(TAG, "Serial command: Calibrating IMU & resetting Yaw...");
                    s_imu.calibrate(IMU_CALIBRATION_SAMPLES);
                } else {
                    LOG_WARN(TAG, "Serial command: IMU not available.");
                }
                break;
            case 'h':
            case '?':
                LOG_INFO(TAG, "Commands: [1]=Left [2]=Right [3]=Both [t]=Sequence, [x]=E-Stop, [c]=Clear E-Stop, [i]=Calibrate IMU, [f]=Forget BT Keys, [s]=Status, [h]=Help");
                break;
            default:
                break;
        }
    }
}

void setup() {
    // 1. Initialize Serial communication for telemetry (UART0 on standard pins)
    // GPIO16/GPIO17 are strictly reserved for motor control and NEVER assigned to UART
    Serial.begin(115200);
    delay(200);

    printBanner();

    // 2. Initialize Kinematics configuration
    s_kinematics_cfg.deadzone     = JOYSTICK_DEADZONE;
    s_kinematics_cfg.linear_scale = LINEAR_SPEED_SCALE;
    s_kinematics_cfg.turn_scale   = TURN_SPEED_SCALE;
    s_kinematics_cfg.expo_percent = JOYSTICK_EXPO_PERCENT;
    s_kinematics_cfg.invert_lx    = INVERT_AXIS_LX;
    s_kinematics_cfg.invert_ly    = INVERT_AXIS_LY;
    s_kinematics_cfg.invert_rx    = INVERT_AXIS_RX;
    s_kinematics_cfg.invert_fl    = INVERT_WHEEL_FL;
    s_kinematics_cfg.invert_fr    = INVERT_WHEEL_FR;
    s_kinematics_cfg.invert_rl    = INVERT_WHEEL_RL;
    s_kinematics_cfg.invert_rr    = INVERT_WHEEL_RR;
    s_kinematics_cfg.invert_ch1   = false;
    s_kinematics_cfg.invert_ch2   = false;

    // 3. Initialize Motor Controller (Guaranteed safe 0 RPM boot & hardware polarity alignment)
    bool motor_ok = s_motor_ctrl.init(HARDWARE_PINS,
                                     INVERT_CH1_LEFT,
                                     INVERT_CH2_RIGHT,
                                     MOTOR_MAX_ALLOWED_SPEED,
                                     MOTOR_ACCEL_RAMP_RATE,
                                     MOTOR_DECEL_RAMP_RATE);
    if (!motor_ok) {
        LOG_ERROR(TAG, "CRITICAL: Motor initialization failed! Halting.");
        while (1) { delay(1000); }
    }

    // 4. Initialize Failsafe Watchdog Manager
    s_failsafe.init(&s_motor_ctrl, CONTROLLER_TIMEOUT_MS);

    // 5. Initialize IMU Sensor (graceful fallback if not connected)
#if IMU_ENABLED
    if (!s_imu.init(HARDWARE_PINS.imu, IMU_I2C_FREQ_HZ)) {
        LOG_WARN(TAG, "IMU not detected; continuing without IMU stabilization.");
    }
#endif

    // 6. Initialize Wireless Controller Host (Dabble BLE for C3 or Bluepad32 DS4 for Classic)
    bool rx_ok = s_rx.init(&s_failsafe);
    if (!rx_ok) {
        LOG_ERROR(TAG, "CRITICAL: Controller receiver initialization failed! Halting.");
        while (1) { delay(1000); }
    }

    Phone::begin();
    LOG_INFO(TAG, "Robot initialized successfully. Standing by for %s connection...", RECEIVER_TYPE_NAME);
}

void loop() {
    uint32_t now = millis();

    // 1. Process bench test serial commands
    handleSerialCommands();

    // 2. Poll IMU sensor (100 Hz internal rate limit)
    s_imu.update(now);

    // 3. Poll Bluetooth / BLE stack for controller updates
    s_rx.update(now);

    // 4. Evaluate safety watchdog / failsafe state machine
    Phone::update(s_motor_ctrl, s_failsafe, s_imu, s_rx.isConnected());
    now = millis();
    s_failsafe.checkTimeout(now);

    // 5. Update motor outputs & smooth ramping
    if (s_motor_ctrl.isMotorTestRunning()) {
        if (s_rx.isConnected() || s_failsafe.getState() != STATE_WAITING_FOR_CONTROLLER) {
            s_motor_ctrl.stopMotorTest();
            s_failsafe.triggerEmergencyStop();
        } else {
            s_motor_ctrl.updateMotorTest(millis());
        }
    } else if (Phone::driving() && s_failsafe.isActive()) {
        s_motor_ctrl.update(now);
    } else if (s_failsafe.isActive() && s_rx.isConnected()) {
        GamepadData data;
        if (s_rx.getLatestInput(&data) && data.connected) {
            // Reset IMU yaw heading on rising edge of BTN_CALIBRATE
            bool cal_pressed = (data.buttons & BTN_CALIBRATE) != 0;
            if (cal_pressed && !s_prev_cal_btn && s_imu.isAvailable()) {
                s_imu.resetYaw();
                LOG_INFO(TAG, "IMU Yaw reset to 0.0 deg via controller button.");
            }
            s_prev_cal_btn = cal_pressed;

            // Full power boost via R2 trigger (analog throttle 0..255) or Square button
            if (data.kick > 10) {
                // Progressive full throttle boost on R2 squeeze up to BOOST_LINEAR_SPEED_SCALE
                int32_t r2_factor = (int32_t)data.kick;
                s_kinematics_cfg.linear_scale = (int16_t)(LINEAR_SPEED_SCALE + ((BOOST_LINEAR_SPEED_SCALE - LINEAR_SPEED_SCALE) * r2_factor) / 255);
                s_kinematics_cfg.turn_scale   = (int16_t)(TURN_SPEED_SCALE + ((BOOST_TURN_SPEED_SCALE - TURN_SPEED_SCALE) * r2_factor) / 255);
            } else if (data.buttons & BTN_BOOST_MODE) {
                // Instant full power boost on Square/Triangle button
                s_kinematics_cfg.linear_scale = BOOST_LINEAR_SPEED_SCALE;
                s_kinematics_cfg.turn_scale   = BOOST_TURN_SPEED_SCALE;
            } else {
                // Standard smooth cruising speed
                s_kinematics_cfg.linear_scale = LINEAR_SPEED_SCALE;
                s_kinematics_cfg.turn_scale   = TURN_SPEED_SCALE;
            }

            int16_t cmd_rx = data.rx;
#if IMU_YAW_ASSIST_ENABLED
            if (s_imu.isAvailable() && s_imu.getData().valid &&
                abs(data.rx) < JOYSTICK_DEADZONE && abs(data.ly) >= JOYSTICK_DEADZONE) {
                int16_t assist = (int16_t)(-s_imu.getData().gyro_z * IMU_YAW_ASSIST_KP);
                if (assist > IMU_YAW_ASSIST_MAX) assist = IMU_YAW_ASSIST_MAX;
                if (assist < -IMU_YAW_ASSIST_MAX) assist = -IMU_YAW_ASSIST_MAX;
                cmd_rx = (int16_t)(cmd_rx + assist);
            }
#endif

            DualChannelSpeeds speeds = Kinematics::computeDualChannel(data.lx, data.ly, cmd_rx, s_kinematics_cfg);
            s_motor_ctrl.setSpeeds(speeds.ch1_left, speeds.ch2_right);
        }
        s_motor_ctrl.update(now);
    } else {
        s_prev_cal_btn = false;
        s_motor_ctrl.stopAll();
    }

    // 6. Throttled periodic telemetry output (1 Hz)
    if (now - s_last_telemetry_time >= 1000) {
        s_last_telemetry_time = now;
        GamepadData data{};
        s_rx.getLatestInput(&data);

        if (s_imu.isAvailable() && s_imu.getData().valid) {
            const ImuData& imu = s_imu.getData();
            LOG_INFO(TAG, "[TELEMETRY] State: %-22s | Gamepad: %s | Sticks (LX:%4d LY:%4d RX:%4d) | Motor L:%4d R:%4d | IMU Yaw:%6.1f Gz:%5.1f",
                     s_failsafe.getStateString(),
                     s_rx.isConnected() ? "CONNECTED" : "DISCONNECTED",
                     data.lx, data.ly, data.rx,
                     s_motor_ctrl.getCh1Speed(),
                     s_motor_ctrl.getCh2Speed(),
                     imu.yaw,
                     imu.gyro_z);
        } else {
            LOG_INFO(TAG, "[TELEMETRY] State: %-22s | Gamepad: %s | Sticks (LX:%4d LY:%4d RX:%4d) | Motor L:%4d R:%4d | IMU: N/A",
                     s_failsafe.getStateString(),
                     s_rx.isConnected() ? "CONNECTED" : "DISCONNECTED",
                     data.lx, data.ly, data.rx,
                     s_motor_ctrl.getCh1Speed(),
                     s_motor_ctrl.getCh2Speed());
        }
    }
}


#endif // TARGET_ROBOT
