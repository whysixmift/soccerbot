#include "robot/motor_controller.h"
#include "robot/config_robot.h"
#include "common/logging.h"

static const char* TAG = "MOTOR_CTRL";

MotorController::MotorController()
    : _max_speed_limit(MOTOR_MAX_ALLOWED_SPEED),
      _accel_rate(MOTOR_ACCEL_RAMP_RATE),
      _decel_rate(MOTOR_DECEL_RAMP_RATE),
      _target_ch1(0),
      _target_ch2(0),
      _current_ch1(0),
      _current_ch2(0),
      _last_update_ms(0),
      _test_running(false),
      _test_step(0),
      _test_step_timer(0) {}

bool MotorController::init(const RobotPinConfig& pins,
                           bool invert_ch1,
                           bool invert_ch2,
                           int16_t max_speed,
                           int16_t accel_rate,
                           int16_t decel_rate) {
    LOG_INFO(TAG, "Initializing Motor Controller (Variant: %s, MaxSpeed: %d, AccelRate: %d, DecelRate: %d)",
             CURRENT_BOT_VARIANT_NAME, max_speed, accel_rate, decel_rate);

    _max_speed_limit = (max_speed > 0 && max_speed <= 1000) ? max_speed : 1000;
    _accel_rate = (accel_rate > 0) ? accel_rate : 2000;
    _decel_rate = (decel_rate > 0) ? decel_rate : 3000;
    _target_ch1 = 0;
    _target_ch2 = 0;
    _current_ch1 = 0;
    _current_ch2 = 0;
    _last_update_ms = 0;
    _test_running = false;
    _test_step = 0;

    // LEDC Channel allocation:
    // Ch1 (Left):  LPWM -> LEDC 0, RPWM -> LEDC 1
    // Ch2 (Right): LPWM -> LEDC 2, RPWM -> LEDC 3
    bool ok1 = _ch1.init(pins.ch1_left, 0, 1, MOTOR_PWM_FREQ_HZ, MOTOR_PWM_RESOLUTION_BITS, invert_ch1);
    bool ok2 = _ch2.init(pins.ch2_right, 2, 3, MOTOR_PWM_FREQ_HZ, MOTOR_PWM_RESOLUTION_BITS, invert_ch2);

    stopAll();

    if (ok1 && ok2) {
        LOG_INFO(TAG, "Motor Controller initialized successfully. Motors locked at 0 RPM.");
        return true;
    } else {
        LOG_ERROR(TAG, "Motor Controller initialization failed!");
        return false;
    }
}

static inline int16_t clamp_speed(int16_t val, int16_t limit) {
    if (val < -limit) return -limit;
    if (val > limit) return limit;
    return val;
}

int16_t MotorController::rampValue(int16_t current, int16_t target, uint32_t dt_ms) {
    if (current == target) return target;

    bool is_decel = false;
    if (target == 0) {
        is_decel = true;
    } else if (current > 0 && target < current) {
        is_decel = true;
    } else if (current < 0 && target > current) {
        is_decel = true;
    }

    int32_t rate = is_decel ? _decel_rate : _accel_rate;
    int32_t max_step = (rate * (int32_t)dt_ms) / 1000;
    if (max_step < 1) max_step = 1;

    if (target > current) {
        int32_t next = (int32_t)current + max_step;
        return (next > target) ? target : (int16_t)next;
    } else {
        int32_t next = (int32_t)current - max_step;
        return (next < target) ? target : (int16_t)next;
    }
}

void MotorController::setMotor(MotorId motor, int16_t speed) {
    if (_test_running) return;

    int16_t clamped = clamp_speed(speed, _max_speed_limit);

    if (motor == MOTOR_ID_CH1_LEFT) {
        _target_ch1 = clamped;
    } else if (motor == MOTOR_ID_CH2_RIGHT) {
        _target_ch2 = clamped;
    }
}

void MotorController::setSpeeds(int16_t ch1_speed, int16_t ch2_speed) {
    if (_test_running) return;

    _target_ch1 = clamp_speed(ch1_speed, _max_speed_limit);
    _target_ch2 = clamp_speed(ch2_speed, _max_speed_limit);
}

void MotorController::update(uint32_t now_ms) {
    if (_test_running) {
        updateMotorTest(now_ms);
        return;
    }

    if (_last_update_ms == 0) {
        _last_update_ms = now_ms;
        return;
    }

    uint32_t dt_ms = now_ms - _last_update_ms;
    if (dt_ms == 0) return;
    if (dt_ms > 100) dt_ms = 100;

    _last_update_ms = now_ms;

    _current_ch1 = rampValue(_current_ch1, _target_ch1, dt_ms);
    _current_ch2 = rampValue(_current_ch2, _target_ch2, dt_ms);

    _ch1.setSpeed(_current_ch1);
    _ch2.setSpeed(_current_ch2);
}

void MotorController::stopAll() {
    _target_ch1 = 0;
    _target_ch2 = 0;
    _current_ch1 = 0;
    _current_ch2 = 0;
    _last_update_ms = 0;
    _ch1.stop();
    _ch2.stop();
}


void MotorController::startMotorTest(char command, uint32_t now_ms) {
    if (_test_running || (command != 't' && (command < '1' || command > '3'))) return;
    stopAll();
    _test_running = true;
    _test_command = command;
    _test_step = 0;
    _test_step_timer = now_ms;
    LOG_INFO(TAG, "Test %c starts in %u ms. Press x to stop.", command, (unsigned)MOTOR_TEST_STEP_MS);
}

void MotorController::stopMotorTest() {
    if (!_test_running) return;
    _test_running = false;
    stopAll();
    LOG_INFO(TAG, "Motor test stopped.");
}

void MotorController::updateMotorTest(uint32_t now_ms) {
    if (!_test_running || now_ms - _test_step_timer < MOTOR_TEST_STEP_MS) return;
    _test_step_timer = now_ms;
    // One forward pulse for 1/2/3. Automatic mode adds a pause before each reversal.
    static const int8_t automatic[][2] = {{1,0}, {0,0}, {-1,0}, {0,1}, {0,0}, {0,-1}};
    const bool sequence = _test_command == 't';
    if (_test_step >= (sequence ? sizeof(automatic) / sizeof(automatic[0]) : 1)) {
        stopMotorTest();
        return;
    }
    const int16_t duty = clamp_speed(MOTOR_TEST_SAFE_DUTY, _max_speed_limit);
    _current_ch1 = duty * (sequence ? automatic[_test_step][0] : (_test_command != '2'));
    _current_ch2 = duty * (sequence ? automatic[_test_step][1] : (_test_command != '1'));
    _ch1.setSpeed(_current_ch1);
    _ch2.setSpeed(_current_ch2);
    ++_test_step;
    LOG_INFO(TAG, "[TEST %c] step %u L=%d R=%d", _test_command, _test_step, _current_ch1, _current_ch2);
}
