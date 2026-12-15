#pragma once
#include "robot/failsafe.h"
#include "robot/imu_sensor.h"

namespace Phone {
void begin();
void update(MotorController& motor, FailsafeManager& safety, const ImuSensor& imu, bool gamepad);
bool driving();
}
