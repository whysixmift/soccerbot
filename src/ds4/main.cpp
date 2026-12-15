#include <Arduino.h>
#include <Bluepad32.h>
#include <Preferences.h>
#include <controller/uni_controller_type.h>
#include "robot/bts7960_driver.h"
#if DS4_USE_IMU
#include "robot/imu_sensor.h"
#endif
#include "robot/config_robot.h"
#include "drive.h"

#if !defined(DS4_USE_IMU)
#error "Select a DS4 PlatformIO environment"
#endif

namespace {
#if defined(BOT_VARIANT_BOT_1) && ROBOT_ID == 1
constexpr int relayPin = 33;
constexpr char bindingKey[] = "bot1-ds4";
#elif defined(BOT_VARIANT_BOT_2) && ROBOT_ID == 2
constexpr int relayPin = 13;
constexpr char bindingKey[] = "bot2-ds4";
#else
#error "Mismatched DS4 board and robot ID"
#endif
constexpr bool invertLeft = INVERT_CH1_LEFT, invertRight = INVERT_CH2_RIGHT;
#if DS4_USE_IMU
constexpr float gyroSign = 1.f;  // Z up. Set to -1 if PCB is mounted upside down.
ImuSensor imu;
#endif
ControllerPtr pad = nullptr;
Preferences store;
uint8_t saved[6] = {};
bool bound = false;
BTS7960Channel left, right;
ds4::Drive drive;
int outputL = 0, outputR = 0;
ds4::Input latest;
uint32_t lastReport = 0;
bool seenReport = false;
enum Status { WAIT, CENTER, READY, DRIVE, STOPPED, STALE };
#if ROBOT_ID == 2
Status displayed = WAIT;
#endif
const char* const labels[] = {"WAIT","CENTER","READY","DRIVE","STOP","TIMEOUT"};
#if ROBOT_ID == 2
const uint8_t colors[][3] = {
    {0,0,0},{255,160,0},{0,80,255},{0,255,40},{255,0,0},{160,0,255}
};
#endif

Status statusFor(uint32_t now) {
    if (!pad) return WAIT;
    if (drive.locked()) return STOPPED;
    if (now-lastReport >= ds4::Drive::timeoutMs) return STALE;
    if (!seenReport || !drive.armed()) return CENTER;
    return (outputL || outputR) ? DRIVE : READY;
}

void halt() {
    outputL = outputR = 0;
    left.stop();
    right.stop();
}

void connected(ControllerPtr device) {
    if (!device) return;
    const auto props = device->getProperties();
    if (pad || !device->isGamepad() || device->getModel() != CONTROLLER_TYPE_PS4Controller ||
        (bound && memcmp(saved, props.btaddr, 6))) {
        Serial.printf("Rejected gamepad model=%d bound=%d\n",device->getModel(),bound);
        device->disconnect();
        return;
    }
    // Bluepad32 persists the Bluetooth keys. This entry selects the intended robot operator.
    if (!bound) {
        if (store.putBytes("pad",props.btaddr,6) != 6) {
            Serial.println("Controller address save failed");
            device->disconnect();
            return;
        }
        memcpy(saved,props.btaddr,6);
        bound = true;
    }
    halt();
    drive.disconnect();
    pad = device;
    latest = {};
    lastReport = millis();
    seenReport = false;
#if ROBOT_ID == 1
    pad->setColorLED(0,80,255); // Fixed connection indicator. No color changes during driving.
#else
    displayed = WAIT;
#endif
    Serial.println("DS4 connected. Center sticks and release L1 and R2.");
}

void disconnected(ControllerPtr device) {
    if (device != pad) return;
    halt();
    drive.disconnect();
    pad = nullptr;
    Serial.println("DS4 disconnected. Outputs zero.");
}

ds4::Input sample() {
    ds4::Input in;
    in.forward = -pad->axisY();
    // Keep unintended horizontal motion of the throttle stick out of steering.
    in.turn = pad->axisRX();
    in.throttle = constrain(pad->throttle(),0,1023);
    in.enable = pad->l1();
    in.stop = pad->b();
    in.reset = pad->miscStart();
#if DS4_USE_IMU
    in.zero = pad->y();
    in.toggle = pad->x();
#endif
    return in;
}

void serviceSerial() {
    static char line[16];
    static size_t len = 0;
    for (int n=0; n<32 && Serial.available(); ++n) {
        char c = Serial.read();
        if (c != '\r' && c != '\n') {
            if (len < sizeof(line)) line[len++] = c;
            continue;
        }
        if (len == 6 && !memcmp(line,"UNPAIR",6)) {
            if (pad) Serial.println("Switch DS4 off before UNPAIR");
            else if (!bound || store.remove("pad")) {
                halt();
                BP32.forgetBluetoothKeys();
                bound = false;
                Serial.println("Binding cleared. Hold SHARE + PS.");
            }
        }
        len = 0;
    }
}

int slew(int current, int goal, int step) {
    if (!goal) return 0;
    if ((current > 0 && goal < 0) || (current < 0 && goal > 0)) return 0;
    return constrain(goal,current-step,current+step);
}
}

void setup() {
    // Drive PWM pins low at application entry, before serial and Bluetooth init.
    for (int pin : {HARDWARE_PINS.ch1_left.lpwm,HARDWARE_PINS.ch1_left.rpwm,
                    HARDWARE_PINS.ch2_right.lpwm,HARDWARE_PINS.ch2_right.rpwm}) {
        pinMode(pin, OUTPUT);
        digitalWrite(pin, LOW);
    }
    Serial.begin(115200);
    pinMode(relayPin, INPUT);
    const bool okL = left.init(HARDWARE_PINS.ch1_left,0,1,MOTOR_PWM_FREQ_HZ,MOTOR_PWM_RESOLUTION_BITS,invertLeft);
    const bool okR = right.init(HARDWARE_PINS.ch2_right,2,3,MOTOR_PWM_FREQ_HZ,MOTOR_PWM_RESOLUTION_BITS,invertRight);
    halt();
    if (!okL || !okR || !store.begin(bindingKey,false)) {
        Serial.printf("Bot %d startup failed. Motors disabled.\n", ROBOT_ID);
        while (true) delay(500);
    }
    bound = store.getBytesLength("pad")==6 && store.getBytes("pad",saved,6)==6;
    Serial.printf("BOT %d DS4 | ", ROBOT_ID);
#if DS4_USE_IMU
    Serial.println("Keep stationary during gyro calibration");
    if (!imu.init(HARDWARE_PINS.imu,100000))
        Serial.printf("Manual mode. IMU unavailable: %s\n",imu.error());
#else
    Serial.println("Manual drive | IMU disabled | L1 + LY drive | RX steer | R2 speed");
#endif
    BP32.setup(connected,disconnected);
    BP32.enableVirtualDevice(false);
    Serial.println(bound ? "Saved DS4: press PS" : "First pairing: hold SHARE + PS");
}

void loop() {
    static uint32_t lastOutput = 0, lastLog = 0;
    const bool fresh = BP32.update();
    const uint32_t received = millis();
    if (pad && !pad->isConnected()) disconnected(pad);
    if (fresh && pad && pad->hasData() && pad->b()) halt();
    ds4::Pose pose;
#if DS4_USE_IMU
    imu.update(received);
    const auto& data = imu.getData();
    pose.valid = imu.isAvailable() && data.valid && millis()-data.last_update_ms < 60;
    pose.yaw = gyroSign*data.yaw;
    pose.rate = gyroSign*data.gyro_z;
#endif
    const uint32_t now = millis();
    if (fresh && pad && pad->hasData()) {
        latest = sample();
        lastReport = received;
        seenReport = true;
        drive.accept(latest,received,pose);
    }
    const auto goal = drive.tick(now,pose);
    const uint32_t dt = now-lastOutput;
    if ((!goal.left && !goal.right) || dt >= 5) {
        lastOutput = now;
        const int step = 2*int(dt>20 ? 20 : dt);
        outputL = slew(outputL,goal.left,step);
        outputR = slew(outputR,goal.right,step);
        left.setSpeed(outputL);
        right.setSpeed(outputR);
    }
    serviceSerial();
    const Status state = statusFor(now);
#if ROBOT_ID == 2
    if (pad && state != displayed) {
        displayed = state;
        pad->setColorLED(colors[state][0],colors[state][1],colors[state][2]);
    }
#endif
    if (now-lastLog >= (pad ? 200u : 500u)) {
        lastLog = now;
        Serial.printf("BOT%d %s L=%d R=%d",ROBOT_ID,labels[state],outputL,outputR);
        if (pad && seenReport)
            Serial.printf(" L1=%d LY=%d LX=%d RX=%d R2=%d age=%lu",latest.enable,
                          -latest.forward,pad->axisX(),latest.turn,latest.throttle,(unsigned long)(now-lastReport));
#if ROBOT_ID == 1
        // Arduino ESP32 2.x readback, channel order matches left.init and right.init.
        // This checks the peripheral registers, not the electrical signal at the BTS.
        if (pad) Serial.printf(" LEDC(LP/RP)=%u/%u,%u/%u",
            (unsigned)ledcRead(0),(unsigned)ledcRead(1),
            (unsigned)ledcRead(2),(unsigned)ledcRead(3));
#endif
#if DS4_USE_IMU
        Serial.printf(" assist=%d hold=%d ",drive.assisted(),drive.holding());
        if (pose.valid) Serial.printf("yaw=%.1f rate=%.1f",drive.heading(pose),pose.rate);
        else Serial.print("yaw=NA");
        if (drive.holding()) Serial.printf(" target=%.1f",drive.goal());
#endif
        Serial.println();
    }
    delay(1);
}
