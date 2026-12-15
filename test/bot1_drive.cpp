#include "../src/ds4/drive.h"
#define BOT_VARIANT_BOT_1
#include "../include/robot/hardware_pins.h"
#include <assert.h>
#include <stdio.h>

constexpr auto pins = HARDWARE_PINS;
static_assert(pins.ch1_left.rpwm==18 && pins.ch1_left.lpwm==5 &&
              pins.ch1_left.ris==26 && pins.ch1_left.lis==25, "Bot 1 left");
static_assert(pins.ch2_right.rpwm==27 && pins.ch2_right.lpwm==32 &&
              pins.ch2_right.ris==23 && pins.ch2_right.lis==19, "Bot 1 right");
static_assert(pins.imu.sda==22 && pins.imu.scl==21, "Optional Bot 1 IMU");

int main() {
    ds4::Drive drive;
    ds4::Pose missing;
    ds4::Input in;
    auto check = [&](unsigned now, int l, int r) {
        auto w = drive.tick(now,missing);
        assert(w.left == l && w.right == r && !drive.holding());
    };
    drive.accept(in,0,missing);
    in.enable = true;
    in.forward = 512;
    drive.accept(in,10,missing);
    check(10,280,280);
    in.throttle = 512;
    drive.accept(in,12,missing);
    check(12,465,465);
    in.throttle = 1023;
    drive.accept(in,14,missing);
    check(14,650,650);
    in.throttle = 0;
    in.forward = -512;
    drive.accept(in,20,missing);
    check(20,-280,-280);
    in.forward = 0;
    in.turn = 512;
    drive.accept(in,30,missing);
    check(30,300,-300);
    in.turn = -512;
    drive.accept(in,40,missing);
    check(40,-300,300);
    check(390,0,0);
    drive.accept(in,400,missing);
    check(400,0,0);
    drive.accept(ds4::Input{},410,missing);
    drive.accept(in,420,missing);
    check(420,-300,300);
    in.enable = false;
    drive.accept(in,430,missing);
    check(430,0,0);
    puts("PASS Bot 1 pins, IMU-free forward/reverse/turns, watchdog, rearm, L1 release");
}
