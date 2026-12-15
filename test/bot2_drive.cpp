#include "../src/ds4/drive.h"
#define BOT_VARIANT_BOT_2
#include "../include/robot/hardware_pins.h"
constexpr auto pin = HARDWARE_PINS;
static_assert(pin.ch1_left.rpwm==14 && pin.ch1_left.lpwm==27 && pin.ch1_left.ris==33 && pin.ch1_left.lis==32,"left");
static_assert(pin.ch2_right.rpwm==18 && pin.ch2_right.lpwm==19 && pin.ch2_right.ris==25 && pin.ch2_right.lis==26,"right");
static_assert(pin.imu.sda==21 && pin.imu.scl==22 && pin.imu.i2c_addr==0x68,"imu");
#include <assert.h>
#include <stdio.h>
using namespace ds4;
static bool zero(Wheels v) { return !v.left && !v.right; }

int main() {
    Drive d;
    Pose p;
    p.valid = true;
    p.yaw = 179;
    Input neutral, moving;
    moving.enable = true;
    moving.forward = 512;
    d.accept(moving, 1, p);
    assert(zero(d.tick(1,p)));
    d.accept(neutral,2,p);
    d.accept(moving,3,p);
    auto w = d.tick(3,p);
    assert(w.left == 280 && w.left == w.right && d.holding());
    p.yaw = -179;
    w = d.tick(4,p);
    assert(w.left == 298 && w.right == 262);
    moving.forward = -512;
    d.accept(moving,5,p);
    w = d.tick(5,p);
    assert(w.left > w.right && w.left < 0);
    moving.turn = 512;
    moving.throttle = 1023;
    d.accept(moving,6,p);
    w = d.tick(6,p);
    assert(!d.holding() && w.right == -650);
    p.valid = false;
    moving.turn = 0;
    d.accept(moving,7,p);
    w = d.tick(7,p);
    assert(!d.holding() && w.left == -650 && w.right == -650);
    assert(zero(d.tick(357,p)));
    d.accept(moving,358,p);
    assert(zero(d.tick(358,p)));
    d.accept(neutral,359,p);
    moving.stop = true;
    d.accept(moving,360,p);
    d.disconnect();
    d.accept(neutral,361,p);
    assert(d.locked() && zero(d.tick(361,p)));
    p.valid = true;
    neutral.reset = neutral.zero = true;
    d.accept(neutral,362,p);
    assert(d.armed() && d.heading(p) == 0);
    moving.stop = false;
    d.accept(moving,363,p);
    assert(!zero(d.tick(363,p)));
    moving.enable = false;
    d.accept(moving,364,p);
    assert(zero(d.tick(364,p)));
    d.disconnect();
    d.accept(Input{},0xfffffff0u,p);
    moving.enable = true;
    d.accept(moving,0xfffffff8u,p);
    assert(!zero(d.tick(10,p)) && zero(d.tick(342,p)));
    puts("PASS neutral gate, wrap, reverse, steering, saturation, IMU loss, timeout, disconnect, stop, zero, L1, rollover");
}
