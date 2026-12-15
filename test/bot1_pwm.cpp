#include "../src/ds4/drive.h"
#define BOT_VARIANT_BOT_1
#include "robot/config_robot.h"
#include "robot/bts7960_driver.h"
#include <assert.h>
#include <stdio.h>

int main() {
    BTS7960Channel left, right;
    assert(left.init(HARDWARE_PINS.ch1_left,0,1,MOTOR_PWM_FREQ_HZ,MOTOR_PWM_RESOLUTION_BITS,INVERT_CH1_LEFT));
    assert(right.init(HARDWARE_PINS.ch2_right,2,3,MOTOR_PWM_FREQ_HZ,MOTOR_PWM_RESOLUTION_BITS,INVERT_CH2_RIGHT));
    ds4::Drive drive;
    ds4::Input in;
    ds4::Pose pose;
    drive.accept(in,0,pose);
    auto replay = [&](int ms,int ly,int steering,int expectedL,int expectedR) {
        in.forward = -ly;
        in.turn = steering;
        drive.accept(in,ms,pose);
        auto w = drive.tick(ms,pose);
        left.setSpeed(w.left);
        right.setSpeed(w.right);
        printf("LY %d steering %d -> %d %d LP/RP %u/%u,%u/%u\n",ly,steering,w.left,w.right,
            left.getLpwmDuty(),left.getRpwmDuty(),right.getLpwmDuty(),right.getRpwmDuty());
        assert(w.left==expectedL && w.right==expectedR);
        assert(!left.getLpwmDuty() && !right.getRpwmDuty());
        assert(left.getRpwmDuty()==unsigned(expectedL*1023/1000));
        assert(right.getLpwmDuty()==unsigned(expectedR*1023/1000));
    };
    in.enable=true;
    replay(10,-488,-148,199,331); // recorded single-stick steering
    replay(20,-488,0,265,265); // horizontal movement ignored with RX centered
    replay(30,-508,4,277,277);
    in.enable=false;
    replay(40,-508,4,0,0);
}
