#pragma once
#include <stdint.h>
#include <math.h>

// All angles are degrees, positive counterclockwise viewed from above.
// Motor commands use signed permille. Positive steering turns right.
namespace ds4 {
struct Input {
    int forward = 0, turn = 0;  // DS4 magnitude 0..512
    int throttle = 0;           // R2 0..1023
    bool enable = false, stop = false, reset = false, zero = false, toggle = false;
};

struct Pose {
    float yaw = 0, rate = 0;
    bool valid = false;
};

struct Wheels { int left, right; };

inline float wrap(float x) {
    return x - 360.f * floorf((x + 180.f) / 360.f);
}

class Drive {
    static int axis(int x) {
        const int magnitude = x < 0 ? -x : x;
        if (magnitude <= 45) return 0;
        const int scaled = ((magnitude > 512 ? 512 : magnitude) - 45) * 1000 / 467;
        return x < 0 ? -scaled : scaled;
    }

    Input input;
    uint32_t last = 0;
    bool ready = false, stopped = false, tracking = false, assist = true;
    float offset = 0, target = 0;
public:
    static constexpr uint32_t timeoutMs = 350;
    bool locked() const { return stopped; }
    bool armed() const { return ready; }
    bool holding() const { return tracking; }
    bool assisted() const { return assist; }
    float heading(const Pose& p) const { return wrap(p.yaw - offset); }
    float goal() const { return target; }

    void disconnect() {
        input = Input{};
        ready = tracking = false;
    }

    void accept(Input next, uint32_t now, const Pose& p) {
        if (now - last >= timeoutMs) disconnect();
        last = now;
        const bool neutral = !axis(next.forward) && !axis(next.turn) &&
                             next.throttle < 40 && !next.enable;
        if (next.stop) stopped = true;
        if (neutral && !next.stop) {
            if (next.reset && !input.reset) stopped = false;
            if (next.zero && !input.zero && p.valid) offset = p.yaw;
            if (next.toggle && !input.toggle) assist = !assist;
            ready = !stopped;
        }
        if (stopped || (!next.enable && !neutral)) ready = false;
        if (!next.enable || stopped) tracking = false;
        input = next;
    }

    Wheels tick(uint32_t now, const Pose& pose) {
        if (now - last >= timeoutMs) disconnect();
        if (!ready || stopped || !input.enable) return {0,0};
        const int thrust = axis(input.forward);
        const int steer = axis(input.turn);
        const int limit = 280 + 370 * input.throttle / 1023;
        const int linear = thrust * limit / 1000;
        int turn = steer * 300 / 1000;
        if (!pose.valid || !assist || steer || !linear) {
            tracking = false;
        } else {
            const float h = heading(pose);
            if (!tracking) {
                target = h;
                tracking = true;
            }
            const float error = wrap(h - target);
            // Same yaw sign in reverse. Bound correction so neither wheel reverses.
            const float trim = (fabsf(error) < 1.f ? 0.f : 9.f * error) + 1.1f * pose.rate;
            const float cap = fminf(120.f, fabsf(float(linear)) * 0.55f);
            turn = int(fmaxf(-cap, fminf(cap, trim)));
        }
        int left = linear + turn, right = linear - turn;
        int peak = int(fmaxf(fabsf(float(left)), fabsf(float(right))));
        if (peak > 650) { left = left * 650 / peak; right = right * 650 / peak; }
        return {left, right};
    }
};
}
