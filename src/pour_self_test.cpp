#include "pour_controller.h"
#include <cmath>

namespace pouring {
namespace {
void feed(Controller &c, Input &in, float cm, unsigned samples = 6, bool run = false) {
    for (unsigned i = 0; i < samples; ++i) {
        in.now += 80; in.rangeMs = in.now; in.rangeCm = cm; in.rangeFresh = true;
        if (run) c.update(in); else c.observe(in);
    }
}
Settings fastSettings() {
    Settings s;
    s.settleMs = 0;
    s.rangeWindowMs = 400; s.rangeMinSamples = 5;
    return s;
}
Input readyInput() {
    Input in;
    in.now = 1000; in.angle = 10; in.imuFresh = true; in.calibrated = true;
    in.minimumAngle = -12;
    return in;
}
bool teach(Controller &c, Input &in) {
    feed(c, in, 10);
    if (!c.teachEmpty(in)) return false;
    feed(c, in, 4);
    if (!c.teachFull(in)) return false;
    feed(c, in, 10);
    return true;
}
bool parkAtPourAngle(Controller &c, Input &in, unsigned stepMs = 100) {
    in.angle = 0;
    c.update(in);
    for (unsigned step = 0; step < 100; ++step) {
        if (c.snapshot(in).state == State::Holding) return true;
        in.angle = c.snapshot(in).targetAngle;
        in.now += stepMs;
        in.rangeMs = in.now; in.rangeCm = 10; in.rangeFresh = true;
        c.update(in);
    }
    return c.snapshot(in).state == State::Holding;
}
}

bool runSelfTests(unsigned &checks, unsigned &failedLine) {
    checks = failedLine = 0;
#define CHECK(condition) do { ++checks; if (!(condition)) { failedLine = __LINE__; return false; } } while (0)
    {
        Controller c(fastSettings()); Input in = readyInput();
        CHECK(!c.start(in, 80));
        CHECK(c.snapshot(in).reason == Reason::LevelCalibration);
        feed(c, in, 10);
        CHECK(!c.teachFull(in));
        CHECK(c.teachEmpty(in));
        feed(c, in, 9.5f);
        CHECK(!c.teachFull(in));
        feed(c, in, 4);
        CHECK(c.teachFull(in));
        CHECK(!c.start(in, 80)); // Cup is already beyond the requested level.
        CHECK(c.snapshot(in).reason == Reason::Filled);
        feed(c, in, 10);
        in.calibrated = false;
        CHECK(!c.start(in, 80));
        CHECK(c.snapshot(in).reason == Reason::AngleCalibration);
        in.calibrated = true;
        CHECK(c.start(in, 80));
        CHECK(c.snapshot(in).targetAngle == -12);
        CHECK(std::fabs(c.snapshot(in).cutoffCm - 5.2f) < 0.01f);
        in.angle = 0;
        CHECK(c.update(in).state == State::Lowering);
        CHECK(c.snapshot(in).targetAngle == -12); // Direct target, as in the angle tab.
        in.angle = -12;
        CHECK(c.update(in).state == State::Holding);
        c.cancel();
        CHECK(!c.snapshot(in).enable && !c.active());
    }
    {
        Settings s = fastSettings(); s.pourAngle = -20;
        Controller c(s); Input in = readyInput();
        CHECK(teach(c, in)); CHECK(c.start(in, 80)); c.update(in);
        for (int step = 0; step < 30; ++step) {
            in.angle = c.snapshot(in).targetAngle;
            in.now += 100; in.rangeMs = in.now; c.update(in);
            CHECK(c.snapshot(in).targetAngle >= in.minimumAngle);
        }
        CHECK(c.snapshot(in).state == State::Holding);
        CHECK(c.snapshot(in).targetAngle == -12);
        CHECK(c.snapshot(in).enable); // Keep position feedback active at the pour angle.
    }
    {
        Settings s = fastSettings();
        Controller c(s); Input in = readyInput();
        CHECK(teach(c, in)); CHECK(c.start(in, 80));
        in.angle = 0;
        CHECK(c.update(in).state == State::Lowering);
        CHECK(c.snapshot(in).targetAngle == -12);
        in.imuFresh = false;
        feed(c, in, 10, 5, true);
        CHECK(c.active());
        CHECK(c.snapshot(in).state == State::Lowering);
        CHECK(c.snapshot(in).reason == Reason::None);
        CHECK(c.snapshot(in).targetAngle == -12);
        CHECK(c.snapshot(in).waiting && !c.snapshot(in).enable);
        in.imuFresh = true;
        CHECK(c.update(in).state == State::Lowering);
        CHECK(c.snapshot(in).targetAngle == -12);
        CHECK(c.snapshot(in).enable); // Resume the same step after MPU data returns.
    }
    {
        Controller c(fastSettings()); Input in = readyInput();
        CHECK(teach(c, in)); CHECK(c.start(in, 50));
        CHECK(c.update(in).state == State::Lowering);
        feed(c, in, 6.8f, 8, true); // Even a full indication during descent cannot start the return.
        CHECK(c.snapshot(in).state == State::Lowering);
        in.angle = -12;
        CHECK(c.update(in).state == State::Holding);
        CHECK(c.snapshot(in).state != State::Returning); // The hold phase gets its own fresh window.
        feed(c, in, 6.8f, 8, true);
        CHECK(c.snapshot(in).state == State::Returning);
        CHECK(c.snapshot(in).targetAngle == 0);
        in.angle = 0;
        CHECK(c.update(in).state == State::Complete);
        CHECK(!c.snapshot(in).enable);
        CHECK(!c.start(in, 50)); // Same/lower requested level is already filled.
        CHECK(c.snapshot(in).reason == Reason::Filled);
        CHECK(c.start(in, 80)); // Keep references and continue toward a higher level.
        CHECK(c.snapshot(in).targetPercent == 80);
        CHECK(c.snapshot(in).emptyKnown && c.snapshot(in).fullKnown);
    }
    {
        Settings s; // Production two-second rolling trimmed-average window.
        s.settleMs = 0;
        Controller c(s); Input in = readyInput();
        feed(c, in, 10, 26);
        CHECK(c.teachEmpty(in));
        feed(c, in, 4, 26);
        CHECK(c.teachFull(in));
        feed(c, in, 10, 26);
        CHECK(c.start(in, 80));
        CHECK(parkAtPourAngle(c, in));
        feed(c, in, 10, 26, true); // Build a fresh two-second window after reaching -15 degrees.
        feed(c, in, 4, 1, true); // One false near-full echo is trimmed from the window.
        CHECK(c.snapshot(in).distanceCm > c.snapshot(in).cutoffCm);
        CHECK(c.snapshot(in).state != State::Returning);
        feed(c, in, 4, 30, true); // A sustained level change crosses the averaged threshold.
        CHECK(c.snapshot(in).state == State::Returning);
        CHECK(c.snapshot(in).reason == Reason::Filled);
    }
    {
        Controller c(fastSettings()); Input in = readyInput();
        CHECK(teach(c, in)); CHECK(c.start(in, 80));
        CHECK(parkAtPourAngle(c, in));
        feed(c, in, 2.5f, 1, true); // A single short echo must not declare full.
        CHECK(c.snapshot(in).state != State::Returning);
        in.rangeFresh = false;
        for (int i = 0; i < 10; ++i) {
            in.now += 80;
            CHECK(c.update(in).state == State::Holding);
        }
        CHECK(c.snapshot(in).enable); // Missing ultrasound never disables the angle controller.
        feed(c, in, 10, 8, true);
        CHECK(c.snapshot(in).state == State::Holding && c.snapshot(in).enable);
    }
    {
        Controller c(fastSettings()); Input in = readyInput();
        CHECK(teach(c, in)); CHECK(c.start(in, 80));
        CHECK(parkAtPourAngle(c, in));
        feed(c, in, 20, 5, true);
        CHECK(c.snapshot(in).state == State::Holding); // A high echo cannot abort or return the pour.
        CHECK(c.active() && c.snapshot(in).enable);
    }
    {
        Controller c(fastSettings()); Input in = readyInput();
        CHECK(teach(c, in)); CHECK(c.start(in, 80)); CHECK(parkAtPourAngle(c, in));
        feed(c, in, 4, 8, true);
        CHECK(c.snapshot(in).state == State::Returning);
        in.imuFresh = false;
        CHECK(!c.update(in).enable);
        in.now += 3600000; // Missing MPU for an hour: retain the return request.
        CHECK(c.update(in).state == State::Returning);
        CHECK(c.snapshot(in).waiting && !c.snapshot(in).enable);
        in.imuFresh = true;
        CHECK(c.update(in).enable);
        in.angle = 0;
        CHECK(c.update(in).state == State::Complete);
    }
    {
        Controller c(fastSettings()); Input in = readyInput();
        CHECK(teach(c, in)); CHECK(c.start(in, 80));
        in.servoFault = true;
        CHECK(c.update(in).state == State::Fault);
        CHECK(!c.snapshot(in).enable);
    }
    {
        Controller c(fastSettings()); Input in = readyInput();
        CHECK(teach(c, in)); CHECK(c.start(in, 80));
        in.now += 3600000; // No full-cycle timeout, even before pouring starts.
        feed(c, in, 10);
        CHECK(c.update(in).state == State::Lowering);
        CHECK(c.snapshot(in).enable);
        in.angle = -12;
        CHECK(c.update(in).state == State::Holding);
        for (int step = 0; step < 25; ++step) {
            in.angle = c.snapshot(in).targetAngle;
            in.now += 100; in.rangeMs = in.now; c.update(in);
        }
        CHECK(c.snapshot(in).state == State::Holding);
        in.now += 3600000;
        feed(c, in, 10);
        CHECK(c.update(in).state == State::Holding);
        CHECK(c.snapshot(in).enable); // Hold the angle while waiting for the target level.
        feed(c, in, 5.0f, 30, true);
        CHECK(c.snapshot(in).state == State::Returning);
        in.now += 3600000; // No return timeout or progress deadline in the pouring controller.
        CHECK(c.update(in).state == State::Returning);
        CHECK(c.snapshot(in).enable && c.snapshot(in).targetAngle == 0);
        in.angle = 0;
        CHECK(c.update(in).state == State::Complete);
    }
    {
        Controller c(fastSettings()); Input in = readyInput();
        CHECK(teach(c, in));
        in.now = UINT32_MAX-500;
        feed(c, in, 10);
        CHECK(c.start(in, 80)); in.angle = 0; c.update(in);
        in.now += 150; in.rangeMs = in.now; // uint32_t millis wrap.
        CHECK(c.update(in).state == State::Lowering);
        CHECK(c.active());
        c.cancel(Reason::Override);
        CHECK(c.snapshot(in).reason == Reason::Override && !c.active());
    }
    {
        Controller c(fastSettings()); Input in = readyInput();
        CHECK(teach(c, in)); in.minimumAngle = 11;
        CHECK(!c.start(in, 80));
        CHECK(!c.snapshot(in).enable);
        feed(c, in, 10);
        CHECK(c.teachEmpty(in));
        CHECK(!c.snapshot(in).fullKnown); // Resetting empty reference requires new full reference.
    }
    {
        Controller c(fastSettings()); Input in = readyInput();
        CHECK(teach(c, in)); CHECK(c.start(in, 100)); CHECK(parkAtPourAngle(c, in));
        feed(c, in, 4, 8, true);
        CHECK(c.snapshot(in).state == State::Returning);
        CHECK(c.snapshot(in).targetPercent == 100);
        in.now += 7200000;
        CHECK(c.update(in).state == State::Returning);
        CHECK(c.snapshot(in).enable && c.snapshot(in).targetAngle == 0);
        c.cancel();
        CHECK(!c.active() && !c.snapshot(in).enable);
    }
#undef CHECK
    return true;
}
} // namespace pouring
