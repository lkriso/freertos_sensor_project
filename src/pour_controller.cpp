#include "pour_controller.h"
#include <algorithm>
#include <cmath>

namespace pouring {
Controller::Controller(const Settings &settings)
    : settings_(settings) {}

bool Controller::active() const {
    return state_ == State::Lowering || state_ == State::Holding || state_ == State::Returning;
}

void Controller::observe(const Input &in) {
    if (!in.rangeFresh || !std::isfinite(in.rangeCm) || in.rangeCm < 2 || in.rangeCm > 400)
        return;
    if (haveStamp_ && in.rangeMs == stamp_) return;
    haveStamp_ = true;
    stamp_ = in.rangeMs;
    while (count_ && uint32_t(in.rangeMs - windowMs_[first_]) > settings_.rangeWindowMs) {
        first_ = (first_ + 1) % rangeWindowCapacity;
        --count_;
    }
    if (count_ == rangeWindowCapacity) {
        first_ = (first_ + 1) % rangeWindowCapacity;
        --count_;
    }
    const unsigned index = (first_ + count_) % rangeWindowCapacity;
    window_[index] = in.rangeCm;
    windowMs_[index] = in.rangeMs;
    ++count_;
}

float Controller::windowAverage() const {
    if (!count_) return 0;
    float sorted[rangeWindowCapacity];
    for (unsigned i = 0; i < count_; ++i)
        sorted[i] = window_[(first_ + i) % rangeWindowCapacity];
    std::sort(sorted, sorted + count_);
    const unsigned trim = count_ >= 10 ? count_ / 10 : 0;
    const unsigned begin = trim, end = count_ - trim;
    float sum = 0;
    for (unsigned i = begin; i < end; ++i) sum += sorted[i];
    return sum / (end - begin);
}

float Controller::windowSpread() const {
    if (!count_) return 0;
    float sorted[rangeWindowCapacity];
    for (unsigned i = 0; i < count_; ++i)
        sorted[i] = window_[(first_ + i) % rangeWindowCapacity];
    std::sort(sorted, sorted + count_);
    const unsigned trim = count_ >= 10 ? count_ / 10 : 0;
    return sorted[count_ - trim - 1] - sorted[trim];
}

uint32_t Controller::windowSpanMs() const {
    if (count_ < 2) return 0;
    const unsigned last = (first_ + count_ - 1) % rangeWindowCapacity;
    return uint32_t(windowMs_[last] - windowMs_[first_]);
}

bool Controller::rangeReady() const {
    return count_ >= settings_.rangeMinSamples && haveStamp_ &&
           windowSpanMs() >= settings_.rangeWindowMs;
}

void Controller::clearRangeWindow() {
    // The fill decision begins only after the rod has reached and held its
    // pouring angle, so descent measurements cannot satisfy the fill target.
    count_ = 0;
    first_ = 0;
    confirmed_ = 0;
    checkedStampValid_ = false;
}

bool Controller::referenceReady(const Input &in) const {
    if (!in.rangeFresh || !std::isfinite(in.rangeCm) || in.rangeCm < 2 || in.rangeCm > 400 ||
        uint32_t(in.now - in.rangeMs) > 300 || !rangeReady()) return false;
    return windowSpread() <= settings_.referenceSpreadCm;
}

bool Controller::teachEmpty(const Input &in) {
    if (active()) return false;
    if (!referenceReady(in)) { reason_ = Reason::UnstableRange; return false; }
    empty_ = windowAverage();
    emptyKnown_ = true;
    fullKnown_ = false; // A new empty-cup position invalidates the previous full reference.
    state_ = State::Idle;
    reason_ = Reason::None;
    return true;
}

bool Controller::teachFull(const Input &in) {
    if (active()) return false;
    if (!emptyKnown_) { reason_ = Reason::LevelCalibration; return false; }
    if (!referenceReady(in)) { reason_ = Reason::UnstableRange; return false; }
    const float full = windowAverage();
    if (empty_ - full < settings_.minimumSpanCm) { reason_ = Reason::InvalidPlan; return false; }
    full_ = full;
    fullKnown_ = true;
    state_ = State::Idle;
    reason_ = Reason::None;
    return true;
}

bool Controller::start(const Input &in, int percent) {
    if (active()) return false;
    if (!in.imuFresh || !std::isfinite(in.angle)) { reason_ = Reason::ImuLost; return false; }
    if (!in.calibrated) { reason_ = Reason::AngleCalibration; return false; }
    if (!emptyKnown_ || !fullKnown_) { reason_ = Reason::LevelCalibration; return false; }
    if (!referenceReady(in)) { reason_ = Reason::UnstableRange; return false; }
    if (in.servoFault) { reason_ = Reason::ServoFault; return false; }
    percent = std::max(20, std::min(percent, 100));
    const float rise = (empty_ - full_) * percent / 100.0f;
    const int lower = std::max(settings_.pourAngle, in.minimumAngle);
    if (settings_.returnAngle > settings_.maximumAngle || settings_.returnAngle < in.minimumAngle ||
        lower >= settings_.returnAngle || rise <= settings_.cutoffLeadCm + 0.5f) {
        reason_ = Reason::InvalidPlan;
        return false;
    }
    cutoff_ = empty_ - rise + settings_.cutoffLeadCm;
    const float currentDistance = windowAverage();
    if (currentDistance > empty_ + settings_.cupToleranceCm) {
        reason_ = Reason::NotEmpty;
        return false;
    }
    // Let later runs continue from the current level. Only reject a start when
    // the requested level is already reached (or exceeded).
    if (currentDistance <= cutoff_) {
        reason_ = Reason::Filled;
        return false;
    }
    percent_ = percent;
    target_ = lower;
    state_ = State::Lowering;
    reason_ = Reason::None;
    confirmed_ = 0;
    settleRunning_ = false;
    checkedStampValid_ = false;
    return true;
}

void Controller::cancel(Reason reason) {
    if (active() || state_ == State::Aborted) { state_ = State::Aborted; reason_ = reason; }
}

void Controller::beginReturn(Reason reason) {
    if (state_ == State::Returning) return;
    state_ = State::Returning;
    reason_ = reason;
    target_ = settings_.returnAngle;
    settleRunning_ = false;
}

bool Controller::settled(const Input &in) {
    if (std::fabs(in.angle - target_) > settings_.angleTolerance) {
        settleRunning_ = false;
        return false;
    }
    if (!settleRunning_) { settleRunning_ = true; settleStart_ = in.now; }
    return uint32_t(in.now-settleStart_) >= settings_.settleMs;
}

Output Controller::snapshot(const Input &in) const {
    Output out;
    out.state = state_; out.reason = reason_; out.active = active();
    out.emptyKnown = emptyKnown_; out.fullKnown = fullKnown_;
    out.emptyCm = empty_; out.fullCm = full_; out.targetAngle = target_;
    out.targetPercent = percent_; out.cutoffCm = cutoff_;
    out.distanceCm = windowAverage(); out.rangeReady = rangeReady();
    if (emptyKnown_ && fullKnown_ && empty_ > full_)
        out.levelPercent = std::max(0.0f, std::min(100.0f, 100*(empty_-out.distanceCm)/(empty_-full_)));
    out.waiting = out.active && !in.imuFresh;
    out.enable = out.active && !out.waiting &&
                 in.calibrated && !in.servoFault;
    return out;
}

Output Controller::update(const Input &in) {
    observe(in);
    if (!active()) return snapshot(in);
    if (in.servoFault || !in.calibrated) {
        reason_ = in.servoFault ? Reason::ServoFault : Reason::AngleCalibration;
        state_ = State::Fault;
        return snapshot(in);
    }
    if (!in.imuFresh || !std::isfinite(in.angle)) {
        // Keep the current pour phase and target. The servo controller holds
        // neutral until valid samples return, then resumes from this phase.
        settleRunning_ = false;
        auto out = snapshot(in); out.enable = false; out.waiting = out.active; return out;
    }
    if (state_ == State::Holding && rangeReady() &&
        (!checkedStampValid_ || checkedStamp_ != stamp_)) {
        checkedStamp_ = stamp_;
        checkedStampValid_ = true;
        // Only a stable, averaged level measured while parked can start the return.
        confirmed_ = windowAverage() <= cutoff_ ? confirmed_ + 1 : 0;
        if (confirmed_ >= settings_.confirmSamples) beginReturn(Reason::Filled);
    }
    if (state_ == State::Returning) {
        // Keep requesting the return angle until it is actually reached or STOP is pressed.
        if (settled(in)) {
            state_ = reason_ == Reason::Filled ? State::Complete : State::Aborted;
        }
    } else if (state_ == State::Lowering) {
        const int lower = std::max(settings_.pourAngle, in.minimumAngle);
        if (target_ < in.minimumAngle || settings_.returnAngle < in.minimumAngle) {
            state_ = State::Fault; reason_ = Reason::InvalidPlan;
        } else if (target_ != lower) {
            target_ = lower;
            settleRunning_ = false;
        } else if (settled(in)) {
            // Begin a fresh two-second fill average only after the angle-menu
            // position controller has reached its fixed target and settled.
            clearRangeWindow();
            state_ = State::Holding;
        }
    }
    return snapshot(in);
}
} // namespace pouring
