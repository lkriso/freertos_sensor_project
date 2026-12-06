#pragma once
#include <cstdint>

namespace pouring {
enum class State : uint8_t { Idle, Lowering, Holding, Returning, Complete, Aborted, Fault };
enum class Reason : uint8_t {
    None, AngleCalibration, LevelCalibration, UnstableRange, NotEmpty, InvalidPlan,
    Filled, ImuLost, ServoFault, Stopped, Override
};
struct Input {
    uint32_t now = 0;
    float angle = 0;
    bool imuFresh = false, calibrated = false, servoFault = false;
    int minimumAngle = -80;
    float rangeCm = 0;
    bool rangeFresh = false;
    uint32_t rangeMs = 0;
};
struct Settings {
    int maximumAngle = 30, pourAngle = -15, returnAngle = 0;
    float angleTolerance = 0.5f, referenceSpreadCm = 1.2f;
    float minimumSpanCm = 2.0f, cupToleranceCm = 1.5f, cutoffLeadCm = 0.0f;
    uint32_t settleMs = 300, rangeWindowMs = 2000;
    unsigned rangeMinSamples = 20;
    unsigned confirmSamples = 3;
};
struct Output {
    State state = State::Idle;
    Reason reason = Reason::None;
    bool active = false, enable = false, rangeReady = false, waiting = false;
    bool emptyKnown = false, fullKnown = false;
    int targetAngle = 0, targetPercent = 80;
    float emptyCm = 0, fullCm = 0, distanceCm = 0, levelPercent = 0, cutoffCm = 0;
};

// Pure control logic. This class never accesses GPIOs, LVGL, tasks or serial ports.
class Controller {
public:
    explicit Controller(const Settings &settings = Settings{});
    void observe(const Input &input);
    bool teachEmpty(const Input &input);
    bool teachFull(const Input &input);
    bool start(const Input &input, int targetPercent);
    void cancel(Reason reason = Reason::Stopped);
    Output update(const Input &input);
    Output snapshot(const Input &input) const;
    bool active() const;
private:
    static constexpr unsigned rangeWindowCapacity = 32;
    Settings settings_;
    State state_ = State::Idle;
    Reason reason_ = Reason::None;
    float window_[rangeWindowCapacity]{};
    uint32_t windowMs_[rangeWindowCapacity]{};
    unsigned count_ = 0, first_ = 0, confirmed_ = 0;
    bool haveStamp_ = false, emptyKnown_ = false, fullKnown_ = false;
    bool settleRunning_ = false;
    uint32_t stamp_ = 0;
    uint32_t settleStart_ = 0;
    uint32_t checkedStamp_ = 0;
    bool checkedStampValid_ = false;
    int target_ = 0, percent_ = 80;
    float empty_ = 0, full_ = 0, cutoff_ = 0;
    float windowAverage() const;
    float windowSpread() const;
    uint32_t windowSpanMs() const;
    bool rangeReady() const;
    void clearRangeWindow();
    bool referenceReady(const Input &input) const;
    bool settled(const Input &input);
    void beginReturn(Reason reason);
};

// Uses only local controller instances; no actuator commands are sent.
bool runSelfTests(unsigned &checks, unsigned &failedLine);
} // namespace pouring
