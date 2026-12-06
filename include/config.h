#pragma once
// Display SPI pins are defined in platformio.ini (also visible to TFT_eSPI).
namespace cfg {
constexpr int sda = 21, scl = 22;
constexpr unsigned long imuI2cHz = 100000; // Slower bus for external sensor wiring.
constexpr int trig = 13, echo = 34, servo = 14;
constexpr int rotation = 3; // Landscape 480 x 320. Recalibrate if changed.
constexpr int width = 480, height = 320;
constexpr int servoChannel = 0;
// Conservative starting pulse range: verify against YOUR servo specifications.
// Continuous rotation: pulse controls SPEED, not shaft angle. GPIO14 = D14.
constexpr int servoMinUs = 1200, servoMaxUs = 1800;
constexpr int servoNeutralUs = 1500; // Tune until the unloaded servo stops.
// SG90-360: below neutral = clockwise (lift), above = counterclockwise (lower).
// Change only if your servo's observed pulse direction is reversed.
constexpr bool servoClockwiseBelowNeutral = true;
constexpr int servoMinDeg = -80, servoMaxDeg = 30;
constexpr bool bottleUsesX = true; // X axis along bottle; false selects Y.
constexpr float bottleAngleSign = 1.0f; // Set -1 if manually lifting decreases the reading.
constexpr float lowerLimitMarginDeg = 5.0f; // Minimum target = calibrated bottom + margin.
constexpr float stopToleranceDeg = 0.5f, restartToleranceDeg = 1.0f;
constexpr float servoGainUsPerDeg = 5.0f;
constexpr int servoMinDriveUs = 80;
constexpr unsigned long imuTimeoutMs = 200, moveTimeoutMs = 120000;
constexpr unsigned long noProgressTimeoutMs = 10000;
constexpr unsigned sensorRecoverySamples = 5; // ~100 ms valid data before restart.
constexpr int manualDriveUs = 110;
constexpr unsigned long manualHoldTimeoutMs = 250;
constexpr float progressStepDeg = 1.0f;
// Automatic cup filling. Ultrasound must look vertically down at the liquid.
constexpr int pourAngleDeg = -15, pourReturnDeg = 0;
constexpr float pourCutoffLeadCm = 0.0f;
constexpr unsigned long pourRangeWindowMs = 2000;
constexpr unsigned pourRangeMinSamples = 20;
// Stationary calibration: 40 samples (~0.8 s), <=1 degree total variation.
constexpr unsigned calibrationSamples = 40;
constexpr unsigned long calibrationMaxGapMs = 200; // Tolerate isolated missing packets, not stale data.
constexpr float calibrationSpreadDeg = 1.0f;
constexpr unsigned long calibrationTimeoutMs = 10000;
constexpr bool forceTouchCalibration = false;
}

static_assert(cfg::servoMinDeg >= -80 && cfg::servoMaxDeg <= 80 &&
              cfg::servoMinDeg < cfg::servoMaxDeg, "Invalid servo angle range");
static_assert(cfg::servoMinUs > 0 && cfg::servoMinUs < cfg::servoMaxUs &&
              cfg::servoMaxUs < 20000, "Invalid servo pulse range");
static_assert(cfg::servoMinUs < cfg::servoNeutralUs && cfg::servoNeutralUs < cfg::servoMaxUs,
              "Neutral must be inside drive range");
