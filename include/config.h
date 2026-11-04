#pragma once
// Display SPI pins are defined in platformio.ini (also visible to TFT_eSPI).
namespace cfg {
constexpr int sda = 21, scl = 22;
constexpr int trig = 13, echo = 34, servo = 14;
constexpr int rotation = 1; // Landscape 480 x 320. Recalibrate if changed.
constexpr int width = 480, height = 320;
constexpr int servoChannel = 0;
// Conservative starting pulse range: verify against YOUR servo specifications.
constexpr int servoMinUs = 1000, servoMaxUs = 2000;
constexpr int servoMinDeg = 0, servoMaxDeg = 180;
constexpr bool forceTouchCalibration = false;
}

static_assert(cfg::servoMinDeg >= 0 && cfg::servoMaxDeg <= 180 &&
              cfg::servoMinDeg < cfg::servoMaxDeg, "Invalid servo angle range");
static_assert(cfg::servoMinUs > 0 && cfg::servoMinUs < cfg::servoMaxUs &&
              cfg::servoMaxUs < 20000, "Invalid servo pulse range");
