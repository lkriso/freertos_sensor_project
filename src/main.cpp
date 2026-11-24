#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <TFT_eSPI.h>
#include <SPI.h>
#include "display_dma.h"
#include <lvgl.h>

#include <cmath>
#include <initializer_list>
#include <atomic>
#include <cstring>
#include "driver/i2c_master.h"
#include "esp32-hal-i2c.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/gpio.h"

#include "config.h"

#ifndef TOUCH_CS
#error "A platformio.ini build_flags listajaba kell: -D TOUCH_CS=33"
#endif

// -----------------------------------------------------------------------------
// Adatok és taskok közötti kommunikáció
// -----------------------------------------------------------------------------

enum class CalibrationError : uint8_t {
    None, Sensor, Unstable, MotorEnabled, ZeroRequired, OutOfRange
};

enum class ImuIssue : uint8_t { Starting, None, I2c, Acceleration };

struct ImuData {
    float tiltX;
    float tiltY;
    bool valid;
    uint32_t ms;
    bool calibrated = false;
    bool bottomCalibrated = false;
    float bottomAngle = 0;
    uint32_t calibrationId = 0;
    bool calibrationAccepted = false;
    CalibrationError calibrationError = CalibrationError::None;
    ImuIssue issue = ImuIssue::Starting;
    float accelerationG = 0;
};

struct RangeData {
    float cm;
    bool valid;
    uint32_t ms;
};

struct ServoCommand {
    int angle;
    bool enabled;
    int manualDirection = 0; // +1: lift clockwise, -1: lower counterclockwise
    uint32_t holdMs = 0;
};

struct CalibrationRequest { uint8_t kind; uint32_t id; }; // 1: horizontal, 2: bottom
static bool calibrationPending = false;
static uint32_t calibrationRequestId = 0;
static lv_obj_t *calibrationLabel, *minimumLabel;

static QueueHandle_t imuQueue;
static QueueHandle_t rangeQueue;
static QueueHandle_t servoQueue;
static QueueHandle_t zeroQueue;
static QueueHandle_t controlQueue;
enum class ControlState { Disabled, NeedCalibration, SensorFault, Moving, Reached, Timeout, LowerLimit, UpperLimit, SensorPause, Stalled, AngleFault };
static lv_obj_t *controlStatus;
static lv_obj_t *bottleLabel;
static lv_obj_t *manualUp, *manualDown;
static lv_obj_t *manualStatus;
static int manualHeld = 0;

static TaskHandle_t sonarTaskHandle = nullptr;
static TaskHandle_t imuTaskHandle = nullptr, servoTaskHandle = nullptr, uiTaskHandle = nullptr;
static std::atomic<bool> sonarEnabled{true};
static std::atomic<uint32_t> echoEdges{0};
enum class ImuTestMode : uint8_t { Baseline, Priority, Quiet, Periodic, Recovery };
struct ImuMetrics {
    ImuTestMode mode = ImuTestMode::Baseline;
    uint32_t sinceMs = 0, attempts = 0, errors = 0, invalidAcceleration = 0;
    uint32_t intervals = 0, retries = 0, recovered = 0, busResets = 0;
    uint32_t timeoutErrors = 0, otherErrors = 0, deadlineMisses = 0;
    uint32_t maxIntervalUs = 0, maxReadUs = 0, maxWorkUs = 0;
    uint64_t intervalSumUs = 0, readSumUs = 0, waitSumUs = 0;
    uint32_t waits = 0, maxWaitUs = 0, maxBookkeepingUs = 0;
    unsigned imuStack = 0;
};
static QueueHandle_t metricsQueue, diagnosticQueue;
// Only imuTask writes this snapshot; other tasks read a copied queue item.
static ImuMetrics imuMetrics;

static void diagnosticTask(void *)
{
    char line[40]{};
    unsigned used = 0;
    uint32_t lastReport = 0, lastTicks = xTaskGetTickCount(), lastEdges = 0;
    for (;;) {
        while (Serial.available()) {
            const char c = Serial.read();
            if (c == '\r') continue;
            if (c != '\n') {
                if (used < sizeof(line)-1) line[used++] = c;
                continue;
            }
            line[used] = 0;
            ImuTestMode mode;
            bool recognized = true;
            if (!strcmp(line, "diag baseline")) mode = ImuTestMode::Baseline;
            else if (!strcmp(line, "diag priority")) mode = ImuTestMode::Priority;
            else if (!strcmp(line, "diag quiet")) mode = ImuTestMode::Quiet;
            else if (!strcmp(line, "diag periodic")) mode = ImuTestMode::Periodic;
            else if (!strcmp(line, "diag recovery")) mode = ImuTestMode::Recovery;
            else recognized = false;
            ControlState control;
            if (recognized) {
                if (xQueuePeek(controlQueue, &control, 0) == pdTRUE && control == ControlState::Disabled)
                    xQueueOverwrite(diagnosticQueue, &mode);
                else Serial.println("DIAG refused: disable servo first");
            }
            used = 0;
        }
        if (millis() - lastReport >= 5000) {
            ImuMetrics m;
            if (xQueuePeek(metricsQueue, &m, 0) == pdTRUE) {
                Serial.printf("TIMING tick_hz=%u ticks_5s=%lu echo_edges_5s=%lu retry=%lu recovered=%lu resets=%lu wait_avg_us=%lu wait_max_us=%lu bookkeeping_max_us=%lu\n",
                              unsigned(configTICK_RATE_HZ), (unsigned long)(xTaskGetTickCount()-lastTicks),
                              (unsigned long)(echoEdges.load()-lastEdges), (unsigned long)m.retries,
                              (unsigned long)m.recovered, (unsigned long)m.busResets,
                              (unsigned long)(m.waits ? m.waitSumUs/m.waits : 0),
                              (unsigned long)m.maxWaitUs, (unsigned long)m.maxBookkeepingUs);
                lastTicks = xTaskGetTickCount();
                lastEdges = echoEdges.load();
                Serial.printf("DIAG mode=%u seconds=%lu samples=%lu errors=%lu timeout=%lu other=%lu accel=%lu interval_avg_us=%lu interval_max_us=%lu read_avg_us=%lu read_max_us=%lu work_max_us=%lu missed=%lu stack_imu=%u stack_servo=%u stack_sonar=%u stack_ui=%u\n",
                    unsigned(m.mode), (unsigned long)((millis()-m.sinceMs)/1000),
                    (unsigned long)m.attempts, (unsigned long)m.errors, (unsigned long)m.timeoutErrors,
                    (unsigned long)m.otherErrors, (unsigned long)m.invalidAcceleration,
                    (unsigned long)(m.intervals ? m.intervalSumUs/m.intervals : 0),
                    (unsigned long)m.maxIntervalUs, (unsigned long)(m.attempts ? m.readSumUs/m.attempts : 0),
                    (unsigned long)m.maxReadUs, (unsigned long)m.maxWorkUs, (unsigned long)m.deadlineMisses,
                    m.imuStack, unsigned(uxTaskGetStackHighWaterMark(servoTaskHandle)),
                    unsigned(uxTaskGetStackHighWaterMark(sonarTaskHandle)), unsigned(uxTaskGetStackHighWaterMark(uiTaskHandle)));
            }
            lastReport = millis();
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

struct ImuCycle {
    uint32_t startUs = micros();
    uint32_t &previousUs;
    TickType_t &wake;
    bool periodic;
    ImuCycle(uint32_t &previous, TickType_t &lastWake, bool fixed)
        : previousUs(previous), wake(lastWake), periodic(fixed) {
        if (previousUs) {
            const uint32_t interval = startUs - previousUs;
            ++imuMetrics.intervals;
            imuMetrics.intervalSumUs += interval;
            imuMetrics.maxIntervalUs = max(imuMetrics.maxIntervalUs, interval);
        }
        previousUs = startUs;
    }
    ~ImuCycle() {
        const uint32_t work = micros() - startUs;
        imuMetrics.maxWorkUs = max(imuMetrics.maxWorkUs, work);
        imuMetrics.imuStack = uxTaskGetStackHighWaterMark(nullptr);
        xQueueOverwrite(metricsQueue, &imuMetrics);
        const uint32_t waitStart = micros();
        imuMetrics.maxBookkeepingUs = max(imuMetrics.maxBookkeepingUs, waitStart-startUs-work);
        if (periodic) {
            // Do not issue a burst of back-to-back reads after a timed-out transaction.
            if (xTaskGetTickCount() - wake >= pdMS_TO_TICKS(20)) {
                ++imuMetrics.deadlineMisses;
                wake = xTaskGetTickCount();
            }
            vTaskDelayUntil(&wake, pdMS_TO_TICKS(20));
        } else vTaskDelay(pdMS_TO_TICKS(20));
        const uint32_t waited = micros()-waitStart;
        ++imuMetrics.waits;
        imuMetrics.waitSumUs += waited;
        imuMetrics.maxWaitUs = max(imuMetrics.maxWaitUs, waited);
    }
};

// -----------------------------------------------------------------------------
// Kijelző és LVGL
// Kizárólag a UI task használja ezeket.
// -----------------------------------------------------------------------------

static TFT_eSPI tft;

alignas(4) static uint16_t pixels[cfg::width * 10];
alignas(4) static uint16_t pixelsNext[cfg::width * 10];
static bool displayFlushPending = false;

static lv_display_t *display = nullptr;
static lv_indev_t *touchInput = nullptr;

static lv_obj_t *servoLabel;
static lv_obj_t *imuLabel;
static lv_obj_t *rangeLabel;
static lv_obj_t *slider;
static lv_obj_t *servoSwitch;

static uint32_t lvglTick()
{
    return millis();
}

static void fatal(const char *message)
{
    Serial.println(message);

    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

// -----------------------------------------------------------------------------
// HC-SR04: visszhang mérése élmegszakítással
// -----------------------------------------------------------------------------

static portMUX_TYPE echoMux = portMUX_INITIALIZER_UNLOCKED;

static volatile bool echoArmed = false;
static volatile bool sawRise = false;
static volatile uint32_t riseUs = 0;

static void IRAM_ATTR echoISR()
{
    echoEdges.fetch_add(1, std::memory_order_relaxed);
    const uint32_t now = micros();
    const bool high =
        gpio_get_level(static_cast<gpio_num_t>(cfg::echo));

    uint32_t pulse = 0;

    portENTER_CRITICAL_ISR(&echoMux);

    if (echoArmed) {
        if (high && !sawRise) {
            riseUs = now;
            sawRise = true;
        }
        else if (!high && sawRise) {
            pulse = now - riseUs;
            echoArmed = false;
        }
    }

    portEXIT_CRITICAL_ISR(&echoMux);

    if (pulse != 0) {
        BaseType_t wake = pdFALSE;

        xTaskNotifyFromISR(
            sonarTaskHandle,
            pulse,
            eSetValueWithOverwrite,
            &wake
        );

        if (wake == pdTRUE) {
            portYIELD_FROM_ISR();
        }
    }
}

static void sonarTask(void *)
{
    sonarTaskHandle = xTaskGetCurrentTaskHandle();

    pinMode(cfg::trig, OUTPUT);
    digitalWrite(cfg::trig, LOW);

    pinMode(cfg::echo, INPUT);

    attachInterrupt(
        digitalPinToInterrupt(cfg::echo),
        echoISR,
        CHANGE
    );

    TickType_t lastWake = xTaskGetTickCount();
    bool interruptAttached = true;

    for (;;) {
        if (!sonarEnabled.load()) {
            if (interruptAttached) {
                detachInterrupt(digitalPinToInterrupt(cfg::echo));
                interruptAttached = false;
            }
            vTaskDelay(pdMS_TO_TICKS(80));
            lastWake = xTaskGetTickCount();
            continue;
        }
        if (!interruptAttached) {
            attachInterrupt(digitalPinToInterrupt(cfg::echo), echoISR, CHANGE);
            interruptAttached = true;
        }
        uint32_t pulse = 0;

        // Esetleges régi értesítés törlése.
        xTaskNotifyWait(0, UINT32_MAX, &pulse, 0);

        portENTER_CRITICAL(&echoMux);
        sawRise = false;
        echoArmed = true;
        portEXIT_CRITICAL(&echoMux);

        digitalWrite(cfg::trig, HIGH);
        delayMicroseconds(10);
        digitalWrite(cfg::trig, LOW);

        // Csak ez a task várakozik, a UI közben futhat.
        const bool received =
            xTaskNotifyWait(
                0,
                UINT32_MAX,
                &pulse,
                pdMS_TO_TICKS(30)
            ) == pdTRUE;

        portENTER_CRITICAL(&echoMux);
        echoArmed = false;
        portEXIT_CRITICAL(&echoMux);

        const float cm = pulse * 0.0343f / 2.0f;

        RangeData value {
            cm,
            received && cm >= 2.0f && cm <= 400.0f,
            millis()
        };

        xQueueOverwrite(rangeQueue, &value);

        vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(80));
    }
}

// -----------------------------------------------------------------------------
// MPU6050: I2C kommunikáció
// -----------------------------------------------------------------------------

static uint8_t lastI2cStatus = 0;
static size_t lastI2cBytes = 0;
static esp_err_t lastI2cReadError = ESP_OK;

static bool readRegsOnce(
    uint8_t address,
    uint8_t reg,
    uint8_t *data,
    uint8_t count)
{
    lastI2cBytes = 0;
    lastI2cReadError = i2cWrite(0, address, &reg, 1, 50);
    lastI2cStatus = lastI2cReadError == ESP_OK ? 0 : 4;
    if (lastI2cReadError != ESP_OK) return false;
    // Same locked HAL used by Wire, retaining the actual ESP-IDF error code.
    lastI2cReadError = i2cRead(0, address, data, count, 50, &lastI2cBytes);
    if (lastI2cBytes != count) {
        return false;
    }

    return true;
}

static bool readRegs(uint8_t address, uint8_t reg, uint8_t *data, uint8_t count)
{
    if (readRegsOnce(address, reg, data, count)) return true;
    if (imuMetrics.mode != ImuTestMode::Recovery) return false;
    ++imuMetrics.retries;
    auto bus = static_cast<i2c_master_bus_handle_t>(i2cBusHandle(0));
    if (bus && i2c_master_bus_reset(bus) == ESP_OK) ++imuMetrics.busResets;
    vTaskDelay(pdMS_TO_TICKS(2));
    if (!readRegsOnce(address, reg, data, count)) return false;
    ++imuMetrics.recovered;
    return true;
}

static bool writeReg(
    uint8_t address,
    uint8_t reg,
    uint8_t value)
{
    Wire.beginTransmission(address);
    Wire.write(reg);
    Wire.write(value);

    return Wire.endTransmission() == 0;
}

static uint8_t initMpu()
{
    for (uint8_t address : {uint8_t(0x68), uint8_t(0x69)}) {
        uint8_t id = 0;

        if (!readRegs(address, 0x75, &id, 1)) {
            continue;
        }

        if ((id & 0x7E) != 0x68) {
            continue;
        }

        // Felébresztés, PLL órajel.
        if (!writeReg(address, 0x6B, 0x01)) {
            continue;
        }

        vTaskDelay(pdMS_TO_TICKS(100));

        if (
            writeReg(address, 0x1A, 0x04) && // Aluláteresztő szűrő
            writeReg(address, 0x19, 19)   && // 50 Hz mintavétel
            writeReg(address, 0x1B, 0x00) && // Gyro: +/-250 fok/s
            writeReg(address, 0x1C, 0x00)    // Accel: +/-2g
        ) {
            return address;
        }
    }

    return 0;
}

static void imuTask(void *)
{
    Wire.begin(cfg::sda, cfg::scl, cfg::imuI2cHz);
    Wire.setTimeOut(50);

    uint8_t address = 0;
    unsigned consecutiveI2cFailures = 0;
    uint32_t i2cErrors = 0, lastI2cLogMs = 0;

    bool calibrated = false, bottomCalibrated = false;
    float bottomAngle = 0;
    CalibrationRequest pending{};
    uint32_t requestStart = 0, calibrationId = 0;
    bool calibrationAccepted = false;
    unsigned stableSamples = 0;
    bool calibrationHadI2cGap = false, calibrationHadMovement = false;
    float windowMinX = 0, windowMaxX = 0, windowMinY = 0, windowMaxY = 0;
    float sumX = 0, sumY = 0;
    uint32_t lastValidMs = 0;
    CalibrationError calibrationError = CalibrationError::None;
    bool filtered = false;
    float x = 0;
    float y = 0;
    float zeroX = 0;
    float zeroY = 0;

    ImuTestMode mode = ImuTestMode::Recovery;
    imuMetrics.mode = mode;
    uint32_t previousSampleUs = 0;
    TickType_t sampleWake = xTaskGetTickCount();
    imuMetrics.sinceMs = millis();
    for (;;) {
        ImuTestMode nextMode;
        if (xQueueReceive(diagnosticQueue, &nextMode, 0) == pdTRUE) {
            mode = nextMode;
            vTaskPrioritySet(nullptr, mode == ImuTestMode::Baseline ? 1 : 3);
            sonarEnabled.store(mode != ImuTestMode::Quiet);
            imuMetrics = {};
            imuMetrics.mode = mode;
            imuMetrics.sinceMs = millis();
            previousSampleUs = 0;
            sampleWake = xTaskGetTickCount();
            Serial.printf("DIAG START mode=%u priority=%u sonar=%d periodic=%d\n", unsigned(mode),
                          unsigned(uxTaskPriorityGet(nullptr)), sonarEnabled.load(), (mode == ImuTestMode::Periodic || mode == ImuTestMode::Recovery));
        }
        // Exclude probe/reinitialization from the sample timing statistics.
        if (address == 0) previousSampleUs = 0;
        ImuCycle cycle(previousSampleUs, sampleWake,
                       mode == ImuTestMode::Periodic || mode == ImuTestMode::Recovery);
        CalibrationRequest incoming;
        if (xQueueReceive(zeroQueue, &incoming, 0) == pdTRUE) {
            pending = incoming;
            requestStart = millis();
            stableSamples = 0;
            calibrationHadI2cGap = calibrationHadMovement = false;
        }
        if (pending.id && pending.kind == 2 && !calibrated) {
            calibrationId = pending.id;
            calibrationAccepted = false;
            calibrationError = CalibrationError::ZeroRequired;
            pending = {};
        }
        if (pending.id && millis() - requestStart > cfg::calibrationTimeoutMs) {
            calibrationId = pending.id;
            calibrationAccepted = false;
            ControlState control;
            if (lastValidMs == 0 || millis() - lastValidMs > cfg::imuTimeoutMs)
                calibrationError = CalibrationError::Sensor;
            else if (xQueuePeek(controlQueue, &control, 0) != pdTRUE || control != ControlState::Disabled)
                calibrationError = CalibrationError::MotorEnabled;
            else if (calibrationHadI2cGap && !calibrationHadMovement)
                calibrationError = CalibrationError::Sensor;
            else calibrationError = CalibrationError::Unstable;
            Serial.printf("Calibration timeout: samples=%u gaps=%d movement=%d spreadX=%.2f spreadY=%.2f\n",
                          stableSamples, calibrationHadI2cGap, calibrationHadMovement,
                          windowMaxX-windowMinX, windowMaxY-windowMinY);
            pending = {};
        }
        if (address == 0) {
            address = initMpu();

            if (address == 0) {
                if (pending.id) calibrationHadI2cGap = true;
                stableSamples = 0;
                ImuData bad {0, 0, false, millis(), calibrated, bottomCalibrated,
                             bottomAngle, calibrationId, calibrationAccepted, calibrationError};
                bad.issue = ImuIssue::I2c;
                xQueueOverwrite(imuQueue, &bad);

                vTaskDelay(pdMS_TO_TICKS(1000));
                continue;
            }
        }

        uint8_t bytes[14];

        const uint32_t readStartUs = micros();
        const bool readOk = readRegs(address, 0x3B, bytes, sizeof(bytes));
        const uint32_t readUs = micros() - readStartUs;
        ++imuMetrics.attempts;
        imuMetrics.readSumUs += readUs;
        imuMetrics.maxReadUs = max(imuMetrics.maxReadUs, readUs);
        if (!readOk) {
            ++imuMetrics.errors;
            if (lastI2cReadError == ESP_ERR_TIMEOUT || lastI2cStatus == 5) ++imuMetrics.timeoutErrors;
            else ++imuMetrics.otherErrors;
            ++i2cErrors;
            // Keep the configured device after an isolated failure; pause the motor
            // through an invalid snapshot, then retry on the next sampling cycle.
            if (++consecutiveI2cFailures >= 3) {
                address = 0;
                consecutiveI2cFailures = 0;
            }
            if (i2cErrors == 1 || millis() - lastI2cLogMs >= 1000) {
                Serial.printf("MPU I2C failures=%lu status=%u bytes=%u/14 error=%s read_us=%lu\n",
                              (unsigned long)i2cErrors, lastI2cStatus, unsigned(lastI2cBytes),
                              esp_err_to_name(lastI2cReadError), (unsigned long)readUs);
                lastI2cLogMs = millis();
            }
            if (pending.id) calibrationHadI2cGap = true;
            // An isolated missing packet is not evidence of movement.
            // Retain the calibration window only across a short bounded gap.
            if (lastValidMs == 0 || millis() - lastValidMs > cfg::calibrationMaxGapMs) {
                filtered = false;
                stableSamples = 0;
            }

            ImuData bad {0, 0, false, millis(), calibrated, bottomCalibrated,
                             bottomAngle, calibrationId, calibrationAccepted, calibrationError};
            bad.issue = ImuIssue::I2c;
            xQueueOverwrite(imuQueue, &bad);
            continue;
        }
        consecutiveI2cFailures = 0;

        auto readWord = [&bytes](int index) -> int16_t {
            return static_cast<int16_t>(
                (uint16_t(bytes[index]) << 8) |
                bytes[index + 1]
            );
        };

        const float ax = readWord(0) / 16384.0f;
        const float ay = readWord(2) / 16384.0f;
        const float az = readWord(4) / 16384.0f;

        const float norm =
            sqrtf(ax * ax + ay * ay + az * az);

        // Durva mozgásellenőrzés, nem teljes szenzorfúzió.
        const bool valid = norm > 0.85f && norm < 1.15f;
        if (!valid) ++imuMetrics.invalidAcceleration;

        if (valid) {
            if (lastValidMs == 0 || millis() - lastValidMs > cfg::calibrationMaxGapMs) {
                stableSamples = 0;
                filtered = false;
            }
            const float newX =
                atan2f(ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG;

            const float newY =
                atan2f(ay, sqrtf(ax * ax + az * az)) * RAD_TO_DEG;

            if (!filtered) {
                x = newX;
                y = newY;
                filtered = true;
            }
            else {
                x += 0.25f * (newX - x);
                y += 0.25f * (newY - y);
            }

            lastValidMs = millis();
            ControlState control;
            const bool motorStopped = xQueuePeek(controlQueue, &control, 0) == pdTRUE &&
                                      control == ControlState::Disabled;
            if (!pending.id || !motorStopped) {
                stableSamples = 0;
            } else {
                // Use an absolute window of RAW tilt samples: no gyro-zero bias
                // dependency, and slow drift cannot pass a per-sample delta check.
                if (stableSamples == 0) {
                    windowMinX = windowMaxX = newX;
                    windowMinY = windowMaxY = newY;
                    sumX = sumY = 0;
                }
                windowMinX = min(windowMinX, newX);
                windowMaxX = max(windowMaxX, newX);
                windowMinY = min(windowMinY, newY);
                windowMaxY = max(windowMaxY, newY);
                if (windowMaxX - windowMinX > cfg::calibrationSpreadDeg ||
                    windowMaxY - windowMinY > cfg::calibrationSpreadDeg) {
                    windowMinX = windowMaxX = newX;
                    windowMinY = windowMaxY = newY;
                    sumX = sumY = 0;
                    stableSamples = 0;
                    calibrationHadMovement = true;
                }
                sumX += newX;
                sumY += newY;
                ++stableSamples;
            }
            if (pending.id && stableSamples >= cfg::calibrationSamples && motorStopped) {
                const float meanX = sumX / stableSamples;
                const float meanY = sumY / stableSamples;
                calibrationId = pending.id;
                calibrationAccepted = false;
                calibrationError = CalibrationError::None;
                if (pending.kind == 1) {
                    zeroX = meanX;
                    zeroY = meanY;
                    calibrated = true;
                    // Changing horizontal zero invalidates the old bottom reference.
                    bottomCalibrated = false;
                    calibrationAccepted = true;
                } else if (pending.kind == 2 && calibrated) {
                    const float bottom = cfg::bottleAngleSign *
                        (cfg::bottleUsesX ? meanX - zeroX : meanY - zeroY);
                    const int minimum = int(ceilf(bottom + cfg::lowerLimitMarginDeg));
                    if (minimum >= cfg::servoMinDeg && minimum < cfg::servoMaxDeg) {
                        bottomAngle = bottom;
                        bottomCalibrated = true;
                        calibrationAccepted = true;
                    } else calibrationError = CalibrationError::OutOfRange;
                }
                pending = {};
            }
        }
        else {
            filtered = false;
            stableSamples = 0;
            if (pending.id) calibrationHadMovement = true;
        }

        ImuData value {
            x - zeroX,
            y - zeroY,
            valid,
            millis(),
            calibrated,
            bottomCalibrated,
            bottomAngle,
            calibrationId,
            calibrationAccepted,
            calibrationError,
            valid ? ImuIssue::None : ImuIssue::Acceleration,
            norm
        };

        xQueueOverwrite(imuQueue, &value);

    }
}

// -----------------------------------------------------------------------------
// Szervó: Arduino-ESP32 3.x LEDC API
// -----------------------------------------------------------------------------

// All PWM writes belong to this task. IMU snapshots are peeked, never consumed.
static float bottleAngle(const ImuData &imu)
{
    return cfg::bottleAngleSign * (cfg::bottleUsesX ? imu.tiltX : imu.tiltY);
}

static int minimumTarget(const ImuData &imu)
{
    return imu.bottomCalibrated
        ? max(cfg::servoMinDeg, int(ceilf(imu.bottomAngle + cfg::lowerLimitMarginDeg)))
        : cfg::servoMinDeg;
}

static void servoTask(void *)
{
    if (!ledcAttach(cfg::servo, 50, 16)) fatal("LEDC init failed");
    auto pulse = [](int us) {
        ledcWrite(cfg::servo, (uint32_t(us) * 65535UL) / 20000UL);
    };
    pulse(cfg::servoNeutralUs);
    ServoCommand command{0, false};
    bool stopped = true, tracking = false, sensorPaused = false;
    ControlState fault = ControlState::Disabled;
    ControlState previousState = ControlState::Disabled;
    uint32_t moveStart = millis(), progressMs = millis(), badSensorStart = millis();
    float bestDistance = 0;
    unsigned recoverySamples = 0;
    uint32_t recoverySampleMs = 0;
    for (;;) {
        ServoCommand next;
        if (xQueueReceive(servoQueue, &next, 0) == pdTRUE) {
            if (!next.enabled) fault = ControlState::Disabled;
            if (next.angle != command.angle || next.enabled != command.enabled ||
                next.manualDirection != command.manualDirection) {
                stopped = false;
                tracking = false;
            }
            command = next;
        }
        // Dead-man timeout: a stalled UI or lost touch must not leave the motor running.
        if (command.manualDirection && millis() - command.holdMs > cfg::manualHoldTimeoutMs) {
            command.enabled = false;
            tracking = false;
        }
        ImuData imu{};
        ControlState state = ControlState::Disabled;
        int us = cfg::servoNeutralUs;
        bool fresh = xQueuePeek(imuQueue, &imu, 0) == pdTRUE &&
            imu.valid && millis() - imu.ms < cfg::imuTimeoutMs;
        if (!fresh) recoverySamples = 0;
        else if (sensorPaused) {
            if (imu.ms != recoverySampleMs) {
                recoverySampleMs = imu.ms;
                ++recoverySamples;
            }
            // Do not chatter between drive and neutral on alternating bad/good samples.
            fresh = recoverySamples >= cfg::sensorRecoverySamples;
        }
        if (command.enabled && command.manualDirection) {
            // Direct hold-to-run mode: independent of IMU, calibration and auto faults.
            sensorPaused = false;
            recoverySamples = 0;
            tracking = false;
            const int drive = min(cfg::manualDriveUs,
                                  min(cfg::servoMaxUs - cfg::servoNeutralUs,
                                      cfg::servoNeutralUs - cfg::servoMinUs));
            const bool belowNeutral = (command.manualDirection > 0) == cfg::servoClockwiseBelowNeutral;
            us += belowNeutral ? -drive : drive;
            state = ControlState::Moving;
        } else if (command.enabled) {
            if (fault != ControlState::Disabled) state = fault;
            else if (!fresh) {
                // Stop immediately, but automatically resume after a short vibration glitch.
                if (!sensorPaused) badSensorStart = millis();
                sensorPaused = true;
                state = ControlState::SensorPause;
                if (millis() - badSensorStart >= cfg::sensorFaultDelayMs)
                    state = fault = ControlState::SensorFault;
            }
            else if (!imu.calibrated || !imu.bottomCalibrated)
                state = fault = ControlState::NeedCalibration;
            else {
                if (sensorPaused) {
                    // Paused time must not count as a stalled motor.
                    progressMs = millis();
                    const int resumeTarget = constrain(command.angle, minimumTarget(imu), cfg::servoMaxDeg);
                    bestDistance = fabsf(resumeTarget - bottleAngle(imu));
                }
                sensorPaused = false;
                recoverySamples = 0;
                const float angle = bottleAngle(imu);
                const int target = constrain(command.angle, minimumTarget(imu), cfg::servoMaxDeg);
                const float error = target - angle;
                const float distance = fabsf(error);
                if (distance <= cfg::stopToleranceDeg) stopped = true;
                else if (distance > cfg::restartToleranceDeg && stopped) {
                    stopped = false;
                    tracking = false;
                }
                if (!stopped && !tracking) {
                    tracking = true;
                    moveStart = progressMs = millis();
                    bestDistance = distance;
                }
                if (distance <= bestDistance - cfg::progressStepDeg) {
                    bestDistance = distance;
                    progressMs = millis();
                }
                if (error < 0 && angle <= minimumTarget(imu) + cfg::stopToleranceDeg) {
                    stopped = true;
                    state = ControlState::LowerLimit;
                } else if (error > 0 && angle >= cfg::servoMaxDeg - cfg::stopToleranceDeg) {
                    stopped = true;
                    state = ControlState::UpperLimit;
                } else if (stopped) {
                    tracking = false;
                    state = ControlState::Reached;
                } else if (angle < cfg::servoMinDeg - 5 || angle > cfg::servoMaxDeg + 5) {
                    state = fault = ControlState::AngleFault;
                } else if (millis() - moveStart > cfg::moveTimeoutMs) {
                    state = fault = ControlState::Timeout;
                } else if (millis() - progressMs > cfg::noProgressTimeoutMs) {
                    state = fault = ControlState::Stalled;
                } else {
                    state = ControlState::Moving;
                    const int drive = constrain(int(distance * cfg::servoGainUsPerDeg),
                                                cfg::servoMinDriveUs,
                                                min(cfg::servoMaxUs - cfg::servoNeutralUs,
                                                    cfg::servoNeutralUs - cfg::servoMinUs));
                    const bool liftClockwise = error > 0;
                    const bool belowNeutral = liftClockwise == cfg::servoClockwiseBelowNeutral;
                    us += belowNeutral ? -drive : drive;
                }
            }
        } else {
            sensorPaused = false;
            tracking = false;
        }
        pulse(us);
        if (state != previousState) {
            Serial.printf("Control state=%u target=%d angle=%.1f pulse=%d issue=%u accel=%.2fg ms=%lu\n",
                          unsigned(state), command.angle, bottleAngle(imu), us,
                          unsigned(imu.issue), imu.accelerationG,
                          (unsigned long)millis());
            previousState = state;
        }
        xQueueOverwrite(controlQueue, &state);
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

// -----------------------------------------------------------------------------
// LVGL 9 kijelző- és érintéskezelés
// -----------------------------------------------------------------------------

static void finishDisplayFlush(lv_display_t *disp)
{
    if (!displayFlushPending) return;
    displayDmaWait(); // Blocks the UI task on a queue, not the CPU in a spin loop.
    displayFlushPending = false;
    lv_display_flush_ready(disp);
}

static void flushDisplay(lv_display_t *disp, const lv_area_t *area, uint8_t *pixelMap)
{
    finishDisplayFlush(disp);
    displayDmaFlush(area->x1, area->y1, area->x2-area->x1+1, area->y2-area->y1+1,
                    reinterpret_cast<const uint16_t *>(pixelMap));
    displayFlushPending = true;
}

static void readTouch(lv_indev_t *, lv_indev_data_t *data)
{
    uint16_t x;
    uint16_t y;

    finishDisplayFlush(display);
    const bool touched = displayDmaTouch(&x, &y);
    if (touched) tft.convertRawXY(&x, &y); // Pure coordinate math, no Arduino SPI access.
    if (touched && x < cfg::width && y < cfg::height) {
        data->state = LV_INDEV_STATE_PRESSED;
        data->point.x = x;
        data->point.y = y;
    }
    else {
        data->state = LV_INDEV_STATE_RELEASED;
    }
}

static void touchCalibration()
{
    Preferences preferences;
    preferences.begin("touch", false);

    uint16_t calibration[5];

    const bool stored =
        preferences.getBytesLength("data") == sizeof(calibration) &&
        preferences.getInt("rotation", -1) == cfg::rotation;

    if (stored && !cfg::forceTouchCalibration) {
        preferences.getBytes(
            "data",
            calibration,
            sizeof(calibration)
        );

        tft.setTouch(calibration);
    }
    else {
        tft.fillScreen(TFT_BLACK);
        tft.setTextColor(TFT_WHITE, TFT_BLACK);

        tft.drawString(
            "Touch each corner target",
            70,
            130,
            2
        );

        tft.calibrateTouch(
            calibration,
            TFT_MAGENTA,
            TFT_BLACK,
            15
        );

        preferences.putBytes(
            "data",
            calibration,
            sizeof(calibration)
        );

        preferences.putInt("rotation", cfg::rotation);
    }

    preferences.end();
}

// -----------------------------------------------------------------------------
// Felhasználói felület
// -----------------------------------------------------------------------------

static lv_obj_t *labelAt(
    lv_obj_t *parent,
    const char *text,
    int x,
    int y)
{
    lv_obj_t *label = lv_label_create(parent);

    lv_label_set_text(label, text);
    lv_obj_set_pos(label, x, y);

    return label;
}

static void sendServo(lv_event_t *)
{
    manualHeld = 0;
    ServoCommand command {
        static_cast<int>(lv_slider_get_value(slider)),
        (lv_obj_get_state(servoSwitch) & LV_STATE_CHECKED) != 0
    };

    lv_label_set_text_fmt(
        servoLabel,
        "Cel dolesszog: %d fok",
        command.angle
    );

    xQueueOverwrite(servoQueue, &command);
}

static void stopManual(lv_event_t *)
{
    if (!manualHeld) return;
    manualHeld = 0;
    ServoCommand command{0, false};
    xQueueOverwrite(servoQueue, &command);
}

static void manualEvent(lv_event_t *event)
{
    const lv_event_code_t code = lv_event_get_code(event);
    if (code == LV_EVENT_RELEASED || code == LV_EVENT_PRESS_LOST) {
        stopManual(nullptr);
        return;
    }
    if (code != LV_EVENT_PRESSED && code != LV_EVENT_PRESSING) return;
    const int direction = lv_event_get_user_data(event) == manualUp ? 1 : -1;
    if (code == LV_EVENT_PRESSED) {
        // Manual control takes over; automatic mode stays off after release.
        lv_obj_remove_state(servoSwitch, LV_STATE_CHECKED);
        manualHeld = direction;
    }
    if (manualHeld != direction) return;
    ServoCommand command{0, true, direction, millis()};
    xQueueOverwrite(servoQueue, &command);
}

static void calibrateTilt(lv_event_t *event)
{
    if (calibrationPending) return;
    lv_obj_remove_state(servoSwitch, LV_STATE_CHECKED);
    sendServo(nullptr);
    lv_obj_add_state(servoSwitch, LV_STATE_DISABLED);
    const uint8_t kind = lv_event_get_user_data(event) ? 2 : 1;
    CalibrationRequest request{kind, ++calibrationRequestId};
    calibrationPending = true;
    lv_label_set_text(calibrationLabel, "Meres: tartsd mozdulatlanul...");
    xQueueOverwrite(zeroQueue, &request);
}

static void updateReadings(lv_timer_t *)
{
    ImuData imu;
    RangeData range;
    ControlState state;
    if (xQueuePeek(controlQueue, &state, 0) == pdTRUE) {
        const char *text = "Kikapcsolva";
        switch (state) {
        case ControlState::NeedCalibration: text = "Kalibrald a nullat ES az also pontot"; break;
        case ControlState::SensorFault: text = "MPU hiba: leallitva, KI/BE"; break;
        case ControlState::LowerLimit: text = "Also hatar: leengedes tiltva"; break;
        case ControlState::Moving: text = "Mozgas a celhoz"; break;
        case ControlState::Reached: text = "Cel elerve / holtsav"; break;
        case ControlState::Timeout: text = "120 s idokorlat: ellenorzes, KI/BE"; break;
        case ControlState::UpperLimit: text = "Felso hatar: emeles tiltva"; break;
        case ControlState::SensorPause: text = "MPU meresre var, motor all"; break;
        case ControlState::Stalled: text = "10 s nincs kozeledes: KI/BE"; break;
        case ControlState::AngleFault: text = "Szog tartomanyon kivul: KI/BE"; break;
        default: break;
        }
        lv_label_set_text(controlStatus, text);
        lv_label_set_text(manualStatus, text);
    }

    if (xQueuePeek(imuQueue, &imu, 0) == pdTRUE) {
        if (calibrationPending && imu.calibrationId == calibrationRequestId) {
            calibrationPending = false;
            lv_obj_remove_state(servoSwitch, LV_STATE_DISABLED);
            const char *message = "Kalibracio OK";
            if (!imu.calibrationAccepted) {
                switch (imu.calibrationError) {
                case CalibrationError::Sensor: message = "Hiba: MPU adatkieses / I2C"; break;
                case CalibrationError::Unstable: message = "Hiba: ingadozo szog, tamaszd ki"; break;
                case CalibrationError::MotorEnabled: message = "Hiba: motor nem allt le"; break;
                case CalibrationError::ZeroRequired: message = "Eloszor: Vizszintes = 0 fok!"; break;
                case CalibrationError::OutOfRange: message = "Hiba: also pont tartomanyon kivul"; break;
                default: message = "Kalibracios hiba"; break;
                }
            }
            lv_label_set_text(calibrationLabel, message);
            Serial.printf("Calibration id=%lu accepted=%d reason=%u\n",
                          (unsigned long)imu.calibrationId, imu.calibrationAccepted,
                          unsigned(imu.calibrationError));
        }
    }

    static ImuData lastGood{};
    static bool haveGood = false;
    const bool received = xQueuePeek(imuQueue, &imu, 0) == pdTRUE;
    const ImuIssue issue = received ? imu.issue : ImuIssue::Starting;
    const bool live = received && imu.valid && millis() - imu.ms < cfg::imuTimeoutMs;
    if (live) { lastGood = imu; haveGood = true; }
    if (haveGood && millis() - lastGood.ms < 500) {
        imu = lastGood;
        const int minimum = minimumTarget(imu);
        const int oldTarget = lv_slider_get_value(slider);
        lv_slider_set_range(slider, minimum, cfg::servoMaxDeg);
        if (oldTarget != lv_slider_get_value(slider)) sendServo(nullptr);
        if (imu.bottomCalibrated) {
            lv_label_set_text_fmt(minimumLabel, "Min: %d fok", minimum);
        } else lv_label_set_text(minimumLabel, "Min: kalibralas kell");
        char bottleText[64];
        snprintf(bottleText, sizeof(bottleText), "Palack: %.1f fok%s", bottleAngle(imu),
                 !live ? " (utolso jo meres)" : (imu.calibrated ? "" : " (nullazas kell)"));
        lv_label_set_text(bottleLabel, bottleText);
        char text[96];

        snprintf(
            text,
            sizeof(text),
            "Doles X: %.1f fok\nDoles Y: %.1f fok",
            imu.tiltX,
            imu.tiltY
        );

        lv_label_set_text(imuLabel, text);
    }
    else {
        const char *reason = "MPU indulas / nincs friss adat";
        if (issue == ImuIssue::I2c) reason = "MPU I2C kommunikacios hiba";
        else if (issue == ImuIssue::Acceleration) reason = "MPU gyorsulas: rezges / mozgas";
        lv_label_set_text(bottleLabel, reason);
        char diagnostic[96];
        snprintf(diagnostic, sizeof(diagnostic), "%s\nGyorsulas: %.2f g (jo: 0.85-1.15)",
                 reason, received ? imu.accelerationG : 0.0f);
        lv_label_set_text(imuLabel, diagnostic);
    }

    if (
        xQueuePeek(rangeQueue, &range, 0) == pdTRUE &&
        range.valid &&
        millis() - range.ms < 500
    ) {
        char text[64];

        snprintf(
            text,
            sizeof(text),
            "Tavolsag: %.1f cm",
            range.cm
        );

        lv_label_set_text(rangeLabel, text);
    }
    else {
        lv_label_set_text(
            rangeLabel,
            "Tavolsag: nincs ervenyes visszhang"
        );
    }
}

static void createUi()
{
    // LVGL 9: a létrehozás és a fülsáv beállítása külön történik.
    lv_obj_t *tabs = lv_tabview_create(lv_screen_active());

    lv_tabview_set_tab_bar_position(tabs, LV_DIR_TOP);
    lv_tabview_set_tab_bar_size(tabs, 42);

    lv_obj_t *control =
        lv_tabview_add_tab(tabs, "Vezerles");

    lv_obj_t *sensors =
        lv_tabview_add_tab(tabs, "Szenzorok");
    lv_obj_t *manual = lv_tabview_add_tab(tabs, "Kezi");
    lv_obj_set_scrollable(manual, false);
    lv_obj_add_event_cb(tabs, stopManual, LV_EVENT_VALUE_CHANGED, nullptr);
    labelAt(manual, "Tartsd nyomva: forgatas. Elengedve: STOP.", 10, 10);
    manualUp = lv_button_create(manual);
    manualDown = lv_button_create(manual);
    lv_obj_set_size(manualUp, 195, 80);
    lv_obj_set_size(manualDown, 195, 80);
    lv_obj_set_pos(manualUp, 10, 55);
    lv_obj_set_pos(manualDown, 225, 55);
    lv_obj_t *upText = lv_label_create(manualUp);
    lv_label_set_text(upText, "EMELES / CW");
    lv_obj_center(upText);
    lv_obj_t *downText = lv_label_create(manualDown);
    lv_label_set_text(downText, "LEENGEDES / CCW");
    lv_obj_center(downText);
    lv_obj_add_event_cb(manualUp, manualEvent, LV_EVENT_ALL, manualUp);
    lv_obj_add_event_cb(manualDown, manualEvent, LV_EVENT_ALL, manualDown);
    manualStatus = labelAt(manual, "Kikapcsolva", 10, 225);
    labelAt(manual, "Kalibracio es MPU nelkul is mukodik.\nKezi modban nincsenek szoghatarok.\nAz automata mod kikapcsol kezi vezerleskor.", 10, 157);

    // LVGL 9.6: a korábbi flagmódosítás helyett dedikált setter.
    lv_obj_set_scrollable(control, false);
    lv_obj_set_scrollable(sensors, false);

    servoLabel = labelAt(control, "", 15, 8);

    slider = lv_slider_create(control);

    lv_obj_set_size(slider, 390, 24);
    lv_obj_set_pos(slider, 25, 62);

    lv_slider_set_range(
        slider,
        cfg::servoMinDeg,
        cfg::servoMaxDeg
    );

    lv_slider_set_value(
        slider,
        constrain(0, cfg::servoMinDeg, cfg::servoMaxDeg),
        LV_ANIM_OFF
    );

    lv_label_set_text_fmt(
        servoLabel,
        "Cel dolesszog: %d fok",
        static_cast<int>(lv_slider_get_value(slider))
    );

    lv_obj_add_event_cb(
        slider,
        sendServo,
        LV_EVENT_VALUE_CHANGED,
        nullptr
    );

    lv_label_set_text_fmt(
        minimumLabel = labelAt(control, "", 15, 98),
        "%d fok",
        cfg::servoMinDeg
    );

    lv_label_set_text_fmt(
        labelAt(control, "", 365, 98),
        "%d fok",
        cfg::servoMaxDeg
    );

    labelAt(control, "Szervo engedelyezese", 15, 143);

    servoSwitch = lv_switch_create(control);
    lv_obj_set_pos(servoSwitch, 310, 136);

    lv_obj_add_event_cb(
        servoSwitch,
        sendServo,
        LV_EVENT_VALUE_CHANGED,
        nullptr
    );

    bottleLabel = labelAt(control, "Palack: nullazas kell", 15, 183);
    controlStatus = labelAt(control, "Kikapcsolva", 15, 213);

    imuLabel = labelAt(
        sensors,
        "MPU6050 inditasa...",
        15,
        10
    );

    rangeLabel = labelAt(
        sensors,
        "HC-SR04 inditasa...",
        15,
        85
    );

    lv_obj_t *button = lv_button_create(sensors);

    lv_obj_set_size(button, 200, 45);
    lv_obj_set_pos(button, 15, 126);

    lv_obj_t *buttonText = lv_label_create(button);

    lv_label_set_text(buttonText, "Vizszintes = 0 fok");
    lv_obj_center(buttonText);

    lv_obj_add_event_cb(
        button,
        calibrateTilt,
        LV_EVENT_CLICKED,
        nullptr
    );

    lv_obj_t *bottomButton = lv_button_create(sensors);
    lv_obj_set_size(bottomButton, 200, 45);
    lv_obj_set_pos(bottomButton, 225, 126);
    lv_obj_t *bottomText = lv_label_create(bottomButton);
    lv_label_set_text(bottomText, "Legalul rogzites");
    lv_obj_center(bottomText);
    lv_obj_add_event_cb(bottomButton, calibrateTilt, LV_EVENT_CLICKED, bottomButton);
    calibrationLabel = labelAt(sensors, "Eloszor vizszintes, utana legalul.", 15, 182);
    labelAt(sensors, "Min = also pont + 5 fok.\nUjrainditas utan uj kalibracio kell.", 15, 207);

    lv_timer_create(updateReadings, 100, nullptr);
}

static void uiTask(void *)
{
    tft.init();
    tft.setRotation(cfg::rotation);

    touchCalibration();
    // Keep initialized panel and calibration, then give VSPI exclusively to ESP-IDF.
    tft.getSPIinstance().end();
    pinMode(TFT_CS, OUTPUT); digitalWrite(TFT_CS, HIGH);
    pinMode(TOUCH_CS, OUTPUT); digitalWrite(TOUCH_CS, HIGH);
    if (!displayDmaBegin()) fatal("Display DMA init failed");

    lv_init();
    lv_tick_set_cb(lvglTick);

    display = lv_display_create(cfg::width, cfg::height);

    if (display == nullptr) {
        fatal("LVGL display letrehozasa sikertelen.");
    }

    lv_display_set_color_format(
        display,
        LV_COLOR_FORMAT_RGB565
    );

    lv_display_set_buffers(
        display,
        pixels,
        pixelsNext,
        sizeof(pixels),
        LV_DISPLAY_RENDER_MODE_PARTIAL
    );

    lv_display_set_flush_cb(display, flushDisplay);
    lv_display_set_flush_wait_cb(display, finishDisplayFlush);

    touchInput = lv_indev_create();

    if (touchInput == nullptr) {
        fatal("LVGL input letrehozasa sikertelen.");
    }

    lv_indev_set_type(touchInput, LV_INDEV_TYPE_POINTER);
    lv_indev_set_display(touchInput, display);
    lv_indev_set_read_cb(touchInput, readTouch);

    createUi();

    for (;;) {
        if (displayFlushPending && displayDmaPoll()) finishDisplayFlush(display);
        lv_timer_handler();
        static uint32_t lastDmaReport = 0;
        if (millis() - lastDmaReport >= 10000) {
            Serial.printf("Display DMA completed transfers=%lu\n", (unsigned long)displayDmaTransfers());
            lastDmaReport = millis();
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

// -----------------------------------------------------------------------------
// Arduino belépési pontok
// -----------------------------------------------------------------------------

void setup()
{
    Serial.begin(115200);

    imuQueue = xQueueCreate(1, sizeof(ImuData));
    rangeQueue = xQueueCreate(1, sizeof(RangeData));
    servoQueue = xQueueCreate(1, sizeof(ServoCommand));
    zeroQueue = xQueueCreate(1, sizeof(CalibrationRequest));
    controlQueue = xQueueCreate(1, sizeof(ControlState));
    metricsQueue = xQueueCreate(1, sizeof(ImuMetrics));
    diagnosticQueue = xQueueCreate(1, sizeof(ImuTestMode));

    if (!imuQueue || !rangeQueue || !servoQueue || !zeroQueue || !controlQueue || !metricsQueue || !diagnosticQueue) {
        fatal("Queue letrehozasa sikertelen.");
    }

    if (
        xTaskCreatePinnedToCore(
            servoTask, "servo", 4096,
            nullptr, 2, &servoTaskHandle, 0
        ) != pdPASS ||

        xTaskCreatePinnedToCore(
            imuTask, "imu", 4096,
            nullptr, 3, &imuTaskHandle, 0
        ) != pdPASS ||

        xTaskCreatePinnedToCore(
            sonarTask, "sonar", 3072,
            nullptr, 2, nullptr, 0
        ) != pdPASS ||

        xTaskCreatePinnedToCore(
            uiTask, "ui", 8192,
            nullptr, 2, &uiTaskHandle, 1
        ) != pdPASS
    ) {
        fatal("Task letrehozasa sikertelen.");
    }
    if (xTaskCreatePinnedToCore(diagnosticTask, "diagnostic", 4096, nullptr, 1, nullptr, 1) != pdPASS)
        fatal("Diagnostic task failed");
}

void loop()
{
    vTaskDelay(pdMS_TO_TICKS(1000));
}
