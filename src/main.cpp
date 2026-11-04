#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <TFT_eSPI.h>
#include <lvgl.h>

#include <cmath>
#include <initializer_list>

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

struct ImuData {
    float tiltX;
    float tiltY;
    bool valid;
    uint32_t ms;
};

struct RangeData {
    float cm;
    bool valid;
    uint32_t ms;
};

struct ServoCommand {
    int angle;
    bool enabled;
};

static QueueHandle_t imuQueue;
static QueueHandle_t rangeQueue;
static QueueHandle_t servoQueue;
static QueueHandle_t zeroQueue;

static TaskHandle_t sonarTaskHandle = nullptr;

// -----------------------------------------------------------------------------
// Kijelző és LVGL
// Kizárólag a UI task használja ezeket.
// -----------------------------------------------------------------------------

static TFT_eSPI tft;

alignas(4) static uint16_t pixels[cfg::width * 10];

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

    for (;;) {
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

static bool readRegs(
    uint8_t address,
    uint8_t reg,
    uint8_t *data,
    uint8_t count)
{
    Wire.beginTransmission(address);
    Wire.write(reg);

    if (Wire.endTransmission(false) != 0) {
        return false;
    }

    if (Wire.requestFrom(address, count) != count) {
        return false;
    }

    for (uint8_t i = 0; i < count; ++i) {
        data[i] = Wire.read();
    }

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
    Wire.begin(cfg::sda, cfg::scl, 400000);
    Wire.setTimeOut(20);

    uint8_t address = 0;

    bool filtered = false;
    float x = 0;
    float y = 0;
    float zeroX = 0;
    float zeroY = 0;

    for (;;) {
        if (address == 0) {
            address = initMpu();

            if (address == 0) {
                ImuData bad {0, 0, false, millis()};
                xQueueOverwrite(imuQueue, &bad);

                vTaskDelay(pdMS_TO_TICKS(1000));
                continue;
            }
        }

        uint8_t bytes[14];

        if (!readRegs(address, 0x3B, bytes, sizeof(bytes))) {
            address = 0;
            filtered = false;

            ImuData bad {0, 0, false, millis()};
            xQueueOverwrite(imuQueue, &bad);

            continue;
        }

        auto word = [&bytes](int index) -> int16_t {
            return static_cast<int16_t>(
                (uint16_t(bytes[index]) << 8) |
                bytes[index + 1]
            );
        };

        const float ax = word(0) / 16384.0f;
        const float ay = word(2) / 16384.0f;
        const float az = word(4) / 16384.0f;

        const float norm =
            sqrtf(ax * ax + ay * ay + az * az);

        // Durva mozgásellenőrzés, nem teljes szenzorfúzió.
        const bool valid = norm > 0.85f && norm < 1.15f;

        if (valid) {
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

            uint8_t request;

            if (xQueueReceive(zeroQueue, &request, 0) == pdTRUE) {
                zeroX = x;
                zeroY = y;
            }
        }
        else {
            filtered = false;

            uint8_t discard;
            xQueueReceive(zeroQueue, &discard, 0);
        }

        ImuData value {
            x - zeroX,
            y - zeroY,
            valid,
            millis()
        };

        xQueueOverwrite(imuQueue, &value);

        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

// -----------------------------------------------------------------------------
// Szervó: Arduino-ESP32 3.x LEDC API
// -----------------------------------------------------------------------------

static void servoTask(void *)
{
    // Arduino-ESP32 3.x:
    // ledcAttach(GPIO, frekvencia, felbontás)
    if (!ledcAttach(cfg::servo, 50, 16)) {
        fatal("LEDC inicializalas sikertelen.");
    }

    // A ledcWrite első paramétere GPIO, nem csatornaszám!
    ledcWrite(cfg::servo, 0);

    ServoCommand command;

    for (;;) {
        if (
            xQueueReceive(
                servoQueue,
                &command,
                portMAX_DELAY
            ) != pdTRUE
        ) {
            continue;
        }

        if (!command.enabled) {
            ledcWrite(cfg::servo, 0);
            continue;
        }

        const int angle = constrain(
            command.angle,
            cfg::servoMinDeg,
            cfg::servoMaxDeg
        );

        const uint32_t pulseUs = map(
            angle,
            0,
            180,
            cfg::servoMinUs,
            cfg::servoMaxUs
        );

        const uint32_t duty =
            (pulseUs * 65535UL) / 20000UL;

        ledcWrite(cfg::servo, duty);
    }
}

// -----------------------------------------------------------------------------
// LVGL 9 kijelző- és érintéskezelés
// -----------------------------------------------------------------------------

static void flushDisplay(
    lv_display_t *disp,
    const lv_area_t *area,
    uint8_t *pixelMap)
{
    const uint32_t width = area->x2 - area->x1 + 1;
    const uint32_t height = area->y2 - area->y1 + 1;

    tft.startWrite();

    tft.setAddrWindow(
        area->x1,
        area->y1,
        width,
        height
    );

    tft.pushColors(
        reinterpret_cast<uint16_t *>(pixelMap),
        width * height,
        true
    );

    tft.endWrite();

    lv_display_flush_ready(disp);
}

static void readTouch(lv_indev_t *, lv_indev_data_t *data)
{
    uint16_t x;
    uint16_t y;

    if (
        tft.getTouch(&x, &y, 600) &&
        x < cfg::width &&
        y < cfg::height
    ) {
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
    ServoCommand command {
        static_cast<int>(lv_slider_get_value(slider)),
        (lv_obj_get_state(servoSwitch) & LV_STATE_CHECKED) != 0
    };

    lv_label_set_text_fmt(
        servoLabel,
        "Szervo parancs: %d fok",
        command.angle
    );

    xQueueOverwrite(servoQueue, &command);
}

static void zeroTilt(lv_event_t *)
{
    uint8_t request = 1;
    xQueueOverwrite(zeroQueue, &request);
}

static void updateReadings(lv_timer_t *)
{
    ImuData imu;
    RangeData range;

    if (
        xQueuePeek(imuQueue, &imu, 0) == pdTRUE &&
        imu.valid &&
        millis() - imu.ms < 500
    ) {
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
        lv_label_set_text(
            imuLabel,
            "Doles: nincs ervenyes meres\n"
            "Mozgas / MPU hiba / indulas"
        );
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
        constrain(90, cfg::servoMinDeg, cfg::servoMaxDeg),
        LV_ANIM_OFF
    );

    lv_label_set_text_fmt(
        servoLabel,
        "Szervo parancs: %d fok",
        static_cast<int>(lv_slider_get_value(slider))
    );

    lv_obj_add_event_cb(
        slider,
        sendServo,
        LV_EVENT_VALUE_CHANGED,
        nullptr
    );

    lv_label_set_text_fmt(
        labelAt(control, "", 15, 98),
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

    labelAt(
        control,
        "A csuszka szervoparancs, nem mert dolesszog.\n"
        "Kikapcsolva nincs PWM / nincs garantalt tartas.",
        15,
        193
    );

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

    lv_obj_set_size(button, 190, 45);
    lv_obj_set_pos(button, 15, 126);

    lv_obj_t *buttonText = lv_label_create(button);

    lv_label_set_text(buttonText, "Doles nullazasa");
    lv_obj_center(buttonText);

    lv_obj_add_event_cb(
        button,
        zeroTilt,
        LV_EVENT_CLICKED,
        nullptr
    );

    labelAt(
        sensors,
        "Nullazas: tartsd mozdulatlanul!\n"
        "A referencia ujrainditaskor torlodik.",
        15,
        192
    );

    lv_timer_create(updateReadings, 100, nullptr);
}

static void uiTask(void *)
{
    tft.init();
    tft.setRotation(cfg::rotation);

    touchCalibration();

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
        nullptr,
        sizeof(pixels),
        LV_DISPLAY_RENDER_MODE_PARTIAL
    );

    lv_display_set_flush_cb(display, flushDisplay);

    touchInput = lv_indev_create();

    if (touchInput == nullptr) {
        fatal("LVGL input letrehozasa sikertelen.");
    }

    lv_indev_set_type(touchInput, LV_INDEV_TYPE_POINTER);
    lv_indev_set_display(touchInput, display);
    lv_indev_set_read_cb(touchInput, readTouch);

    createUi();

    for (;;) {
        lv_timer_handler();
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
    zeroQueue = xQueueCreate(1, sizeof(uint8_t));

    if (!imuQueue || !rangeQueue || !servoQueue || !zeroQueue) {
        fatal("Queue letrehozasa sikertelen.");
    }

    if (
        xTaskCreatePinnedToCore(
            servoTask, "servo", 3072,
            nullptr, 2, nullptr, 0
        ) != pdPASS ||

        xTaskCreatePinnedToCore(
            imuTask, "imu", 4096,
            nullptr, 1, nullptr, 0
        ) != pdPASS ||

        xTaskCreatePinnedToCore(
            sonarTask, "sonar", 3072,
            nullptr, 2, nullptr, 0
        ) != pdPASS ||

        xTaskCreatePinnedToCore(
            uiTask, "ui", 8192,
            nullptr, 2, nullptr, 1
        ) != pdPASS
    ) {
        fatal("Task letrehozasa sikertelen.");
    }
}

void loop()
{
    vTaskDelay(pdMS_TO_TICKS(1000));
}