#include <Arduino.h>
#include <cstring>
#include "driver/spi_master.h"
#include "esp_heap_caps.h"
#include "display_dma.h"
#include "config.h"

namespace {
constexpr size_t maxPixels = cfg::width * 10;
spi_device_handle_t lcd = nullptr, touch = nullptr;
uint8_t *rgb666 = nullptr;
spi_transaction_t pending{};
bool busy = false;
uint32_t completedTransfers = 0;

// All calls run on uiTask. Runtime SPI ownership belongs exclusively to ESP-IDF.
void transfer(spi_device_handle_t device, const void *data, size_t bytes) {
    spi_transaction_t transaction{};
    transaction.length = bytes * 8;
    if (bytes <= 4) {
        transaction.flags = SPI_TRANS_USE_TXDATA;
        memcpy(transaction.tx_data, data, bytes);
    } else transaction.tx_buffer = data;
    ESP_ERROR_CHECK(spi_device_polling_transmit(device, &transaction));
}
void command(uint8_t value) {
    digitalWrite(TFT_DC, LOW);
    transfer(lcd, &value, 1);
    digitalWrite(TFT_DC, HIGH);
}
uint16_t sample(uint8_t channel) {
    spi_transaction_t transaction{};
    transaction.flags = SPI_TRANS_USE_TXDATA | SPI_TRANS_USE_RXDATA;
    transaction.length = 24;
    transaction.tx_data[0] = channel;
    ESP_ERROR_CHECK(spi_device_polling_transmit(touch, &transaction));
    return ((uint16_t(transaction.rx_data[1]) << 8) | transaction.rx_data[2]) >> 3;
}
}

bool displayDmaBegin() {
    rgb666 = static_cast<uint8_t *>(heap_caps_malloc(maxPixels * 3, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL));
    if (!rgb666) return false;
    spi_bus_config_t bus{};
    bus.mosi_io_num = TFT_MOSI;
    bus.miso_io_num = TFT_MISO;
    bus.sclk_io_num = TFT_SCLK;
    bus.quadwp_io_num = bus.quadhd_io_num = -1;
    bus.max_transfer_sz = maxPixels * 3;
    // TFT_eSPI has released VSPI; never mix Arduino SPI transactions with this bus.
    esp_err_t result = spi_bus_initialize(SPI3_HOST, &bus, SPI_DMA_CH_AUTO);
    if (result != ESP_OK) {
        heap_caps_free(rgb666);
        rgb666 = nullptr;
        Serial.printf("Display DMA bus init: %s\n", esp_err_to_name(result));
        return false;
    }
    spi_device_interface_config_t device{};
    device.clock_speed_hz = SPI_FREQUENCY;
    device.mode = 0;
    device.spics_io_num = TFT_CS;
    device.queue_size = 1;
    ESP_ERROR_CHECK(spi_bus_add_device(SPI3_HOST, &device, &lcd));
    device.clock_speed_hz = SPI_TOUCH_FREQUENCY;
    device.spics_io_num = TOUCH_CS;
    ESP_ERROR_CHECK(spi_bus_add_device(SPI3_HOST, &device, &touch));
    pinMode(TFT_DC, OUTPUT);
    digitalWrite(TFT_DC, HIGH);
    Serial.println("ILI9488 SPI DMA active; XPT2046 shares ESP-IDF bus");
    return true;
}

bool displayDmaPoll() {
    if (!busy) return true;
    spi_transaction_t *done = nullptr;
    const esp_err_t result = spi_device_get_trans_result(lcd, &done, 0);
    if (result == ESP_ERR_TIMEOUT) return false;
    ESP_ERROR_CHECK(result);
    busy = false;
    ++completedTransfers;
    return true;
}

void displayDmaWait() {
    if (!busy) return;
    spi_transaction_t *done = nullptr;
    ESP_ERROR_CHECK(spi_device_get_trans_result(lcd, &done, portMAX_DELAY));
    busy = false;
    ++completedTransfers;
}

uint32_t displayDmaTransfers() { return completedTransfers; }

void displayDmaFlush(int x, int y, int width, int height, const uint16_t *source) {
    displayDmaWait();
    const size_t count = size_t(width) * height;
    if (count > maxPixels) abort();
    for (size_t i = 0; i < count; ++i) {
        const uint16_t color = source[i]; // LVGL native-endian RGB565
        rgb666[3*i] = (color & 0xf800) >> 8;
        rgb666[3*i+1] = (color & 0x07e0) >> 3;
        rgb666[3*i+2] = (color & 0x001f) << 3;
    }
    const int xEnd = x + width - 1, yEnd = y + height - 1;
    const uint8_t columns[]{uint8_t(x >> 8), uint8_t(x), uint8_t(xEnd >> 8), uint8_t(xEnd)};
    const uint8_t rows[]{uint8_t(y >> 8), uint8_t(y), uint8_t(yEnd >> 8), uint8_t(yEnd)};
    command(0x2a); transfer(lcd, columns, sizeof(columns));
    command(0x2b); transfer(lcd, rows, sizeof(rows));
    command(0x2c);
    pending = {};
    pending.length = count * 24;
    pending.tx_buffer = rgb666;
    ESP_ERROR_CHECK(spi_device_queue_trans(lcd, &pending, portMAX_DELAY));
    busy = true;
}

bool displayDmaTouch(uint16_t *x, uint16_t *y) {
    displayDmaWait(); // No touch access until the queued display transfer finishes.
    auto pressure = []() {
        const int z1 = sample(0xb0), z2 = sample(0xc0);
        return z1 == 0 ? 0 : 4095 + z1 - z2;
    };
    if (pressure() < 600) return false;
    sample(0xd0); // Discard first sample after channel switch.
    const uint16_t x1 = sample(0xd0);
    sample(0x90);
    const uint16_t y1 = sample(0x90);
    sample(0xd0);
    const uint16_t x2 = sample(0xd0);
    sample(0x90);
    const uint16_t y2 = sample(0x90);
    if (abs(int(x1)-int(x2)) > 40 || abs(int(y1)-int(y2)) > 40 || pressure() < 600)
        return false;
    *x = (x1 + x2) / 2;
    *y = (y1 + y2) / 2;
    return true;
}
