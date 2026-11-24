#pragma once
#include <stdint.h>

// Called after TFT_eSPI initialization/calibration and SPI.end().
bool displayDmaBegin();
void displayDmaWait();
bool displayDmaPoll();
uint32_t displayDmaTransfers();
void displayDmaFlush(int x, int y, int width, int height, const uint16_t *rgb565);
bool displayDmaTouch(uint16_t *x, uint16_t *y);
