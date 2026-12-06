SYSTEM WIRING DIAGRAM

Files:
  system_wiring.png - full-resolution image, 2600 x 2110 pixels
  system_wiring.svg - editable vector image
  drawing_ops.json  - intermediate geometry, used by the PNG renderer

The signal GPIO numbers are taken from include/config.h and platformio.ini.
The picture uses logical module blocks, not physical ESP32 header positions.

Verified signal mappings from firmware:
  GPIO21 -> GY-521 SDA
  GPIO22 -> GY-521 SCL
  GPIO13 -> HC-SR04 TRIG
  GPIO34 <- HC-SR04 ECHO, through the recommended voltage divider
  GPIO14 -> SG90 continuous servo signal
  GPIO23 -> MSP3520 SDI/MOSI and T_DIN
  GPIO18 -> MSP3520 SCK and T_CLK
  GPIO19 <- MSP3520 T_DO
  GPIO27 -> MSP3520 CS
  GPIO26 -> MSP3520 DC/RS
  GPIO25 -> MSP3520 RESET
  GPIO33 -> MSP3520 T_CS

Explicit assumptions / recommended wiring:
- GY-521 module VCC from ESP32 3V3; AD0 grounded, address 0x68.
- Display module VCC from ESP32 USB 5V rail; LED pin from 3V3.
- HC-SR04 VCC from USB 5V rail.
- Echo divider: ECHO -> 1k -> GPIO34 node; node -> 2k -> GND.
  The divider's presence in the actual apparatus was not confirmed.
- Display SDO is intentionally unconnected; GPIO19 receives touch T_DO only.
  Display readback is not used by the firmware; T_IRQ is also unused.
- All grounds are common; USB 5V and servo 5V positive rails remain separate.
- The user reported a 9V battery powering an Uno clone, whose 5V powers
  the servo. This current trial supply is shown in amber; it is not a
  recommendation to rely on the Uno regulator for the servo load.

Sources:
  Firmware: include/config.h, platformio.ini
  https://www.lcdwiki.com/3.5inch_SPI_Module_ILI9488_SKU:MSP3520
  https://cdn.sparkfun.com/datasheets/Sensors/Proximity/HCSR04.pdf

Regenerate:
  PlatformIO Python: tools/draw_wiring.py
  Windows PowerShell: tools/render_wiring.ps1
  (The renderer needs System.Drawing and permission to run local scripts.)

No firmware was modified or uploaded while preparing this drawing.
