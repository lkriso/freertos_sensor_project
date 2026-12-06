"""Deterministic system wiring diagram (SVG + drawing commands for PNG rendering)."""
from pathlib import Path
from html import escape
import json

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "docs" / "wiring"
OUT.mkdir(parents=True, exist_ok=True)
W, H = 2600, 2110
ops = []
INK, BLUE, GREEN, RED, GND, ORANGE = "#172B43", "#186AC0", "#187D61", "#C03C48", "#596579", "#B56B15"


def rect(x, y, w, h, fill="#FFFFFF", stroke="#C8D3E0", width=3):
    ops.append(dict(kind="rect", x=x, y=y, w=w, h=h, fill=fill, stroke=stroke, width=width))


def text(x, y, value, size=27, color=INK, bold=False, anchor="start"):
    ops.append(dict(kind="text", x=x, y=y, value=value, size=size, color=color, bold=bold, anchor=anchor))


def wire(points, color=BLUE, width=4):
    for a, b in zip(points, points[1:]):
        ops.append(dict(kind="line", x1=a[0], y1=a[1], x2=b[0], y2=b[1], color=color, width=width))


def dot(x, y, color=BLUE, r=5):
    ops.append(dict(kind="circle", x=x, y=y, r=r, color=color))


def ground(x, y):
    wire([(x, y), (x, y+15)], GND)
    for n, length in enumerate((38, 25, 12)):
        wire([(x-length/2, y+15+n*10), (x+length/2, y+15+n*10)], GND, 3)
    text(x, y+52, "GND", 21, GND, anchor="middle")


def block(x, y, w, h, title, subtitle, fill="#F4F8FC", stroke="#C8D3E0"):
    rect(x, y, w, h, fill, stroke)
    text(x+25, y+18, title, 34, bold=True)
    text(x+25, y+64, subtitle, 23, GND)


def pin(x, y, label, side="left", color=BLUE):
    dot(x, y, color, 5)
    text(x+22 if side == "left" else x-22, y-17, label, 26, color,
         anchor="start" if side == "left" else "end")


rect(0, 0, W, H, "#FFFFFF", "#FFFFFF", 0)
text(90, 40, "PALACKDÖNTŐ RENDSZER — BEKÖTÉSI RAJZ", 49, bold=True)
text(90, 112, "ESP32 + MSP3520 / ILI9488 + GY-521 / MPU6050 + HC-SR04 + SG90 360°", 29, GND)
text(90, 158, "Firmware szerinti GPIO-k • Modulblokkok, nem fizikai tüskesor-kiosztás • Jelölt tápfeltételezésekkel", 24, GND)

block(100, 220, 540, 95, "USB / ESP32 táp", "5 V USB → panel; 3V3 a panel szabályozójáról")
wire([(640, 265), (1200, 265), (1200, 330)], RED)
text(920, 225, "USB 5 V + GND", 25, RED)

block(900, 330, 600, 990, "ESP32 WROOM", "FreeRTOS • LVGL • SPI DMA", "#ECF3FB", "#6089B6")
text(1200, 1255, "Minden GND azonos közös hálózat.", 23, GND, anchor="middle")
wire([(1200, 1320), (1200, 1332)], GND)
ground(1200, 1332)

# IMU and I2C bus.
block(100, 350, 540, 395, "GY-521 / MPU6050", "Palackhoz rögzítve • I²C: 0x68")
for y, left, right, color in [(450, "VCC", "3V3", GREEN), (515, "SDA", "GPIO21 / SDA", BLUE),
                             (580, "SCL", "GPIO22 / SCL", BLUE)]:
    pin(640, y, left, "right", color)
    pin(900, y, right, "left", color)
    wire([(640, y), (900, y)], color)
pin(640, 645, "GND + AD0", "right", GND)
wire([(640, 645), (710, 645), (710, 665)], GND)
ground(710, 665)
text(125, 698, "INT / XDA / XCL: nincs bekötve", 23, GND)
text(100, 780, "I²C felhúzók: a modulon lévő 3,3 V-os felhúzókat ellenőrizd.", 22, GND)

# Ultrasonic sensor. Echo voltage divider is explicitly a recommended protection.
block(100, 855, 540, 395, "HC-SR04", "Távolságmérés • 5 V táp")
for y, left, right, color in [(960, "VCC", "5V_USB", RED), (1020, "TRIG", "GPIO13 / TRIG", BLUE)]:
    pin(640, y, left, "right", color)
    pin(900, y, right, "left", color)
    wire([(640, y), (900, y)], color)
pin(640, 1080, "ECHO (5 V)", "right", BLUE)
wire([(640, 1080), (675, 1080)])
rect(675, 1060, 75, 40, "#FFFFFF", BLUE, 3)
text(712, 1025, "R1: 1 kΩ", 22, BLUE, anchor="middle")
wire([(750, 1080), (900, 1080)])
dot(795, 1080)
pin(900, 1080, "GPIO34 / ECHO", "left", BLUE)
wire([(795, 1080), (795, 1120)])
rect(775, 1120, 40, 75, "#FFFFFF", BLUE, 3)
text(820, 1140, "R2", 21, BLUE)
text(820, 1170, "2 kΩ", 21, BLUE)
wire([(795, 1195), (795, 1220)])
ground(795, 1220)
pin(640, 1190, "GND", "right", GND)
wire([(640, 1190), (690, 1190), (690, 1220)], GND)
ground(690, 1220)
text(100, 1300, "Javasolt Echo-osztó: 5 V × 2 / (1 + 2) ≈ 3,33 V", 24, BLUE)
text(100, 1340, "Az Echo jelet ne kösd közvetlenül az ESP32-re.", 23, GND)

# Display and touch controller: shared signals appear as same-name net stubs.
block(1850, 330, 620, 920, "MSP3520 • 3,5\" TFT", "ILI9488 + XPT2046 • 480 × 320")
rows = [
    (440, "3  CS", "GPIO27 / TFT_CS"),
    (495, "4  RESET", "GPIO25 / TFT_RST"),
    (550, "5  DC/RS", "GPIO26 / TFT_DC"),
    (605, "6  SDI / MOSI", "GPIO23 / SPI_MOSI"),
    (660, "7  SCK", "GPIO18 / SPI_CLK"),
    (880, "11  T_CS", "GPIO33 / TOUCH_CS"),
    (990, "13  T_DO", "GPIO19 / SPI_MISO"),
]
for y, label, gpio in rows:
    pin(1500, y, gpio, "right")
    pin(1850, y, label)
    wire([(1500, y), (1850, y)])
for y, lcdpin, gpio, color in [(715, "8  LED", "3V3 / háttérfény", GREEN),
                               (1100, "1  VCC", "5V_USB", RED), (1155, "2  GND", "GND", GND)]:
    pin(1500, y, gpio, "right", color)
    pin(1850, y, lcdpin, "left", color)
    wire([(1500, y), (1850, y)], color)
for y, label, net in [(825, "10  T_CLK", "SPI_CLK = GPIO18"), (935, "12  T_DIN", "SPI_MOSI = GPIO23")]:
    pin(1850, y, label)
    wire([(1570, y), (1850, y)])
    text(1585, y-36, net, 21, BLUE)
for y, label in [(770, "9  SDO / MISO"), (1045, "14  T_IRQ")]:
    pin(1850, y, label, color=GND)
    wire([(1810, y), (1850, y)], GND)
    wire([(1797, y-10), (1817, y+10)], GND, 2)
    wire([(1797, y+10), (1817, y-10)], GND, 2)
    text(1750, y-14, "NC", 21, GND)
text(1875, 1202, "SDO nincs használva; MISO-n a T_DO érkezik.", 21, GND)

# Current external servo power arrangement, visually distinguished from recommendations.
block(100, 1450, 540, 235, "9 V-os elem", "A jelenleg leírt szervótáp", "#FFF6E9", "#D6A35C")
pin(640, 1570, "+9 V", "right", RED)
wire([(640, 1570), (900, 1570)], RED)
pin(640, 1610, "− / GND", "right", GND)
wire([(640, 1610), (720, 1610), (720, 1720)], GND)
ground(720, 1720)
block(900, 1450, 600, 235, "Arduino Uno klón", "Csak tápforrás; a szervót az ESP32 vezérli", "#FFF6E9", "#D6A35C")
pin(900, 1570, "VIN / DC +", "left", RED)
pin(1500, 1570, "5 V / 5V_SERVO", "right", RED)
text(1200, 1628, "GND", 25, GND, anchor="middle")
wire([(1200, 1685), (1200, 1720)], GND)
ground(1200, 1720)

block(1850, 1450, 620, 235, "SG90 360°", "Folyamatos forgású szervó")
pin(1850, 1570, "Piros: V+ / 5V_SERVO", "left", RED)
wire([(1500, 1570), (1850, 1570)], RED)
pin(2470, 1610, "Narancs: PWM / jel", "right", BLUE)
pin(1500, 1208, "GPIO14 / SERVO_PWM", "right", BLUE)
wire([(1500, 1208), (1650, 1208), (1650, 1375), (2530, 1375), (2530, 1610), (2470, 1610)])
pin(1850, 1650, "Barna / fekete: GND", "left", GND)
wire([(1850, 1650), (1770, 1650), (1770, 1720)], GND)
ground(1770, 1720)

rect(90, 1825, 2420, 225, "#F4F7FA", "#D7DEE8", 2)
text(115, 1845, "OLVASÁSI ÚTMUTATÓ ÉS FELTÉTELEZÉSEK", 26, bold=True)
text(115, 1890, "• A tápágak és az Echo-osztó javasolt bekötést mutatnak; meglétük a valós szerkezeten ellenőrzendő.", 24)
text(115, 1927, "• 5V_USB és 5V_SERVO külön ág: az 5 V-okat ne kösd össze. Minden GND legyen közös.", 24)
text(115, 1964, "• Uno + 9 V elem: jelenlegi próbabeállítás. Stabil, közvetlen 5 V-os szervótáp előnyösebb.", 24, ORANGE)
text(115, 2001, "• Azonos nevű hálózatok összetartoznak. NC = nincs bekötve. A pötty jelöl elektromos csatlakozást.", 24)
text(90, 2070, "Forrás: include/config.h és platformio.ini • MSP3520: LCDWiki modulleírás • HC-SR04: gyártói adatlap • 2026.11.24.", 21, GND)

parts = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}">',
         '<title>ESP32 palackdöntő rendszer bekötési rajza</title>',
         '<desc>A firmware GPIO-kiosztása, külön Uno szervótáp, Echo feszültségosztó és közös föld.</desc>']
for op in ops:
    k = op['kind']
    if k == 'rect':
        parts.append(f'<rect x="{op["x"]}" y="{op["y"]}" width="{op["w"]}" height="{op["h"]}" rx="10" fill="{op["fill"]}" stroke="{op["stroke"]}" stroke-width="{op["width"]}"/>')
    elif k == 'line':
        parts.append(f'<line x1="{op["x1"]}" y1="{op["y1"]}" x2="{op["x2"]}" y2="{op["y2"]}" stroke="{op["color"]}" stroke-width="{op["width"]}" stroke-linecap="round"/>')
    elif k == 'circle':
        parts.append(f'<circle cx="{op["x"]}" cy="{op["y"]}" r="{op["r"]}" fill="{op["color"]}"/>')
    else:
        weight = '700' if op['bold'] else '400'
        parts.append(f'<text x="{op["x"]}" y="{op["y"]}" font-family="Segoe UI,Arial,sans-serif" font-size="{op["size"]}" font-weight="{weight}" fill="{op["color"]}" text-anchor="{op["anchor"]}" dominant-baseline="text-before-edge">{escape(op["value"])}</text>')
parts.append('</svg>')
(OUT / 'system_wiring.svg').write_text('\n'.join(parts), encoding='utf-8')
(OUT / 'drawing_ops.json').write_text(json.dumps(dict(width=W, height=H, ops=ops), ensure_ascii=False), encoding='utf-8')
print(OUT / 'system_wiring.svg')
