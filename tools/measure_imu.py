"""Read-only motor test: change IMU scheduling, log results, restore recovery mode.

Run with PlatformIO's Python (pyserial installed). Servo must be disabled.
No motor commands are sent. Each phase keeps the display active.
"""
import argparse
from datetime import datetime
from pathlib import Path
import time

import serial


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", default="COM3")
    parser.add_argument("--seconds", type=float, default=30)
    parser.add_argument("--modes", nargs="+", default=["baseline", "priority", "quiet", "periodic"])
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    output = root / "test_results" / ("imu_" + datetime.now().strftime("%Y%m%d_%H%M%S") + ".log")
    output.parent.mkdir(exist_ok=True)
    with output.open("w", encoding="utf-8") as log, serial.Serial() as port:
        port.port, port.baudrate, port.timeout = args.port, 115200, 0.2
        port.dtr = port.rts = False
        port.open()

        def capture(seconds):
            deadline = time.monotonic() + seconds
            while time.monotonic() < deadline:
                line = port.readline().decode("utf-8", errors="replace").strip()
                if not line:
                    continue
                log.write(line + "\n")
                log.flush()
                if line.startswith(("DIAG", "TIMING", "MPU I2C", "Display DMA", "Guru", "abort")):
                    print(line, flush=True)
                if "DIAG refused" in line:
                    raise RuntimeError("Disable the servo before measuring scheduling")

        try:
            capture(2)
            for mode in args.modes:
                print("TEST PHASE " + mode, flush=True)
                log.write("TEST PHASE " + mode + "\n")
                port.write(("diag " + mode + "\n").encode())
                port.flush()
                capture(args.seconds)
        finally:
            port.write(b"diag recovery\n")
            port.flush()
        print("LOG " + str(output), flush=True)


if __name__ == "__main__":
    main()
