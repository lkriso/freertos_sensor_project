"""Continuously save ESP32 serial output, splitting files at every reboot."""

import argparse
from datetime import datetime
from pathlib import Path
import time

import serial
from serial import SerialException


def boot_marker_kind(text: str):
    lower = text.strip().lower()
    if lower.startswith("rst:"):
        return "rst"
    if lower.startswith("esp-rom"):
        return "esp-rom"
    if lower.startswith("ets "):
        return "ets"
    if lower.startswith("boot reset_reason="):
        return "boot"
    return None


class RunCapture:
    def __init__(self, output_dir: Path, port_name: str, baud: int):
        self.output_dir = output_dir
        self.port_name = port_name
        self.baud = baud
        self.sequence = 0
        self.log = None
        self.boot_marker_types = set()
        self.device_lines = 0

    def close(self):
        if self.log is not None:
            self.log.flush()
            self.log.close()
            self.log = None

    def open_run(self, reason: str):
        self.close()
        self.sequence += 1
        stamp = datetime.now().astimezone().strftime("%Y%m%d_%H%M%S_%f")
        path = self.output_dir / f"runtime_{stamp}_{self.sequence:03d}.log"
        self.log = path.open("a", encoding="utf-8", buffering=1)
        self.boot_marker_types.clear()
        self.device_lines = 0
        self.log.write(
            f"[HOST] run_start={datetime.now().astimezone().isoformat(timespec='milliseconds')} "
            f"port={self.port_name} baud={self.baud} reason={reason}\n"
        )
        print(f"LOG {path}", flush=True)

    def write(self, text: str):
        stripped = text.strip()
        marker = boot_marker_kind(stripped)

        if marker:
            if self.log is None:
                self.open_run("device boot detected")
            elif marker in self.boot_marker_types or (
                "boot" in self.boot_marker_types and marker in {"rst", "esp-rom", "ets", "boot"}
            ) or (not self.boot_marker_types and self.device_lines):
                self.open_run("device reset detected")
            self.boot_marker_types.add(marker)
        elif self.log is None:
            self.open_run("capture attached; boot may already be in progress")

        timestamp = datetime.now().astimezone().isoformat(timespec="milliseconds")
        self.log.write(f"[{timestamp}] {text.rstrip()}\n")
        self.log.flush()
        self.device_lines += 1

    def note(self, message: str):
        if self.log is None:
            self.open_run("serial capture starting")
        timestamp = datetime.now().astimezone().isoformat(timespec="milliseconds")
        self.log.write(f"[HOST] {timestamp} {message}\n")
        self.log.flush()


def main():
    parser = argparse.ArgumentParser(
        description="Record all ESP32 serial output and start a new log on reset."
    )
    parser.add_argument("--port", default="COM3", help="serial port (default: COM3)")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=Path(__file__).resolve().parents[1] / "test_results" / "runtime",
    )
    parser.add_argument("--reconnect-seconds", type=float, default=1.0)
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=True)
    capture = RunCapture(args.output_dir, args.port, args.baud)

    print(
        f"Capturing {args.port} at {args.baud} baud. Press Ctrl+C to stop.",
        flush=True,
    )
    try:
        while True:
            port = serial.Serial()
            port.port = args.port
            port.baudrate = args.baud
            port.timeout = 0.25
            # Avoid toggling DTR/RTS, which can reset some ESP32 boards.
            port.dtr = False
            port.rts = False
            try:
                port.open()
                capture.note(f"serial connected port={args.port} baud={args.baud}")
                while True:
                    raw = port.readline()
                    if raw:
                        capture.write(raw.decode("utf-8", errors="replace"))
            except SerialException as exc:
                capture.note(f"serial disconnected/error: {exc}")
                print(f"Serial disconnected: {exc}; retrying", flush=True)
                time.sleep(args.reconnect_seconds)
            finally:
                if port.is_open:
                    port.close()
    except KeyboardInterrupt:
        capture.note("logger stopped by Ctrl+C")
    finally:
        capture.close()


if __name__ == "__main__":
    main()
