"""Open an ESP32-S3 USB-Serial/JTAG port without resetting the chip."""

from __future__ import annotations

import serial

DONGLE_BAUD = 921600
SERIAL_MAX_FRAME = 261


def open_esp32_serial(
    path: str, baudrate: int, timeout: float, exclusive: bool = True
) -> serial.Serial:
    port = serial.Serial(timeout=timeout, exclusive=exclusive)
    port.port = path
    port.baudrate = baudrate
    port.dtr = True
    port.rts = True
    port.open()
    return port


def open_dongle(path: str, timeout: float) -> serial.Serial:
    """Open the ESP-NOW dongle and free its frame parser from any partial frame."""
    port = open_esp32_serial(path, DONGLE_BAUD, timeout)
    port.write(bytes(SERIAL_MAX_FRAME))
    return port
