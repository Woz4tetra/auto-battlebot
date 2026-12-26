from __future__ import annotations

from typing import TypeAlias

import pytest

from auto_battlebot.robot_link import esp32_serial

LineValue: TypeAlias = "str | int | float | bool | None"
SerialKwargs: TypeAlias = "dict[str, float | bool]"


class FakeSerial:
    instances: list[FakeSerial] = []

    def __init__(self, **kwargs: float | bool) -> None:
        self.kwargs: SerialKwargs = kwargs
        self.events: list[tuple[str, LineValue]] = []
        FakeSerial.instances.append(self)

    def __setattr__(
        self, name: str, value: LineValue | SerialKwargs | list[tuple[str, LineValue]]
    ) -> None:
        if name in ("port", "baudrate", "dtr", "rts") and not isinstance(value, (dict, list)):
            self.events.append((name, value))
        object.__setattr__(self, name, value)

    def open(self) -> None:
        self.events.append(("open", None))

    def write(self, data: bytes) -> int:
        self.events.append(("write", data.hex()))
        return len(data)


@pytest.fixture(autouse=True)
def fake_serial(monkeypatch: pytest.MonkeyPatch) -> None:
    FakeSerial.instances.clear()
    monkeypatch.setattr(esp32_serial.serial, "Serial", FakeSerial)


def test_both_lines_are_high_before_the_port_opens() -> None:
    esp32_serial.open_esp32_serial("/dev/ttyACM0", 921600, 0.01)
    events = FakeSerial.instances[0].events
    assert events[-1] == ("open", None)
    before_open = dict(events[:-1])
    assert before_open["dtr"] is True and before_open["rts"] is True
    assert before_open["port"] == "/dev/ttyACM0" and before_open["baudrate"] == 921600


def test_the_port_is_not_opened_by_the_constructor() -> None:
    esp32_serial.open_esp32_serial("/dev/ttyACM0", 115200, 0.05)
    assert "port" not in FakeSerial.instances[0].kwargs


def test_timeout_and_exclusivity_are_passed_through() -> None:
    esp32_serial.open_esp32_serial("/dev/ttyACM0", 115200, 0.05, exclusive=False)
    assert FakeSerial.instances[0].kwargs == {"timeout": 0.05, "exclusive": False}


def test_opening_the_dongle_writes_one_max_frame_of_zeros_first() -> None:
    esp32_serial.open_dongle("/dev/espnow_dongle", 0.01)
    events = FakeSerial.instances[0].events
    assert events[-2:] == [("open", None), ("write", "00" * esp32_serial.SERIAL_MAX_FRAME)]
    assert ("baudrate", esp32_serial.DONGLE_BAUD) in events


def test_opening_the_robot_port_writes_nothing() -> None:
    esp32_serial.open_esp32_serial("/dev/ttyACM0", 115200, 0.05)
    assert "write" not in [name for name, _ in FakeSerial.instances[0].events]
