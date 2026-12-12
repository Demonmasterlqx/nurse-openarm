"""Arduino face protocol and serial backend."""

from dataclasses import dataclass
import time
from typing import Callable


EXPRESSIONS = {
    "eyes": b"0",
    "serious": b"1",
    "smile": b"2",
    "wink": b"3",
    "think": b"4",
}


@dataclass(frozen=True)
class FaceResult:
    success: bool
    status: str
    message: str


class FaceDriver:
    """Keep the Uno connection open and submit one byte per accepted request."""

    def __init__(
        self,
        serial_port: str = "",
        startup_delay: float = 2.0,
        use_fake_hardware: bool = False,
        serial_factory: Callable | None = None,
        sleep: Callable[[float], None] = time.sleep,
    ) -> None:
        self.serial_port = serial_port
        self.startup_delay = startup_delay
        self.use_fake_hardware = use_fake_hardware
        self._serial_factory = serial_factory
        self._sleep = sleep
        self._serial = None
        self.current_expression = "eyes"

    def set_expression(self, expression: str) -> FaceResult:
        command = EXPRESSIONS.get(expression)
        if command is None:
            return FaceResult(False, "invalid_expression", f"unsupported expression: {expression!r}")
        if self.use_fake_hardware:
            self.current_expression = expression
            return FaceResult(True, "submitted", f"fake face command submitted: {expression}")
        try:
            serial = self._open()
        except (OSError, RuntimeError, TypeError, ValueError) as exc:
            self._close_serial()
            return FaceResult(False, "unavailable", f"face serial unavailable: {exc}")
        try:
            written = serial.write(command)
        except (OSError, RuntimeError, TypeError, ValueError) as exc:
            self._close_serial()
            return FaceResult(False, "unconfirmed", f"face write may have reached the Uno: {exc}")
        if written != len(command):
            self._close_serial()
            status = "unconfirmed" if written > 0 else "unavailable"
            return FaceResult(False, status, f"serial write returned {written}, expected {len(command)}")
        try:
            serial.flush()
        except (OSError, RuntimeError, TypeError, ValueError) as exc:
            self._close_serial()
            return FaceResult(False, "unconfirmed", f"face write completed but flush failed: {exc}")
        self.current_expression = expression
        return FaceResult(True, "submitted", f"{expression} command submitted to {self.serial_port}")

    def close(self) -> None:
        self._close_serial()

    def _open(self):
        if self._serial is not None:
            return self._serial
        if not self.serial_port:
            raise RuntimeError("serial_port is not configured")
        if self._serial_factory is None:
            import serial

            self._serial_factory = serial.Serial
        self._serial = self._serial_factory(
            self.serial_port,
            baudrate=9600,
            bytesize=8,
            parity="N",
            stopbits=1,
            timeout=0,
            write_timeout=1,
        )
        if self.startup_delay > 0:
            self._sleep(self.startup_delay)
        return self._serial

    def _close_serial(self) -> None:
        if self._serial is None:
            return
        try:
            self._serial.close()
        finally:
            self._serial = None
