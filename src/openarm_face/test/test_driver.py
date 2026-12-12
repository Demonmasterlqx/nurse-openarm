import os
import pty

from openarm_face.driver import FaceDriver


def test_protocol_mappings_repeats_and_invalid_request():
    master, slave = pty.openpty()
    driver = FaceDriver(os.ttyname(slave), startup_delay=0)
    try:
        for expression, command in (
            ("eyes", b"0"),
            ("serious", b"1"),
            ("smile", b"2"),
            ("wink", b"3"),
            ("think", b"4"),
            ("think", b"4"),
        ):
            result = driver.set_expression(expression)
            assert (result.success, result.status) == (True, "submitted")
            assert os.read(master, 1) == command
        result = driver.set_expression("anim=4")
        assert (result.success, result.status) == (False, "invalid_expression")
        assert driver.current_expression == "think"
    finally:
        driver.close()
        os.close(master)
        os.close(slave)


def test_host_write_failure_is_reported_as_unconfirmed():
    class FailingSerial:
        def write(self, command):
            return len(command)

        def flush(self):
            raise OSError("flush failed")

        def close(self):
            pass

    driver = FaceDriver("mock", serial_factory=lambda *args, **kwargs: FailingSerial())
    result = driver.set_expression("smile")
    assert (result.success, result.status) == (False, "unconfirmed")
