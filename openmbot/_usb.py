"""Local USB serial setup shared by the read-only robot adapters."""

import os


def validate_device(device):
    if not isinstance(device, str) or not device.strip() or "://" in device or "\0" in device:
        raise ValueError("Provide an explicit local serial port name")


def open_port(device, timeout_s):
    try:
        import serial
    except ModuleNotFoundError as error:
        if error.name != "serial":
            raise
        raise ImportError("USB support requires pySerial: python -m pip install '.[stock-usb]'") from error

    port = serial.Serial(
        port=None, baudrate=115200, bytesize=serial.EIGHTBITS, parity=serial.PARITY_NONE,
        stopbits=serial.STOPBITS_ONE, timeout=min(0.05, timeout_s), write_timeout=timeout_s,
        xonxoff=False, rtscts=False, dsrdtr=False, exclusive=True if os.name == "posix" else None,
    )
    port.port = device
    port.rts = False
    port.dtr = False
    try:
        port.open()
    except BaseException:
        if port.is_open:
            try:
                port.close()
            except OSError:
                pass
        raise
    return port
