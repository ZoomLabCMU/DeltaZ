"""Loopback stand-in for pyserial used by the DeltaZ demo (no robot attached).

Python/control_delta.py opens /dev/ttyUSB0 at import time. This module records
every command the script would send to the Arduino and answers each one with the
line the firmware would print, so the kinematics can be run without hardware.
"""

SENT = []


class Serial:
    """Minimal pyserial.Serial replacement: write() logs, readline() acknowledges."""

    def __init__(self, port=None, baudrate=9600, **kwargs):
        self.port = port
        self.baudrate = baudrate
        self.kwargs = kwargs

    def write(self, data):
        SENT.append(bytes(data).decode("utf-8"))
        return len(data)

    def readline(self):
        return b"OK " + SENT[-1].encode("utf-8") + b"\r\n" if SENT else b"\r\n"

    def close(self):
        """Nothing to release."""
