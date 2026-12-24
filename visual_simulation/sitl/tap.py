"""Receive timestamped ArduPilot JSON master output on loopback.

The slave protocol is synchronous. A dedicated process immediately clocks
the next frame, independently of consumers. SIM_JSON_MASTER=0 is mandatory.
"""

import socket
import struct
import sys
import time

# SIM_JSON_Master.cpp, first ride-along instance. PWM data are never selected.
MASTER = ("127.0.0.1", 9012)
HEADER = struct.Struct("<QQI")  # Receipt Unix ns, monotonic ns, FDM packet ordinal.


def pump(channel):
    """Keep the simulation running even while a consumer or renderer is busy."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as stream:
        stream.bind(("127.0.0.1", 0))
        stream.settimeout(0.1)
        channel.setblocking(False)
        ordinal = 0
        while True:
            stream.sendto(struct.pack("<HHI32x", 18458, 1200, ordinal), MASTER)
            try:
                payload, peer = stream.recvfrom(4096)
            except TimeoutError:
                continue
            receipt = time.time_ns()
            if peer[0] != "127.0.0.1":
                raise RuntimeError("non-local JSON peer")
            try:
                channel.send(HEADER.pack(receipt, time.monotonic_ns(), ordinal) + payload)
            except BlockingIOError:
                # Ordinal gaps are counted by the recorder, never replayed as fresh data.
                pass
            ordinal += 1


if __name__ == "__main__":
    with socket.socket(fileno=int(sys.argv[1])) as channel:
        try:
            pump(channel)
        except KeyboardInterrupt:
            pass
