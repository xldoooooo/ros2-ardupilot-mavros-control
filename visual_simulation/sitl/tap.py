"""Receive timestamped ArduPilot JSON master output on loopback.

The slave protocol is synchronous. A dedicated process immediately clocks
the next frame, independently of consumers. SIM_JSON_MASTER=0 is mandatory.
"""

import ctypes
import errno
import os
import socket
import struct
import sys
import time

# SIM_JSON_Master.cpp, first ride-along instance. PWM data are never selected.
MASTER = ("127.0.0.1", 9012)
HEADER = struct.Struct("<QQI")  # Receipt Unix ns, monotonic ns, FDM packet ordinal.
PACKET_SIZE = 4096  # Maximum SITL JSON payload before the local receipt header.


def burst_reader(channel, size=PACKET_SIZE + HEADER.size, *, wait=True):
    """Read one local datagram. A polling reader returns None if no packet is ready."""
    # Reacquiring the GIL for every packet in a 1200 Hz burst can cost more
    # than the tick itself. Hold it only for the nonblocking Linux syscall.
    recv = ctypes.PyDLL(None, use_errno=True).recv
    recv.argtypes = (ctypes.c_int, ctypes.c_void_p, ctypes.c_size_t, ctypes.c_int)
    recv.restype = ctypes.c_ssize_t
    buffer = ctypes.create_string_buffer(size)

    def read():
        n = recv(channel.fileno(), buffer, len(buffer), socket.MSG_DONTWAIT)
        if n >= 0:
            return buffer[:n]
        error = ctypes.get_errno()
        if error not in (errno.EAGAIN, errno.EWOULDBLOCK, errno.EINTR):
            raise OSError(error, os.strerror(error))
        if not wait:
            return None
        # A genuinely idle tap still releases the GIL and uses SO_RCVTIMEO.
        return channel.recv(len(buffer))

    return read


def burst_sender(channel):
    """Keep the GIL only for an immediately writable local packet."""
    send = ctypes.PyDLL(None, use_errno=True).send
    send.argtypes = (ctypes.c_int, ctypes.c_char_p, ctypes.c_size_t, ctypes.c_int)
    send.restype = ctypes.c_ssize_t

    def write(packet):
        n = send(channel.fileno(), packet, len(packet), socket.MSG_DONTWAIT | socket.MSG_NOSIGNAL)
        if n >= 0:
            return n
        error = ctypes.get_errno()
        if error not in (errno.EAGAIN, errno.EWOULDBLOCK, errno.EINTR):
            raise OSError(error, os.strerror(error))
        # No bytes were sent. Let normal socket I/O block under the original timeout.
        return channel.send(packet)

    return write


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
                payload, peer = stream.recvfrom(PACKET_SIZE)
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
