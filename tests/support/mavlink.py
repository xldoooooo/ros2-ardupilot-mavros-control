"""Independent MAVLink 2 wire fixtures for local TCP and ROS transport tests."""

import struct


def frame(msgid, extra, payload, *, seq=0, system=1, component=1, flags=0):
    """Pack the documented v2 header and CRC-16/MCRF4XX without a protocol library."""
    payload = payload.rstrip(b"\0") or b"\0"
    header = bytes((len(payload), flags, 0, seq, system, component)) + msgid.to_bytes(3, "little")
    crc = 0xFFFF
    for byte in header + payload + bytes((extra,)):
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0x8408 if crc & 1 else 0)
    return b"\xfd" + header + payload + struct.pack("<H", crc)
