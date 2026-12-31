"""Packet boundaries for the station's inherited Linux UNIX SEQPACKET pair."""

import json
import socket

# Match ControlStatus freshness on both sides. Receipts never extend this interval.
STATUS_TIMEOUT_S = 2.5
# Both ends use recvmsg so an oversized datagram cannot become valid truncated JSON.
MAX_PACKET = 262_144
# Linux AF_UNIX limits a packet to the effective SO_SNDBUF less its control overhead.
_UNIX_OVERHEAD = 32


def encode(channel, message, *, display=False):
    """Check the actual byte length before a non-blocking atomic send."""
    options = {"default": list} if display else {}
    packet = json.dumps(message, ensure_ascii=False, allow_nan=display, separators=(",", ":"), **options).encode()
    limit = min(MAX_PACKET, channel.getsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF) - _UNIX_OVERHEAD)
    if len(packet) > limit:
        raise ValueError(f"隔离会话数据包过大，{len(packet)} 字节超过上限 {limit}")
    return packet


def receive(channel, flags=0):
    """Return one complete message, or None when the peer has closed its writer."""
    packet, _, received_flags, _ = channel.recvmsg(MAX_PACKET, 0, flags)
    if received_flags & socket.MSG_TRUNC:
        raise ValueError("隔离会话数据包超过接收上限")
    if not packet:
        return None
    message = json.loads(packet)
    if not isinstance(message, dict):
        raise TypeError("隔离会话数据包格式错误")
    return message
