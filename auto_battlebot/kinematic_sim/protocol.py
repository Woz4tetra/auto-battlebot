"""Lockstep sim protocol: a version preamble, then length-prefixed sim.proto messages."""

from __future__ import annotations

import socket
import struct

from auto_battlebot.msg.sim import sim_pb2

PREAMBLE: bytes = b"auto-battlebot sim v2".ljust(24, b"\0")
MAX_MESSAGE_BYTES: int = 64 * 1024 * 1024
_LENGTH = struct.Struct("<I")
_SOCK_BUF_SIZE: int = 4 * 1024 * 1024


def configure_socket(sock: socket.socket) -> None:
    """Apply low-latency socket options (TCP_NODELAY, large buffers)."""
    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, _SOCK_BUF_SIZE)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, _SOCK_BUF_SIZE)


def recv_all(sock: socket.socket, n: int) -> bytes:
    buf = bytearray()
    while len(buf) < n:
        chunk = sock.recv(n - len(buf))
        if not chunk:
            raise ConnectionError("client disconnected")
        buf.extend(chunk)
    return bytes(buf)


def accept_handshake(sock: socket.socket) -> None:
    """Echo the client's version preamble, or raise when it speaks another protocol."""
    if recv_all(sock, len(PREAMBLE)) != PREAMBLE:
        raise ConnectionError(
            "sim protocol mismatch: the C++ binary does not speak "
            f"{PREAMBLE.rstrip(bytes(1)).decode()!r}. Rebuild it from this checkout."
        )
    sock.sendall(PREAMBLE)


def recv_request(sock: socket.socket) -> sim_pb2.StepRequest:
    (length,) = _LENGTH.unpack(recv_all(sock, _LENGTH.size))
    if length > MAX_MESSAGE_BYTES:
        raise ConnectionError(f"StepRequest length {length} is over {MAX_MESSAGE_BYTES} bytes")
    return sim_pb2.StepRequest.FromString(recv_all(sock, length))


def send_response(sock: socket.socket, response: sim_pb2.StepResponse) -> None:
    payload = response.SerializeToString()
    sock.sendall(_LENGTH.pack(len(payload)))
    sock.sendall(payload)
