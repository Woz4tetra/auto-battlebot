from __future__ import annotations

import socket
import struct
import threading
from collections.abc import Iterator

import pytest

from auto_battlebot.kinematic_sim import protocol
from auto_battlebot.kinematic_sim.config.kinematic import KinematicSimConfig
from auto_battlebot.kinematic_sim.kinematic_sim_server import KinematicServer
from auto_battlebot.msg.sim import sim_pb2
from auto_battlebot.paths import REPO_ROOT


@pytest.fixture
def pair() -> Iterator[tuple[socket.socket, socket.socket]]:
    client, server = socket.socketpair()
    client.settimeout(10)
    server.settimeout(10)
    with client, server:
        yield client, server


def _framed(message: sim_pb2.StepRequest) -> bytes:
    payload = message.SerializeToString()
    return struct.pack("<I", len(payload)) + payload


def test_preamble_is_as_long_as_the_packed_request_it_replaced() -> None:
    assert len(protocol.PREAMBLE) == struct.calcsize("<ddd")


def test_preamble_matches_the_cpp_client() -> None:
    header = (REPO_ROOT / "include/simulation/sim_connection.hpp").read_text()
    text = protocol.PREAMBLE.rstrip(b"\0").decode()
    assert f'"{text}\\0\\0\\0", 24' in header


def test_handshake_echoes_the_preamble(pair: tuple[socket.socket, socket.socket]) -> None:
    client, server = pair
    client.sendall(protocol.PREAMBLE)
    protocol.accept_handshake(server)
    assert protocol.recv_all(client, len(protocol.PREAMBLE)) == protocol.PREAMBLE


def test_packed_struct_client_is_refused(pair: tuple[socket.socket, socket.socket]) -> None:
    client, server = pair
    client.sendall(struct.pack("<ddd", 0.0, 0.0, 0.0))
    with pytest.raises(ConnectionError, match="protocol mismatch.*Rebuild"):
        protocol.accept_handshake(server)


@pytest.mark.parametrize("command", [(0.5, 0.1, -0.25), (0.0, 0.0, 0.0)])
def test_request_round_trip(
    pair: tuple[socket.socket, socket.socket], command: tuple[float, float, float]
) -> None:
    client, server = pair
    sent = sim_pb2.StepRequest(linear_x=command[0], linear_y=command[1], angular_z=command[2])
    client.sendall(_framed(sent))
    assert protocol.recv_request(server) == sent


def test_oversized_length_is_refused(pair: tuple[socket.socket, socket.socket]) -> None:
    client, server = pair
    client.sendall(struct.pack("<I", protocol.MAX_MESSAGE_BYTES + 1))
    with pytest.raises(ConnectionError, match="over"):
        protocol.recv_request(server)


def test_server_answers_each_request_with_a_complete_response(
    pair: tuple[socket.socket, socket.socket],
) -> None:
    client, server = pair
    cfg = KinematicSimConfig()
    cfg.viewer.enable = False
    cfg.sim.max_ticks = 2
    sim = KinematicServer(cfg)
    worker = threading.Thread(target=sim.handle_client, args=(server,), daemon=True)
    worker.start()
    for tick in range(2):
        client.sendall(_framed(sim_pb2.StepRequest()))
        (length,) = struct.unpack("<I", protocol.recv_all(client, 4))
        response = sim_pb2.StepResponse.FromString(protocol.recv_all(client, length))
        pixels = response.width * response.height
        assert (response.width, response.height) == (cfg.camera.res_width, cfg.camera.res_height)
        assert len(response.rgb) == pixels * 3
        assert len(response.depth) == pixels * 4
        assert len(response.tf_matrix) == 16
        assert len(response.ground_truth) == 1 + len(cfg.opponents)
        assert len(response.measurement.poses) == len(response.ground_truth)
        assert response.sim_time == pytest.approx(tick * cfg.sim.dt)
    worker.join(timeout=10)
    assert not worker.is_alive()
