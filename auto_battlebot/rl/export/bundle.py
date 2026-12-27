"""Write a model bundle directory for `RlPolicyNavigation` (plan section 12)."""

from __future__ import annotations

import hashlib
import json
import struct
import subprocess
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import numpy.typing as npt
import torch

from auto_battlebot.json_types import JsonObject
from auto_battlebot.rl.export.rtneural import dense_layers, fold_normalization, run_json, to_json
from auto_battlebot.rl.policies.mlp import MlpGaussianPolicy

FORMAT_VERSION = 1
ESPNOW_PROTOCOL_VERSION = 2
MK2_ESPNOW_COMMAND_CHAIN: dict[str, str] = {
    "transmitter": "EspNowTransmitter",
    "drive_processor": "DifferentialDriveProcessor",
    "max_motor_rpm_per_s": "0",
    "protocol_version": str(ESPNOW_PROTOCOL_VERSION),
}
SELFTEST_MAGIC = b"RLST"
SELFTEST_VERSION = 1

Float32Matrix = npt.NDArray[np.float32]


@dataclass
class BundleSpec:
    run_id: str
    obs_spec_version: int
    obs_dim: int
    action_dim: int
    model: JsonObject
    selftest_obs: Float32Matrix
    selftest_actions: Float32Matrix
    decoder_scale: tuple[float, ...] = (1.0, 1.0)
    policy_period_ticks: int = 5
    tolerance: float = 1e-4
    command_chain: dict[str, str] = field(default_factory=lambda: dict(MK2_ESPNOW_COMMAND_CHAIN))

    def __post_init__(self) -> None:
        for name, array, width in (
            ("selftest_obs", self.selftest_obs, self.obs_dim),
            ("selftest_actions", self.selftest_actions, self.action_dim),
        ):
            if array.dtype != np.float32 or array.ndim != 2 or array.shape[1] != width:
                raise ValueError(
                    f"{name} must be float32 [N, {width}], got {array.dtype} {array.shape}"
                )

    def actor_json(self) -> str:
        return json.dumps(self.model)

    def actor_sha256(self) -> str:
        return hashlib.sha256(self.actor_json().encode()).hexdigest()


def git_hash(repo: Path) -> str:
    try:
        return subprocess.run(
            ["git", "-C", str(repo), "rev-parse", "--short", "HEAD"],
            capture_output=True,
            text=True,
            check=True,
        ).stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        return "unknown"


@torch.no_grad()
def spec_from_policy(
    policy: MlpGaussianPolicy,
    run_id: str,
    obs_spec_version: int,
    sample_obs: torch.Tensor,
    count: int = 16,
) -> BundleSpec:
    """Fold frozen normalization into the actor and take self-test pairs from real observations."""
    norm = policy.norm
    layers = fold_normalization(
        dense_layers(policy.actor),
        norm.mean.double().cpu().numpy(),
        norm.std.double().cpu().numpy(),
    )
    model = to_json(layers)
    obs = sample_obs[:count].float().cpu()
    torch_actions = torch.tanh(policy.actor(norm(obs.to(norm.mean.device)))).cpu().double().numpy()
    json_actions = np.tanh(run_json(model, obs.double().numpy()))
    err = float(np.abs(json_actions - torch_actions).max())
    if err > 1e-4:
        raise RuntimeError(f"exported JSON disagrees with PyTorch by {err:.3g}")
    return BundleSpec(
        run_id=run_id,
        obs_spec_version=obs_spec_version,
        obs_dim=int(obs.shape[1]),
        action_dim=int(torch_actions.shape[1]),
        model=model,
        selftest_obs=obs.numpy().astype(np.float32),
        selftest_actions=torch_actions.astype(np.float32),
    )


def format_command_chain(chain: dict[str, str]) -> str:
    """TOML body of a [command_chain] table, one quoted string per key in sorted order."""
    return "".join(f'{key} = "{chain[key]}"\n' for key in sorted(chain))


def write_bundle(spec: BundleSpec, out_dir: Path, repo: Path) -> Path:
    """Write a new bundle directory. Raises FileExistsError rather than replace one."""
    out_dir.mkdir(parents=True)
    (out_dir / "actor.rtneural.json").write_text(spec.actor_json())
    with open(out_dir / "selftest.bin", "wb") as f:
        n = spec.selftest_obs.shape[0]
        f.write(SELFTEST_MAGIC)
        f.write(struct.pack("<IIII", SELFTEST_VERSION, n, spec.obs_dim, spec.action_dim))
        f.write(spec.selftest_obs.astype("<f4").tobytes())
        f.write(spec.selftest_actions.astype("<f4").tobytes())
    scale = ", ".join(f"{s:.6g}" for s in spec.decoder_scale)
    manifest = f"""format_version = {FORMAT_VERSION}
run_id = "{spec.run_id}"
git_hash = "{git_hash(repo)}"
policy_kind = "NETWORK"
obs_spec_version = {spec.obs_spec_version}
execution = "INLINE"
policy_period_ticks = {spec.policy_period_ticks}

[decoder]
kind = "SQUASHED"
scale = [{scale}]

[[networks]]
name = "actor"
runtime = "RTNEURAL"
file = "actor.rtneural.json"
inputs = [{{ name = "obs.vector", shape = [{spec.obs_dim}] }}]
outputs = [{{ name = "action", shape = [{spec.action_dim}] }}]

[selftest]
file = "selftest.bin"
tolerance = {spec.tolerance:g}

[command_chain]
{format_command_chain(spec.command_chain)}"""
    (out_dir / "manifest.toml").write_text(manifest)
    return out_dir


def read_selftest(path: Path) -> tuple[np.ndarray, np.ndarray]:
    data = path.read_bytes()
    if data[:4] != SELFTEST_MAGIC:
        raise ValueError(f"{path}: not a self-test file")
    version, n, d, a = struct.unpack("<IIII", data[4:20])
    if version != SELFTEST_VERSION:
        raise ValueError(f"{path}: self-test version {version}, expected {SELFTEST_VERSION}")
    obs = np.frombuffer(data, dtype="<f4", count=n * d, offset=20).reshape(n, d)
    act = np.frombuffer(data, dtype="<f4", count=n * a, offset=20 + 4 * n * d).reshape(n, a)
    return obs, act
