from __future__ import annotations

import shutil
import subprocess
from pathlib import Path

from auto_battlebot.paths import REPO_ROOT

SCRIPT = Path("firmware/mr_stabs_mk2/scripts/ota")
HELPER = Path("scripts/jetson_ssh.sh")
FAKE = '#!/bin/sh\necho "$(basename "$0") $*" >> "$FAKE_LOG"\n'
FAKE_SSH = """#!/bin/sh
echo "ssh $*" >> "$FAKE_LOG"
if [ "$1" = "-G" ]; then echo "user configured"; exit 0; fi
case " $* " in
    *" BatchMode=yes "*) case " $* " in *" $FAKE_SSH_ACCEPTS@"*) exit 0 ;; *) exit 255 ;; esac ;;
esac
"""


def run_ota(tmp_path: Path, extra_env: dict[str, str], *args: str) -> list[str]:
    repo = tmp_path / "repo"
    for path in (SCRIPT, HELPER):
        (repo / path).parent.mkdir(parents=True, exist_ok=True)
        shutil.copy(REPO_ROOT / path, repo / path)
    python = repo / "venv/bin/python"
    python.parent.mkdir(parents=True)
    python.write_text('#!/bin/sh\necho "python $*" >> "$FAKE_LOG"\n')
    python.chmod(0o755)
    bin_dir = tmp_path / "bin"
    bin_dir.mkdir()
    for name, body in (("platformio", FAKE), ("scp", FAKE), ("ssh", FAKE_SSH)):
        fake = bin_dir / name
        fake.write_text(body)
        fake.chmod(0o755)
    home = tmp_path / "home"
    home.mkdir(exist_ok=True)
    log = tmp_path / "log"
    env = {
        "PATH": f"{bin_dir}:/usr/bin:/bin",
        "HOME": str(home),
        "FAKE_LOG": str(log),
        "FAKE_SSH_ACCEPTS": "nobody",
        **extra_env,
    }
    subprocess.run([str(repo / SCRIPT), *args], env=env, check=True, capture_output=True)
    return log.read_text().splitlines()


def transport(lines: list[str]) -> list[str]:
    return [line for line in lines if line.startswith(("scp ", "ssh -t "))]


def test_jetson_key_pins_the_identity_on_ssh_and_scp(tmp_path: Path) -> None:
    lines = run_ota(
        tmp_path, {"JETSON_KEY": "/keys/jetson", "JETSON_HOST": "orin", "JETSON_USER": "tester"}
    )
    assert len(transport(lines)) == 2
    for line in transport(lines):
        assert "-i /keys/jetson -o IdentitiesOnly=yes" in line


def test_key_named_after_the_host_is_picked_up(tmp_path: Path) -> None:
    key = tmp_path / "home/.ssh/orin"
    key.parent.mkdir(parents=True, exist_ok=True)
    key.write_text("")
    lines = run_ota(tmp_path, {"JETSON_HOST": "orin.local", "JETSON_USER": "tester"})
    assert all(f"-i {key} -o IdentitiesOnly=yes" in line for line in transport(lines))


def test_no_key_leaves_the_agent_to_choose(tmp_path: Path) -> None:
    lines = run_ota(tmp_path, {"JETSON_HOST": "orin", "JETSON_USER": "tester"})
    assert len(transport(lines)) == 2
    assert not any("IdentitiesOnly" in line for line in transport(lines))


def test_host_argument_names_the_dongle_host(tmp_path: Path) -> None:
    lines = run_ota(tmp_path, {}, "user@192.168.50.183")
    scp, ssh = transport(lines)
    assert scp.endswith("user@192.168.50.183:/tmp/mr_stabs_mk2_firmware.bin")
    assert "user@192.168.50.183 " in ssh
    assert "--manage-service" in ssh


def test_user_is_probed_with_the_host_key(tmp_path: Path) -> None:
    key = tmp_path / "home/.ssh/auto-battlebot-compute-2"
    key.parent.mkdir(parents=True, exist_ok=True)
    key.write_text("")
    lines = run_ota(tmp_path, {"FAKE_SSH_ACCEPTS": "user"}, "auto-battlebot-compute-2.local")
    scp, _ = transport(lines)
    assert scp.endswith("user@auto-battlebot-compute-2.local:/tmp/mr_stabs_mk2_firmware.bin")


def test_local_flashes_through_this_machine_and_manages_the_service(tmp_path: Path) -> None:
    lines = run_ota(tmp_path, {}, "--local", "/dev/ttyACM3")
    assert not transport(lines)
    flash = next(line for line in lines if line.startswith("python "))
    assert "--port /dev/ttyACM3" in flash
    assert "--manage-service" in flash
