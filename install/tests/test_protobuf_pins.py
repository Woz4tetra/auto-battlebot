import subprocess
from importlib.metadata import requires
from pathlib import Path

from packaging.requirements import Requirement

from auto_battlebot.compat import tomllib
from auto_battlebot.paths import REPO_ROOT

INSTALLER = REPO_ROOT / "install" / "install_protobuf.sh"


def pinned_cpp_version() -> str:
    return (REPO_ROOT / ".protobuf-version").read_text().strip()


def exact_pin(requirement: str) -> str:
    specifiers = list(Requirement(requirement).specifier)
    assert len(specifiers) == 1 and specifiers[0].operator == "==", requirement
    return specifiers[0].version


def pyproject_protobuf_pin() -> str:
    with (REPO_ROOT / "pyproject.toml").open("rb") as f:
        deps = tomllib.load(f)["project"]["dependencies"]
    pins = [d for d in deps if Requirement(d).name == "protobuf"]
    assert len(pins) == 1, pins
    return exact_pin(pins[0])


def constraints_protobuf_pin() -> str:
    lines = (REPO_ROOT / "install" / "python_constraints.txt").read_text().splitlines()
    pins = [line for line in lines if line.strip() and Requirement(line).name == "protobuf"]
    assert len(pins) == 1, pins
    return exact_pin(pins[0])


def test_python_runtime_is_the_same_protobuf_release_as_the_cpp_install() -> None:
    python_version = pyproject_protobuf_pin()
    assert python_version.split(".", 1)[1] == pinned_cpp_version()
    assert constraints_protobuf_pin() == python_version


def test_pinned_grpcio_tools_accepts_the_pinned_protobuf() -> None:
    installed = requires("grpcio-tools") or []
    ranges = [Requirement(r).specifier for r in installed if Requirement(r).name == "protobuf"]
    assert len(ranges) == 1, installed
    assert pyproject_protobuf_pin() in ranges[0]


def test_every_platform_install_that_pins_llvm_also_installs_protobuf() -> None:
    scripts = sorted((REPO_ROOT / "scripts").glob("install_*.sh"))
    pinned = [s for s in scripts if "\ninstall_llvm_toolchain\n" in s.read_text()]
    assert pinned
    for script in pinned:
        text = script.read_text()
        assert 'source "$PROJECT_ROOT/install/install_protobuf.sh"' in text, script.name
        assert "\ninstall_protobuf\n" in text, script.name


def run_installer(
    tmp_path: Path, prefix: Path, curl_exit: int
) -> tuple[subprocess.CompletedProcess[str], list[str]]:
    fake_bin = tmp_path / "bin"
    fake_bin.mkdir()
    log = tmp_path / "calls.log"
    for name, exit_code in (("curl", curl_exit), ("cmake", 0), ("sudo", 0)):
        fake = fake_bin / name
        fake.write_text(f'#!/bin/bash\necho "{name} $*" >> "{log}"\nexit {exit_code}\n')
        fake.chmod(0o755)
    result = subprocess.run(
        ["/bin/bash", "-c", f"source {INSTALLER}\ninstall_protobuf && echo after-install\n"],
        env={"PATH": f"{fake_bin}:/usr/bin:/bin", "PROTOBUF_PREFIX": str(prefix)},
        capture_output=True,
        text=True,
    )
    calls = log.read_text().splitlines() if log.exists() else []
    return result, calls


def test_installer_skips_the_build_when_protoc_reports_the_pinned_version(tmp_path: Path) -> None:
    prefix = tmp_path / "prefix"
    (prefix / "bin").mkdir(parents=True)
    protoc = prefix / "bin" / "protoc"
    protoc.write_text(f'#!/bin/bash\necho "libprotoc {pinned_cpp_version()}"\n')
    protoc.chmod(0o755)
    result, calls = run_installer(tmp_path, prefix, curl_exit=0)
    assert result.returncode == 0, result.stderr
    assert "already installed" in result.stdout
    assert calls == []


def test_installer_fails_inside_an_and_chain_when_the_download_fails(tmp_path: Path) -> None:
    result, calls = run_installer(tmp_path, tmp_path / "prefix", curl_exit=22)
    assert result.returncode != 0
    assert "after-install" not in result.stdout
    assert [c.split()[0] for c in calls] == ["curl"]
