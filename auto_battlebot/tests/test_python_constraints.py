"""The venv matches install/python_constraints.txt for every pin whose marker applies here."""

from __future__ import annotations

import sys
from importlib.metadata import PackageNotFoundError, version
from importlib.util import find_spec
from pathlib import Path

import pytest
from packaging.requirements import Requirement

from auto_battlebot.paths import REPO_ROOT

pytestmark = pytest.mark.jetson

CONSTRAINTS = REPO_ROOT / "install" / "python_constraints.txt"


def applicable_pins() -> list[Requirement]:
    pins = [Requirement(line) for line in CONSTRAINTS.read_text().splitlines() if line.strip()]
    return [pin for pin in pins if pin.marker is None or pin.marker.evaluate()]


def test_every_pin_is_exact() -> None:
    for line in CONSTRAINTS.read_text().splitlines():
        specifiers = list(Requirement(line).specifier)
        assert len(specifiers) == 1 and specifiers[0].operator == "==", line


def test_each_package_has_one_pin_on_this_platform() -> None:
    names = [pin.name.lower() for pin in applicable_pins()]
    assert len(names) == len(set(names))


def cv2_comes_from_a_system_build() -> bool:
    """True when the venv imports a source-built cv2 in place of the opencv-python wheel."""
    spec = find_spec("cv2")
    if spec is None or spec.origin is None:
        return False
    return not Path(spec.origin).resolve().is_relative_to(Path(sys.prefix).resolve())


def test_installed_versions_match_the_constraints() -> None:
    drifted = []
    system_cv2 = cv2_comes_from_a_system_build()
    for pin in applicable_pins():
        if system_cv2 and pin.name.lower() == "opencv-python":
            continue
        try:
            installed = version(pin.name)
        except PackageNotFoundError:
            drifted.append(f"{pin.name}: not installed, pinned {pin.specifier}")
            continue
        if installed not in pin.specifier:
            drifted.append(f"{pin.name}: {installed}, pinned {pin.specifier}")
    assert not drifted, "run scripts/setup_python.sh --no-recreate:\n" + "\n".join(drifted)
