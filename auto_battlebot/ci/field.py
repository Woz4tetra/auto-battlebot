"""Field mode: keep working on field/ branches while Forgejo is down."""

from __future__ import annotations

from pathlib import Path

FIELD_PREFIX = "field/"
MARKER = Path.home() / ".auto-battlebot-field-mode"
GATEWAY_CODES = (502, 503, 504)
UNREACHABLE_HINT = (
    "Forgejo unreachable. Do not debug or restart the server unless the user asks. "
    "Start work with `python -m auto_battlebot.ci.forge branch new --field <slug> ...`, "
    "check it with scripts/lint and scripts/verify instead of CI, and push it to GitHub "
    "with `forge branch push-github` only when the user asks. "
    "Once Forgejo is back, `forge branch promote` opens the issue and numbers the branch."
)


def field_mode_on() -> bool:
    """True when the user has switched this machine to field mode."""
    return MARKER.exists()
