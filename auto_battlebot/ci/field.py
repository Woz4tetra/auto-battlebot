"""Field mode: keep working on field/ branches while Forgejo is down."""

from __future__ import annotations

FIELD_PREFIX = "field/"
GATEWAY_CODES = (502, 503, 504)
UNREACHABLE_HINT = (
    "Forgejo unreachable. Do not debug or restart the server unless the user asks. "
    "Start work with `forge branch new --field <slug> ...`, "
    "check it with the repo's own lint and tests instead of CI, and push it to GitHub "
    "with `forge branch push-github` only when the user asks. "
    "Once Forgejo is back, `forge branch promote` opens the issue and numbers the branch."
)
