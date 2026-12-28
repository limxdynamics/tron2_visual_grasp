"""Listen-address policy for the local web consoles.

The consoles stream camera frames and can expose robot/mission controls. They
have no user authentication or TLS, so they listen on loopback by default.
Exposing a console to the LAN is always an explicit opt-in.
"""

from __future__ import annotations

LOOPBACK_HOST = "127.0.0.1"
LAN_HOST = "0.0.0.0"
WEB_HOSTS = (LOOPBACK_HOST, LAN_HOST)


def validate_web_host(host: str | None) -> str:
    """Return a supported listen address; reject values that are not explicit."""
    value = LOOPBACK_HOST if host is None else str(host).strip()
    if value not in WEB_HOSTS:
        raise ValueError(
            f"web host must be {LOOPBACK_HOST} (local only) or {LAN_HOST} "
            f"(LAN, unauthenticated); got {host!r}"
        )
    return value
