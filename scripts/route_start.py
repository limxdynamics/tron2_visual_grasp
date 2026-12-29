"""One-command route startup over ROS 2 navigation."""

from __future__ import annotations

import argparse
import logging
import signal
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from route.launcher import RouteLauncher
from utils.camera_utils import load_config
from web.bind import WEB_HOSTS


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", default="config/default.yaml")
    parser.add_argument("--web-port", type=int)
    parser.add_argument("--web-host", choices=WEB_HOSTS, default=None,
                        help="Web bind address; default navigation.web_host (127.0.0.1). "
                             "0.0.0.0 exposes the unauthenticated page to the LAN")
    parser.add_argument("--no-motion", action="store_true", help="Do not permit the web UI to authorize real motion")
    parser.add_argument("--check", action="store_true", help="Inspect configuration/processes only; start nothing")
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(message)s")
    try:
        path = (PROJECT_ROOT / args.config).resolve()
        cfg = load_config(path)
        launcher = RouteLauncher(PROJECT_ROOT, path, cfg, allow_motion=not args.no_motion,
                                 port=args.web_port, host=args.web_host)
        if args.check:
            launcher.inspect()
            print("[Check] PASS: configuration and process checks passed; navigation stack and task not started.")
            return 0

        def stop(_signal, _frame):
            launcher.stop_requested.set()
        signal.signal(signal.SIGINT, stop)
        signal.signal(signal.SIGTERM, stop)
        return launcher.run()
    except KeyboardInterrupt:
        print("Interrupted; check service state before continuing.", file=sys.stderr)
        return 130
    except Exception as exc:
        logging.error("One-command startup failed: %s", exc)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
