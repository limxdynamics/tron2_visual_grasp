"""Read-only ROS 2 navigation diagnostics: workspace, navigation processes, maps, and live topics."""

from __future__ import annotations

import argparse
import json
import sys
import threading
import time
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from navigation.maps import NavMapCatalog
from navigation.runtime import BridgeProcess, Workspace, stack_processes
from utils.camera_utils import load_config


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", default="config/default.yaml")
    parser.add_argument("--seconds", type=float, default=0.0,
                        help="Also subscribe to live topics for this many seconds (publishes nothing)")
    args = parser.parse_args()
    cfg = load_config(PROJECT_ROOT / args.config)
    workspace = Workspace(cfg)
    problems = workspace.problems()
    report = {
        "workspace": str(workspace.root), "workspace_problems": problems,
        "navigation_processes": stack_processes(),
        "maps": NavMapCatalog(cfg, PROJECT_ROOT).entries(),
    }
    healthy = not problems
    if args.seconds > 0:
        latest: dict[str, dict] = {}
        lock = threading.Lock()

        def remember(message: dict) -> None:
            with lock:
                latest[message.get("t", "?")] = message

        bridge = BridgeProcess(workspace, remember, read_only=True, node_name="tennis_route_status")
        try:
            bridge.start()
            time.sleep(args.seconds)
        finally:
            bridge.close()
        report["live"] = latest
        healthy = healthy and "pose" in latest
    print(json.dumps(report, ensure_ascii=False, indent=2, default=str))
    return 0 if healthy else 1


if __name__ == "__main__":
    raise SystemExit(main())
