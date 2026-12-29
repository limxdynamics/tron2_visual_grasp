"""Navigation map catalog tool: register maps built with LimX navi.sh."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from navigation.maps import NavMapCatalog, alignment_score, read_pcd_xyz
from navigation.protocol import RouteError
from utils.camera_utils import load_config


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", default="config/default.yaml")
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("list", help="List catalog maps and whether their navigation data exists")
    adder = commands.add_parser("add", help="Register a map made with ./navi.sh map/save/pct")
    adder.add_argument("name")
    adder.add_argument("--force", action="store_true")
    checker = commands.add_parser("check", help="Re-score preview/PCD alignment of a catalog map")
    checker.add_argument("name")
    args = parser.parse_args()
    catalog = NavMapCatalog(load_config(PROJECT_ROOT / args.config), PROJECT_ROOT)
    try:
        if args.command == "list":
            print(json.dumps(catalog.entries(), ensure_ascii=False, indent=2))
        elif args.command == "add":
            print(f"[nav-map] Registered {catalog.add_limx(args.name, force=args.force)}")
        else:
            directory = catalog.catalog / catalog.check_name(args.name)
            entry = next(e for e in catalog.entries() if e["name"] == args.name)
            print(f"{args.name}: {alignment_score(read_pcd_xyz(Path(entry['localization_pcd'])), directory):.0%}")
        return 0
    except (RouteError, StopIteration, KeyError, OSError) as exc:
        print(f"[nav-map] Failed: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
