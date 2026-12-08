"""Command line: humanoid-zoo list | run | scorecard | video."""
from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

from .adapters import REGISTRY, controller_class
from .protocol import TESTS


def main(argv=None) -> None:
    p = argparse.ArgumentParser(prog="humanoid-zoo", description="CPU-MuJoCo controller zoo with a robustness scorecard.")
    sub = p.add_subparsers(dest="cmd", required=True)
    sub.add_parser("list", help="show the available controllers")
    run = sub.add_parser("run", help="run the tests for one controller and save a JSON result")
    run.add_argument("controller", choices=sorted(REGISTRY))
    run.add_argument("--tests", default=",".join(TESTS), help=f"comma-separated, from: {','.join(TESTS)}")
    run.add_argument("--seeds", type=int, default=5)
    run.add_argument("--out", type=Path, default=Path("results"))
    sc = sub.add_parser("scorecard", help="build scorecard.json, SCORECARD.md and the push plot")
    sc.add_argument("--results", type=Path, default=Path("results"))
    sc.add_argument("--out", type=Path, default=Path("."))
    vid = sub.add_parser("video", help="render a GIF of a controller walking and taking a push")
    vid.add_argument("controller", choices=sorted(REGISTRY))
    vid.add_argument("--out", type=Path, default=Path("media"))
    vid.add_argument("--push", type=float, default=1.0, help="push size in m/s (impulse / mass)")
    args = p.parse_args(argv)

    if args.cmd == "list":
        for name in sorted(REGISTRY):
            s = controller_class(name).spec
            print(f"{name:22s} {s.robot:22s} {1 / s.ctrl_dt:.0f} Hz  dt={s.sim_dt}  {s.licence}")
    elif args.cmd == "run":
        from .protocol import run_tests

        tests = tuple(t for t in args.tests.split(",") if t)
        if bad := set(tests) - set(TESTS):
            p.error(f"unknown tests: {sorted(bad)}")
        start = time.time()
        result = run_tests(controller_class(args.controller)(), tests, args.seeds)
        args.out.mkdir(parents=True, exist_ok=True)
        path = args.out / f"{args.controller}.json"
        path.write_text(json.dumps(result, indent=1))
        print(f"wrote {path} in {time.time() - start:.0f} s")
    elif args.cmd == "scorecard":
        from .scorecard import write

        print(write(args.results, args.out))
    elif args.cmd == "video":
        from .media import record

        path = args.out / f"{args.controller}.gif"
        ok = record(controller_class(args.controller)(), path, args.push)
        print(f"wrote {path} ({'stayed up' if ok else 'fell'})")


if __name__ == "__main__":
    main()
