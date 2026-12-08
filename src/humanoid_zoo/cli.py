"""Command line: humanoid-zoo list | run | scorecard | video | gap."""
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
    gap = sub.add_parser("gap", help="reality-gap atlas: perturb the simulation and find what breaks a policy (simulation only)")
    gsub = gap.add_subparsers(dest="gap_cmd", required=True)
    gsub.add_parser("axes", help="list the perturbation axes, their units, grids and models")
    grun = gsub.add_parser("run", help="run the atlas experiments for one controller and save a JSON result")
    grun.add_argument("controller", choices=sorted(REGISTRY))
    grun.add_argument("--stages", default="oat,numerics,sobol,floor,pairs,trained", help="comma-separated; pairs needs oat and sobol, floor needs sobol")
    grun.add_argument("--seeds", type=int, default=10)
    grun.add_argument("--n", type=int, default=256, help="base rows of the Saltelli design; episodes = n x (axes + 2)")
    grun.add_argument("--procs", type=int, default=4)
    grun.add_argument("--box-scale", type=float, default=1.0, help="shrink the joint box of the sobol stage towards nominal (stored separately)")
    grun.add_argument("--out", type=Path, default=Path("gap_results"))
    gat = gsub.add_parser("atlas", help="build ATLAS.md and its figures from the result files")
    gat.add_argument("--results", type=Path, default=Path("gap_results"))
    gat.add_argument("--out", type=Path, default=Path("."))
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
    elif args.cmd == "gap":
        from . import atlas
        from .gap import AXES

        if args.gap_cmd == "axes":
            for name, a in AXES.items():
                box = f"{a.box[0]:g} to {a.box[1]:g}" if a.box else "-"
                print(f"{name:20s} {a.unit:12s} nominal {'released' if a.nominal is None else format(a.nominal, 'g'):9s} joint box {box:12s} {a.model}")
        elif args.gap_cmd == "run":
            stages = tuple(s for s in args.stages.split(",") if s)
            if bad := set(stages) - set(atlas.STAGES):
                p.error(f"unknown stages: {sorted(bad)}")
            start = time.time()
            path = atlas.run(args.controller, stages, args.seeds, args.n, args.procs, args.out, args.box_scale)
            print(f"wrote {path} in {time.time() - start:.0f} s")
        else:
            atlas.write(args.results, args.out)
            print(f"wrote {args.out / 'ATLAS.md'} and {args.out / 'atlas'}/")
    elif args.cmd == "video":
        from .media import record

        path = args.out / f"{args.controller}.gif"
        ok = record(controller_class(args.controller)(), path, args.push)
        print(f"wrote {path} ({'stayed up' if ok else 'fell'})")


if __name__ == "__main__":
    main()
