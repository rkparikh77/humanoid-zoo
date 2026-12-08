"""The reality-gap atlas: run the perturbation experiments for one controller, then turn the
result files into ATLAS.md and its figures. Simulation only (CPU MuJoCo)."""
from __future__ import annotations

import itertools
import json
import time
from multiprocessing import Pool
from pathlib import Path

import numpy as np

from .adapters import controller_class
from .gap import AXES, INTEGRATORS, GapRig, trained_ranges
from .protocol import TRACK_COMMANDS, TRACK_DURATION, windowed
from .scorecard import COLOURS
from .sensitivity import crossing, crossing_interval, saltelli_design, sobol_indices
from .stats import bootstrap_mean, wilson

COMMAND_NAME = "forward 0.5"
COMMAND = TRACK_COMMANDS[COMMAND_NAME]
STAGES = ("oat", "numerics", "sobol", "pairs", "trained")
BISECTIONS = 5
PAIR_GRID = 7
TRAINED_POINTS = 200
SOBOL_AXES = [k for k, a in AXES.items() if a.box]
_rigs: dict[str, GapRig] = {}  # one per worker process


def evaluate(name: str, gap: dict, seeds) -> dict:
    """Run the walking task once per seed under one perturbation. Lists are in seed order."""
    if name not in _rigs:
        _rigs[name] = GapRig(controller_class(name)())
    rig = _rigs[name].set_gap(gap)
    out = {"survived": [], "upright": [], "lin_rmse": []}
    for seed in seeds:
        ep = rig.run(TRACK_DURATION, COMMAND, seed)
        vel = windowed(ep, rig.inner.spec.ctrl_dt)[0]
        out["survived"].append(int(not ep.fell))
        out["upright"].append(1.0 if not ep.fell else ep.fall_time / TRACK_DURATION)
        out["lin_rmse"].append(float(np.sqrt(((vel - COMMAND[:2]) ** 2).sum(axis=1).mean())) if len(vel) else float("nan"))
    return out


def bisect(name: str, axis: str, good: float, bad: float, seeds) -> list[float]:
    """Halve the bracket [good, bad] (survival >= 50% at good, < 50% at bad) BISECTIONS times."""
    for _ in range(BISECTIONS):
        mid = (good + bad) / 2
        if np.mean(evaluate(name, {axis: mid}, seeds)["survived"]) >= 0.5:
            good = mid
        else:
            bad = mid
    return [good, bad]


def _boundaries(name, rows, axis, seeds, pool) -> list[dict]:
    """Per direction away from nominal: the grid crossing, its seed-bootstrap interval and a bisection job."""
    nominal = AXES[axis].nominal
    values = [r["value"] for r in rows]
    outcomes = [r["survived"] for r in rows]
    rates = [float(np.mean(o)) for o in outcomes]
    out = []
    for d in (-1, 1):
        side = sorted((v for v in values if (v - nominal) * d > 0), key=lambda v: abs(v - nominal))
        if not side:
            continue
        b = {"direction": d, "limit": side[-1], "x50": crossing(values, rates, nominal, d),
             "x50_ci": crossing_interval(values, outcomes, nominal, d)}
        bad = next((v for v in side if rates[values.index(v)] < 0.5), None)
        if bad is not None:
            good = ([nominal] + side)[side.index(bad)]
            b["_job"] = pool.apply_async(bisect, (name, axis, good, bad, seeds))
        out.append(b)
    return out


def run(name: str, stages=STAGES, seeds: int = 10, n: int = 256, procs: int = 4, out: Path = Path("gap_results")) -> Path:
    path = Path(out) / f"{name}.json"
    res = json.loads(path.read_text()) if path.exists() else {}
    seed_list = list(range(seeds))
    ranges = trained_ranges(name)
    spec = controller_class(name).spec
    res.update({"controller": name, "robot": spec.robot, "source": spec.source, "command": COMMAND_NAME,
                "duration_s": TRACK_DURATION, "seeds": seeds, "trained_ranges": ranges, "trained_timestep_ms": spec.sim_dt * 1000,
                "integrator": int(controller_class(name)().load_model().opt.integrator)})
    with Pool(procs) as pool:
        ev = lambda gaps, seed_lists=None: pool.starmap(
            evaluate, [(name, g, seed_lists[i] if seed_lists else seed_list) for i, g in enumerate(gaps)], chunksize=4)
        start = time.time()
        if "oat" in stages:
            grid = {k: sorted(set(a.values) | set(ranges.get(k, ()))) for k, a in AXES.items() if a.nominal is not None}
            flat = [(k, v) for k, vs in grid.items() for v in vs]
            oat: dict[str, list] = {k: [] for k in grid}
            for (k, v), r in zip(flat, ev([{k: v} for k, v in flat])):
                oat[k].append({"value": v, **r})
            bounds = {k: _boundaries(name, rows, k, seed_list, pool) for k, rows in oat.items()}
            for b in itertools.chain(*bounds.values()):
                if "_job" in b:
                    b["bisection"] = b.pop("_job").get()
            res["oat"], res["boundaries"] = oat, bounds
        if "numerics" in stages:
            cells = list(itertools.product(AXES["integrator"].values, AXES["timestep"].values))
            res["numerics"] = [{"integrator": i, "timestep": t, **r}
                               for (i, t), r in zip(cells, ev([{"integrator": i, "timestep": t} for i, t in cells]))]
        if "sobol" in stages:
            lo, hi = np.array([AXES[k].box for k in SOBOL_AXES], float).T
            a, b, ab = saltelli_design(n, len(SOBOL_AXES))
            pts = np.concatenate([a, b, ab.reshape(-1, len(SOBOL_AXES))]) * (hi - lo) + lo
            # one seed per base row, shared by A, B and every AB_i of that row
            rs = ev([dict(zip(SOBOL_AXES, p.tolist())) for p in pts], [[j % seeds] for j in range(len(pts))])
            sob = {"axes": SOBOL_AXES, "n": n, "evaluations": len(pts)}
            for key in ("upright", "survived"):
                f = np.array([r[key][0] for r in rs], float)
                sob[key] = {"fA": f[:n].tolist(), "fB": f[n:2 * n].tolist(), "fAB": f[2 * n:].reshape(-1, n).tolist(),
                            **sobol_indices(f[:n], f[n:2 * n], f[2 * n:].reshape(-1, n))}
            k = int(sum(sob["survived"]["fA"]) + sum(sob["survived"]["fB"]))
            sob["box_survival"] = {"survived": k, "trials": 2 * n, "wilson": wilson(k, 2 * n)}
            res["sobol"] = sob
        if "pairs" in stages:
            order = np.argsort(res["sobol"]["upright"]["ST"])[::-1][:3]
            top = [SOBOL_AXES[i] for i in order]
            res["pairs"] = []
            for x, y in itertools.combinations(top, 2):
                xs, ys = (_pair_values(k, res["boundaries"][k], res["oat"][k]) for k in (x, y))
                cells = list(itertools.product(range(PAIR_GRID), repeat=2))
                rs = ev([{x: xs[i], y: ys[j]} for i, j in cells])
                rate = np.zeros((PAIR_GRID, PAIR_GRID))
                for (i, j), r in zip(cells, rs):
                    rate[j, i] = np.mean(r["survived"])
                res["pairs"].append({"x": x, "y": y, "x_values": xs, "y_values": ys, "survival": rate.tolist()})
        if "trained" in stages:
            box = {k: v for k, v in ranges.items() if AXES[k].box and k != "noise"}
            u = np.random.default_rng(1).uniform(size=(TRAINED_POINTS, len(box)))
            gaps = [{"noise": 1.0, **{k: lo + x * (hi - lo) for x, (k, (lo, hi)) in zip(row, box.items())}} for row in u]
            rs = ev(gaps, [[j % seeds] for j in range(TRAINED_POINTS)])
            k = sum(r["survived"][0] for r in rs)
            res["trained_box"] = {"axes": {"noise": (1.0, 1.0), **box}, "survived": k, "trials": TRAINED_POINTS,
                                  "wilson": wilson(k, TRAINED_POINTS), "failures": [g for g, r in zip(gaps, rs) if not r["survived"][0]]}
        res.setdefault("compute_s", {})["+".join(stages)] = round(time.time() - start, 1)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(res, indent=1))
    return path


def _pair_values(axis: str, bounds: list[dict], rows: list[dict]) -> list[float]:
    """PAIR_GRID values from nominal to 1.25 x the nearest 50% boundary (as a fraction of the tested span on
    that side); if neither side has one, to the end of the side with the lower mean upright time."""
    nominal = AXES[axis].nominal
    hit = [b for b in bounds if np.isfinite(b["x50"])]
    if hit:
        b = min(hit, key=lambda b: (b["x50"] - nominal) / (b["limit"] - nominal))
        end = nominal + 1.25 * (b["x50"] - nominal)
        end = min(end, b["limit"]) if b["direction"] > 0 else max(end, b["limit"])
    else:
        mean = lambda b: np.mean([np.mean(r["upright"]) for r in rows if (r["value"] - nominal) * b["direction"] > 0])
        end = min(bounds, key=mean)["limit"]
    return np.linspace(nominal, end, PAIR_GRID).tolist()


# ---- report ----

def _num(x: float) -> str:
    return f"{x:.3g}"


def _boundary_cell(b: dict | None) -> str:
    if b is None:
        return "-"
    if not np.isfinite(b["x50"]):
        return f"not reached by {_num(b['limit'])}"
    lo, hi = sorted(b["x50_ci"])
    ci = f"[{_num(lo) if np.isfinite(lo) else 'beyond ' + _num(b['limit'])}, {_num(hi) if np.isfinite(hi) else 'beyond ' + _num(b['limit'])}]"
    bis = b.get("bisection")
    return f"{_num(b['x50'])} {ci}" + (f"; bisection {_num(bis[0])} to {_num(bis[1])}" if bis else "")


def _range(r: dict, axis: str) -> str:
    t = r["trained_ranges"].get(axis)
    return f"{_num(t[0])} to {_num(t[1])}" if t else "not randomised"


def _inside(r: dict, axis: str) -> list[dict]:
    t = r["trained_ranges"].get(axis)
    return [row for row in r["oat"][axis] if t and t[0] <= row["value"] <= t[1]]


def markdown(results: list[dict]) -> str:
    seeds, n = results[0]["seeds"], results[0]["sobol"]["n"]
    out = [
        "# Reality-gap atlas", "",
        "Which unmodelled effects break a released humanoid locomotion policy first? Every number here is from CPU MuJoCo. "
        "It is a simulation proxy for the gap between a training simulator and a robot: no hardware was involved and "
        "nothing below is a statement about a real robot.", "",
        f"Task: walk at {COMMAND_NAME.split()[1]} m/s forward for {results[0]['duration_s']:g} s. Fall definition, seeds (0 to {seeds - 1}, "
        "the same at every value) and tracking windows are those of the v0.1 scorecard. The policies are MuJoCo Playground's, "
        "unmodified. Each robot gets its own profile; the robots differ in size, actuation and training, so this is not a ranking.", "",
        "Produced by `humanoid-zoo gap run <controller>` for each controller, then `humanoid-zoo gap atlas`. "
        "Axis definitions: `humanoid-zoo gap axes` and [docs/DERIVATIONS.md](docs/DERIVATIONS.md). "
        "\"Trained range\" is the range in the upstream training config at the pinned commit; "
        "it is shaded green in every plot. Predictions and their outcomes: [PREDICTIONS.md](PREDICTIONS.md).", "",
        "## 1. Failure boundaries, one axis at a time", "",
        "The boundary is where survival first drops below 50% moving away from the nominal value, by linear interpolation "
        f"on the tested grid, with a 95% interval from resampling the {seeds} seeds, then a bisection bracket "
        f"({BISECTIONS} halvings, all seeds). \"Not reached\" means survival stayed at or above 50% to the end of the grid. "
        "With many axes and robots, a single boundary is one of many comparisons; read the intervals.", "",
    ]
    for r in results:
        out += [f"### {r['controller']} ({r['robot']})", "",
                "| Axis | Unit | Nominal | Trained range | Boundary below nominal [95% CI] | Boundary above nominal [95% CI] | Lowest survival inside trained range |",
                "|---|---|---|---|---|---|---|"]
        for axis, bounds in r["boundaries"].items():
            by = {b["direction"]: b for b in bounds}
            inside = _inside(r, axis)
            worst = min(inside, key=lambda row: sum(row["survived"])) if inside else None
            low = f"{sum(worst['survived'])}/{len(worst['survived'])} at {_num(worst['value'])}" if worst else "-"
            out.append(f"| {axis} | {AXES[axis].unit} | {_num(AXES[axis].nominal)} | {_range(r, axis)} | "
                       f"{_boundary_cell(by.get(-1))} | {_boundary_cell(by.get(1))} | {low} |")
        out += ["", f"![survival, {r['controller']}](atlas/oat_survival_{r['controller']}.png)", "",
                f"![tracking error, {r['controller']}](atlas/oat_tracking_{r['controller']}.png)", ""]
    out += ["## 2. Simulator numerics", "",
            f"Survived out of {seeds}, by integrator and physics timestep. The released setting is in bold.", ""]
    for r in results:
        steps = sorted({c["timestep"] for c in r["numerics"]})
        own = (r["integrator"], r["trained_timestep_ms"])
        out += [f"**{r['controller']}**", "", "| Integrator | " + " | ".join(f"{_num(t)} ms" for t in steps) + " |", "|---|" + "---|" * len(steps)]
        for i, label in enumerate(INTEGRATORS):
            cells = {c["timestep"]: sum(c["survived"]) for c in r["numerics"] if c["integrator"] == i}
            out.append(f"| {label} | " + " | ".join(f"**{cells[t]}/{seeds}**" if (i, t) == own else f"{cells[t]}/{seeds}" for t in steps) + " |")
        out.append("")
    out += ["## 3. Global sensitivity", "",
            f"All {len(SOBOL_AXES)} continuous axes varied together and uniformly inside the box fixed in PREDICTIONS.md "
            f"(Saltelli design, N = {n} base rows, {results[0]['sobol']['evaluations']} episodes per robot, one seed per row shared across "
            "its A, B and AB rows). Output: fraction of the episode spent upright. S1 is the share of output variance explained by "
            "an axis alone, ST the share that involves it at all (alone or through interactions); intervals are 95% bootstrap over rows. "
            "The indices describe this box only: widen an axis and its index grows.", "",
            "![Sobol indices](atlas/sobol.png)", ""]
    for r in results:
        s, bs = r["sobol"], r["sobol"]["box_survival"]
        u = s["upright"]
        out += [f"**{r['controller']}**: {bs['survived']}/{bs['trials']} of the A and B rows survived "
                f"[{bs['wilson'][0]:.2f}, {bs['wilson'][1]:.2f}]. Sum of S1 = {np.sum(u['S1']):.2f}.", "",
                "| Axis | Box | ST [95% CI] | S1 [95% CI] | ST, survival output |", "|---|---|---|---|---|"]
        for i in np.argsort(u["ST"])[::-1][:6]:
            box = AXES[s["axes"][i]].box
            out.append(f"| {s['axes'][i]} | {_num(box[0])} to {_num(box[1])} {AXES[s['axes'][i]].unit} | {u['ST'][i]:.2f} [{u['ST_ci'][i][0]:.2f}, {u['ST_ci'][i][1]:.2f}] | "
                       f"{u['S1'][i]:.2f} [{u['S1_ci'][i][0]:.2f}, {u['S1_ci'][i][1]:.2f}] | {s['survived']['ST'][i]:.2f} |")
        out.append("")
    out += ["## 4. Interactions", "",
            f"Survival over {seeds} seeds on a {PAIR_GRID} x {PAIR_GRID} grid for each pair among the three axes with the largest ST "
            "for that robot. Each axis runs from its nominal value to 1.25 times its one-at-a-time boundary. "
            "If the axes did not interact, the 50% contour would be a rectangle.", ""]
    out += [f"![pairs, {r['controller']}](atlas/pairs_{r['controller']}.png)\n" for r in results]
    out += ["## 5. Failures inside the trained range", "",
            "Column 2 counts one-at-a-time grid values that lie inside an upstream randomisation range and gave fewer than "
            f"{seeds}/{seeds}. Column 3 draws {TRAINED_POINTS} points uniformly from all of that robot's randomised axes at once, with sensor "
            "noise at the training amplitude. My mass axis scales all links together, where upstream scales each link independently, "
            "so the box is an approximation of the upstream randomiser. Whether the released checkpoints were trained with exactly "
            "the pinned config is not stated upstream.", "",
            "| Controller | Axes randomised upstream (as mapped here) | One-at-a-time values inside the range with a fall | Joint draw from the trained box: survived [95% Wilson] |",
            "|---|---|---|---|"]
    for r in results:
        falls = [f"{a} = {_num(row['value'])}: {sum(row['survived'])}/{seeds}" for a in r["oat"] for row in _inside(r, a) if sum(row["survived"]) < seeds]
        tb = r["trained_box"]
        out.append(f"| {r['controller']} | {', '.join(tb['axes'])} | {'; '.join(falls) or 'none'} | "
                   f"{tb['survived']}/{tb['trials']} [{tb['wilson'][0]:.2f}, {tb['wilson'][1]:.2f}] |")
    return "\n".join(out) + "\n"


def _panel_grid(n: int, cols: int = 6):
    import matplotlib.pyplot as plt

    rows = -(-n // cols)
    fig, axes = plt.subplots(rows, cols, figsize=(2.9 * cols, 2.2 * rows), squeeze=False)
    for ax in axes.ravel()[n:]:
        ax.axis("off")
    return fig, axes.ravel()


def _style(ax):
    ax.grid(color="#e6e6e6", lw=0.6)
    ax.spines[["top", "right"]].set_visible(False)
    ax.tick_params(labelsize=7)


def plot_oat(r: dict, path: Path, metric: str) -> None:
    import matplotlib.pyplot as plt

    fig, axes = _panel_grid(len(r["oat"]))
    for ax, (axis, rows) in zip(axes, r["oat"].items()):
        x = np.arange(len(rows))  # even spacing: the grids are far from uniform
        vals = [row["value"] for row in rows]
        if metric == "survival":
            k = [sum(row["survived"]) for row in rows]
            band = np.array([wilson(c, len(rows[0]["survived"])) for c in k])
            y = np.array(k) / len(rows[0]["survived"])
            ax.axhline(0.5, color="#9c9c9c", lw=0.8, ls=":")
            ax.set_ylim(-0.04, 1.04)
        else:  # mean over the seeds that completed at least one window, bootstrap over seeds
            est = np.array([bootstrap_mean(row["lin_rmse"]) for row in rows])
            y, band = est[:, 0], est[:, 1:]
            ax.set_ylim(0, 0.8)
        ax.fill_between(x, band[:, 0], band[:, 1], color=COLOURS[0], alpha=0.18, lw=0)
        ax.plot(x, y, color=COLOURS[0], marker="o", ms=3, lw=1.5)
        t = r["trained_ranges"].get(axis)
        if t:
            ax.axvspan(np.interp(t[0], vals, x) - 0.15, np.interp(t[1], vals, x) + 0.15, color="#00b894", alpha=0.18, lw=0)
        ax.axvline(vals.index(AXES[axis].nominal), color="#555555", lw=0.8, ls="--")
        ax.set_xticks(x, [_num(v) for v in vals], rotation=60)
        ax.set_title(f"{axis} ({AXES[axis].unit})", loc="left", fontsize=8)
        _style(ax)
    what = "Survival rate (band: 95% Wilson)" if metric == "survival" else "Velocity-tracking RMSE, m/s (band: 95% bootstrap over seeds; falls before 3 s excluded)"
    fig.suptitle(f"{r['controller']}: {what}, one axis at a time. Dashed: nominal. Green: trained range. CPU MuJoCo, simulation only.",
                 x=0.01, ha="left", fontsize=10)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def plot_sobol(results: list[dict], path: Path) -> None:
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(1, len(results), figsize=(4.2 * len(results), 5.2), sharey=True, squeeze=False)
    y = np.arange(len(SOBOL_AXES))[::-1]
    for ax, r in zip(axes[0], results):
        u = r["sobol"]["upright"]
        for key, off, colour, label in (("ST", 0.18, COLOURS[0], "total order ST"), ("S1", -0.18, COLOURS[1], "first order S1")):
            v, ci = np.array(u[key]), np.array(u[key + "_ci"])
            ax.barh(y + off, v, height=0.34, color=colour, label=label)
            ax.errorbar(v, y + off, xerr=[v - ci[:, 0], ci[:, 1] - v], fmt="none", ecolor="#333333", lw=0.8)
        ax.axvline(0, color="#333333", lw=0.6)
        ax.set_title(r["controller"], loc="left", fontsize=10)
        ax.set_xlabel("Share of variance of time upright")
        _style(ax)
    axes[0][0].set_yticks(y, SOBOL_AXES, fontsize=8)
    axes[0][-1].legend(frameon=False, fontsize=8, loc="lower right")
    fig.suptitle("Sobol indices inside the pre-registered box (bars: estimate, whiskers: 95% bootstrap). CPU MuJoCo, simulation only.", x=0.01, ha="left", fontsize=10)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def plot_pairs(r: dict, path: Path) -> None:
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(1, len(r["pairs"]), figsize=(4.4 * len(r["pairs"]), 3.9), squeeze=False)
    for ax, p in zip(axes[0], r["pairs"]):
        im = ax.imshow(np.array(p["survival"]), origin="lower", vmin=0, vmax=1, cmap="viridis", aspect="auto")
        ax.contour(np.array(p["survival"]), levels=[0.5], colors="white", linewidths=1.2)
        for key, vals, line in (("x", p["x_values"], ax.axvline), ("y", p["y_values"], ax.axhline)):
            for edge in r["trained_ranges"].get(p[key], ()):
                if min(vals) <= edge <= max(vals):
                    line(np.interp(edge, sorted(vals), np.argsort(vals)), color="#00e6a8", lw=1.2, ls="--")
        ax.set_xticks(range(PAIR_GRID), [_num(v) for v in p["x_values"]], fontsize=7, rotation=45)
        ax.set_yticks(range(PAIR_GRID), [_num(v) for v in p["y_values"]], fontsize=7)
        ax.set_xlabel(f"{p['x']} ({AXES[p['x']].unit})", fontsize=8)
        ax.set_ylabel(f"{p['y']} ({AXES[p['y']].unit})", fontsize=8)
    fig.colorbar(im, ax=axes[0].tolist(), label="Survival rate", shrink=0.85)
    fig.suptitle(f"{r['controller']}: survival for pairs of its three most important axes. White: 50% contour. "
                 "Dashed green: trained-range edge. Simulation only.", x=0.01, ha="left", fontsize=9)
    fig.savefig(path, dpi=110, bbox_inches="tight")
    plt.close(fig)


def write(results_dir: Path, out_dir: Path) -> str:
    import matplotlib

    matplotlib.use("Agg")
    results = [json.loads(f.read_text()) for f in sorted(Path(results_dir).glob("*.json"))]
    results = [r for r in results if all(k in r for k in ("oat", "numerics", "sobol", "pairs", "trained_box"))]
    if not results:
        raise SystemExit(f"no complete result files in {results_dir}; run `humanoid-zoo gap run <controller>` first")
    figs = Path(out_dir) / "atlas"
    figs.mkdir(parents=True, exist_ok=True)
    for r in results:
        plot_oat(r, figs / f"oat_survival_{r['controller']}.png", "survival")
        plot_oat(r, figs / f"oat_tracking_{r['controller']}.png", "tracking")
        plot_pairs(r, figs / f"pairs_{r['controller']}.png")
    plot_sobol(results, figs / "sobol.png")
    md = markdown(results)
    (Path(out_dir) / "ATLAS.md").write_text(md)
    return md
