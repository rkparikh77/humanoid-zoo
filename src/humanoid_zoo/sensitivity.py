"""Variance-based global sensitivity (Saltelli design) and 50% crossings, in numpy.
Derivations and the estimators' sources are in docs/DERIVATIONS.md."""
from __future__ import annotations

import numpy as np


def saltelli_design(n: int, k: int, seed: int = 0) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Two independent Latin-hypercube samples A, B of the unit cube, (n, k) each, and the
    k radial matrices AB[i] = A with column i taken from B. Cost: n (k + 2) evaluations."""
    rng = np.random.default_rng(seed)
    lhs = lambda: (rng.permuted(np.tile(np.arange(n), (k, 1)), axis=1).T + rng.uniform(size=(n, k))) / n
    a, b = lhs(), lhs()
    ab = np.repeat(a[None], k, axis=0)
    for i in range(k):
        ab[i, :, i] = b[:, i]
    return a, b, ab


def sobol_indices(fa, fb, fab, n_boot: int = 2000, seed: int = 0) -> dict:
    """First-order (Saltelli et al. 2010) and total-order (Jansen 1999) indices from f(A), f(B) (n,)
    and f(AB) (k, n), each with a 95% percentile interval from resampling the n base rows."""
    fa, fb, fab = (np.asarray(x, float) for x in (fa, fb, fab))

    def est(rows):
        a, b, ab = fa[rows], fb[rows], fab[:, rows]
        var = np.var(np.concatenate([a, b]))
        if var == 0:
            return np.full((2, len(fab)), np.nan)
        return np.array([(b * (ab - a)).mean(axis=1) / var, ((a - ab) ** 2).mean(axis=1) / (2 * var)])

    n = len(fa)
    point = est(np.arange(n))
    boots = np.array([est(r) for r in np.random.default_rng(seed).integers(0, n, (n_boot, n))])
    lo, hi = np.nanpercentile(boots, [2.5, 97.5], axis=0)
    return {"S1": point[0].tolist(), "S1_ci": np.stack([lo[0], hi[0]], 1).tolist(),
            "ST": point[1].tolist(), "ST_ci": np.stack([lo[1], hi[1]], 1).tolist()}


def bin_ids(x, bins: int = 8) -> np.ndarray:
    """Equal-count bin number (0 .. bins-1) of each value of x."""
    x = np.asarray(x, float)
    rank = np.empty(len(x), int)
    rank[np.argsort(x, kind="stable")] = np.arange(len(x))
    return rank * bins // len(x)


def binned_first_order(ids, y, bins: int = 8) -> float:
    """First-order index of one input from any sample of it and of y: the variance of the mean of y across
    bins of the input (ids = bin_ids(x, bins)), over the variance of y, less the part that bin means of pure
    noise would show (the one-way ANOVA correction)."""
    y = np.asarray(y, float)
    var = y.var()
    if var == 0:
        return float("nan")
    count = np.maximum(np.bincount(ids, minlength=bins), 1)
    mean = np.bincount(ids, weights=y, minlength=bins) / count
    between = (count * (mean - y.mean()) ** 2).sum() / len(y)
    within = (var - between) * len(y) / (len(y) - bins)
    return float((between - within * (bins - 1) / len(y)) / var)


def crossing(values, rates, nominal: float, direction: int, level: float = 0.5) -> float:
    """Moving away from `nominal` in `direction` (+1 or -1) along the tested values, the point where the
    rate first drops below `level`, linearly interpolated. +-inf if it never does."""
    side = sorted((v, r) for v, r in zip(values, rates) if (v - nominal) * direction >= 0)[::direction]
    for (va, ra), (vb, rb) in zip(side, side[1:]):
        if rb < level:
            return float(va + (vb - va) * (ra - level) / (ra - rb)) if ra >= level else float(va)
    return direction * float("inf")


def crossing_interval(values, outcomes, nominal: float, direction: int, n_boot: int = 2000, seed: int = 0) -> tuple[float, float]:
    """95% interval for `crossing`, from resampling whole seeds. outcomes[value][seed], 1 = stayed up."""
    o = np.asarray(outcomes, float)
    idx = np.random.default_rng(seed).integers(0, o.shape[1], (n_boot, o.shape[1]))
    xs = [crossing(values, o[:, r].mean(axis=1), nominal, direction) for r in idx]
    return (float(np.percentile(xs, 2.5, method="lower")), float(np.percentile(xs, 97.5, method="higher")))
