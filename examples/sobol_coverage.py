"""Do the index intervals in the atlas mean what they say? Known-answer simulation on the Ishigami
function at the atlas sample size (N = 256). Run: python examples/sobol_coverage.py  (about a minute)
1. Saltelli first-order and total-order estimators: how often the 95% interval contains the truth.
2. Binned first-order estimator with 14 extra inputs that do nothing: what index they are given."""
import numpy as np

from humanoid_zoo import atlas
from humanoid_zoo.sensitivity import saltelli_design, sobol_indices

A, B = 7.0, 0.1


def ishigami(u):
    x = 2 * np.pi * u - np.pi
    return np.sin(x[..., 0]) + A * np.sin(x[..., 1]) ** 2 + B * x[..., 2] ** 4 * np.sin(x[..., 0])


v1, v2, v13 = 0.5 * (1 + B * np.pi**4 / 5) ** 2, A * A / 8, B * B * np.pi**8 * (1 / 18 - 1 / 50)
s1, st = np.array([v1, v2, 0]) / (v1 + v2 + v13), np.array([v1 + v13, v2, v13]) / (v1 + v2 + v13)

trials, hit1, hitt, est = 2000, np.zeros(3), np.zeros(3), []
for t in range(trials):
    a, b, ab = saltelli_design(256, 3, seed=1000 + t)
    r = sobol_indices(ishigami(a), ishigami(b), ishigami(ab), n_boot=300, seed=t)
    hit1 += [lo <= x <= hi for (lo, hi), x in zip(r["S1_ci"], s1)]
    hitt += [lo <= x <= hi for (lo, hi), x in zip(r["ST_ci"], st)]
    est.append(r["S1"])
print(f"Saltelli, N = 256, {trials} designs: coverage of the 95% interval, S1 {(hit1 / trials).round(3)}, ST {(hitt / trials).round(3)}; "
      f"standard deviation of S1 {np.std(est, axis=0).round(3)}")

k, trials, null, above = 17, 300, [], 0
a, b, ab = saltelli_design(256, k)  # main_effects rebuilds this design, so vary the function: a shifted copy is still uniform
for t in range(trials):
    shift = np.random.default_rng(t).uniform(size=k)
    f = lambda u: ishigami((u + shift) % 1)
    m, ci = atlas.main_effects({"axes": list(range(k)), "n": 256, "upright": {"fA": f(a), "fB": f(b), "fAB": f(ab)}}, n_boot=200)
    null += m[3:].tolist()
    above += int((ci[3:, 0] > 0).sum())
print(f"Binned S1, {trials} functions, inputs with no effect: mean index {np.mean(null):.4f}, sd {np.std(null):.4f}, "
      f"interval entirely above zero {above / (trials * (k - 3)):.1%} of the time")
