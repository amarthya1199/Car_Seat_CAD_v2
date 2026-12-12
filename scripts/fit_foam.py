"""Fit a two-term Ogden hyperfoam (Abaqus/Storakers form) to a digitised uniaxial compression curve,
check stability, and report the densification onset.

python fit_foam.py ../data/deng2025_fig2_digitised.csv

- Fits the mid-point of the loading/unloading curves (the same convention as the Schrodt et al. 2005
  'mid-point' fit used for foam M1), strain 0.02-0.72, relative least squares.
- beta is fixed at 0.01 (Poisson's ratio ~0.01): uniaxial data alone cannot identify beta.
- Stability: Hessian of W in principal-stretch space checked positive definite on 0.15-2.0 stretches.
- Densification onset: strain at maximum energy-absorption efficiency, eta = (integral of s de) / s
  (Li, Magkiriadis & Harrigan 2006, J. Cellular Plastics 42:371-392).
"""
import csv, sys, itertools
import numpy as np
from scipy.optimize import least_squares
import material_check as mc

BETA = 0.01


def load(path):
    rows = [r for r in csv.reader(open(path)) if r and not r[0].startswith("#") and r[0] != "strain"]
    a = np.array([[float(x) for x in r] for r in rows])
    return a[:, 0], a[:, 3] * 1e-3            # strain, mid-point nominal stress (MPa)


def fit(e_data, s_data, n_terms=2):
    e = np.linspace(0.02, 0.72, 36)
    s = np.interp(e, e_data, s_data)
    mk = lambda p: dict(mu=[p[2 * i] * 1e-3 for i in range(n_terms)],
                        alpha=[p[2 * i + 1] for i in range(n_terms)], beta=[BETA] * n_terms)
    res = lambda p: (np.array([mc.uniaxial_nominal_stress(mk(p), x)[0] for x in e]) - s) / (s + 1e-3)
    best = None
    for start in itertools.product((2.0, 8.0, 30.0), (-4.0, 2.0, 12.0, 25.0)):
        x0 = list(start) + [0.03, -4.0][: 2 * (n_terms - 1)]
        try:
            r = least_squares(res, x0, bounds=([-200, -40] * n_terms, [200, 60] * n_terms), max_nfev=500)
        except Exception:
            continue
        if best is None or r.cost < best.cost:
            best = r
    m = mk(best.x)
    rr = res(best.x)
    return m, float(np.sqrt(np.mean(rr ** 2))), float(np.max(np.abs(rr)))


def stable(m, n=24):
    def W(l):
        J = l[0] * l[1] * l[2]
        return sum(2 * mu / a ** 2 * (l[0] ** a + l[1] ** a + l[2] ** a - 3 + (J ** (-a * b) - 1) / b)
                   for mu, a, b in zip(m["mu"], m["alpha"], m["beta"]))
    h = 1e-4
    for l in itertools.product(np.linspace(0.15, 2.0, n), repeat=3):
        l = np.array(l)
        H = np.array([[(W(l + h * (np.eye(3)[i] + np.eye(3)[j])) - W(l + h * (np.eye(3)[i] - np.eye(3)[j]))
                        - W(l - h * (np.eye(3)[i] - np.eye(3)[j])) + W(l - h * (np.eye(3)[i] + np.eye(3)[j])))
                       / (4 * h * h) for j in range(3)] for i in range(3)])
        if np.linalg.eigvalsh(H).min() <= 0:
            return False
    return True


def densification_onset(e, s):
    W = np.concatenate([[0.0], np.cumsum(0.5 * (s[1:] + s[:-1]) * np.diff(e))])
    return float(e[np.argmax(W / s)])


if __name__ == "__main__":
    e, s = load(sys.argv[1])
    m, rms, mx = fit(e, s)
    print("published (Abaqus) form: mu [MPa] =", [f"{v:.5g}" for v in m["mu"]], " alpha =",
          [f"{v:.5g}" for v in m["alpha"]], " beta =", m["beta"])
    print("Ansys TBDATA mu [MPa] =", [f"{v:.5e}" for v in mc.ansys_constants(m)])
    print(f"relative error: RMS {100 * rms:.1f} %, max {100 * mx:.1f} %;  stable: {stable(m, 12)}")
    print(f"densification onset: data {densification_onset(e, s):.3f}")
