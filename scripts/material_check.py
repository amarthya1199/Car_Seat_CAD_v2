"""
Foam material inputs for Ansys and the expected result of the 50 mm cube compression check.

The published hyperfoam constants are in the Abaqus / Storakers form
    W = sum 2*mu_i/alpha_i^2 * [l1^a + l2^a + l3^a - 3 + (1/beta_i)(J^(-a*beta_i) - 1)]
Ansys TB,HYPER,,,,FOAM uses
    W = sum mu_i/alpha_i * [ ... same bracket ... ]
so mu_i(Ansys) = 2*mu_i(published)/alpha_i;  alpha_i and beta_i are unchanged.
TBDATA order for NPTS = 2: mu1, alpha1, mu2, alpha2, beta1, beta2.

python material_check.py   -> prints the Ansys constants and the cube nominal-stress table
"""
from scipy.optimize import brentq

MATERIALS = {
    # SAF 6060 PU foam, 60 kg/m3 - Schrodt, Benderoth & Kuhhorn (2005), mid-point fit, N = 2
    "M1_SAF6060_60kgm3": dict(mu=[0.481e-2, 0.36e-2], alpha=[19.8, 19.8], beta=[0.145e-1, 0.65e-2],
                              source="Schrodt et al. 2005, Tech. Mech. 25(3-4):162-173 (verified)"),
    # Seat-supplier TDI/polyether PU foam, 65 kg/m3, 150 N hardness - Deng et al. (2025), Materials 18(15):3526.
    # The paper gives no hyperfoam coefficients, so these were fitted here (fit_foam.py) to the mid-point
    # of the loading/unloading curves digitised from its Fig. 2 (data/deng2025_fig2_digitised.csv);
    # beta fixed at 0.01 (nu ~ 0.01, no lateral data). RMS error 1.6 %, Hessian positive definite.
    "M2_Deng2025_65kgm3": dict(mu=[29.446e-3, 3.1876e-5], alpha=[12.895, -3.8323], beta=[0.01, 0.01],
                               source="fitted to Deng et al. 2025 Fig. 2 mid-point curve (this work)"),
}


def ansys_constants(m):
    return [2 * mu / a for mu, a in zip(m["mu"], m["alpha"])]


def initial_moduli(m):
    mu0 = sum(m["mu"])                                   # published (Abaqus) form
    k0 = sum(2 * mu * (1.0 / 3.0 + b) for mu, b in zip(m["mu"], m["beta"]))
    e0 = 9 * k0 * mu0 / (3 * k0 + mu0)
    return mu0, k0, e0


def _dW(m, l1, l2):
    """Partial derivatives of W (published form) for stretches (l1, l2, l2)."""
    J = l1 * l2 * l2
    d1 = d2 = 0.0
    for mu, a, b in zip(m["mu"], m["alpha"], m["beta"]):
        jj = J ** (-a * b)
        d1 += 2 * mu / a / l1 * (l1 ** a - jj)
        d2 += 4 * mu / a / l2 * (l2 ** a - jj)
    return d1, d2


def uniaxial_nominal_stress(m, strain):
    """Nominal (engineering) compressive stress in MPa for a free-sided uniaxial compression."""
    l1 = 1.0 - strain
    f = lambda l2: _dW(m, l1, l2)[1]
    try:
        l2 = brentq(f, 0.5, 2.0)
    except ValueError:
        l2 = 1.0
    return -_dW(m, l1, l2)[0], l2


if __name__ == "__main__":
    strains = [0.05, 0.10, 0.20, 0.30, 0.40, 0.50, 0.60, 0.70]
    for name, m in MATERIALS.items():
        mu0, k0, e0 = initial_moduli(m)
        a = ansys_constants(m)
        print(f"\n{name}   ({m['source']})")
        print(f"  initial shear modulus {mu0 * 1e3:.2f} kPa, bulk {k0 * 1e3:.2f} kPa, Young's {e0 * 1e3:.1f} kPa")
        print(f"  Ansys TBDATA: mu1={a[0]:.5e} MPa, alpha1={m['alpha'][0]}, mu2={a[1]:.5e} MPa, "
              f"alpha2={m['alpha'][1]}, beta1={m['beta'][0]}, beta2={m['beta'][1]}")
        print("  cube check (50 x 50 mm face = 2500 mm^2):")
        for e in strains:
            s, l2 = uniaxial_nominal_stress(m, e)
            print(f"    {e * 100:4.0f}% compression: nominal stress {s * 1e3:8.3f} kPa, "
                  f"platen force {s * 2500:8.2f} N, lateral stretch {l2:.4f}")
