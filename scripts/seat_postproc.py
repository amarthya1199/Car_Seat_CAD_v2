"""
Post-processing of Ansys harmonic results for seat vibration comfort.

Input: a CSV exported from Ansys (Frequency Response result -> Tabular Data -> export),
with columns: frequency [Hz], amplitude, and optionally phase [deg].
  * absolute response (base excitation with absolute results): amplitude = seat acceleration
  * relative response (acceleration load / relative results): use --relative; the script
    converts to absolute as a_abs = a_base + a_rel (complex, needs the phase column)

Outputs: transmissibility T(f), resonance frequency, peak T, ISO 2631-1 Wk-weighted
SEAT value for a flat (white) input spectrum or a user-supplied floor PSD, and a plot.

python seat_postproc.py results.csv --base 1.0 [--relative] [--psd floor_psd.csv] [--out name]

ISO 2631-1 Wk weighting: band limiting 0.4 / 100 Hz (2nd-order Butterworth),
a-v transition f3 = f4 = 12.5 Hz, Q4 = 0.63; upward step f5 = 2.37 Hz, Q5 = 0.91,
f6 = 3.35 Hz, Q6 = 0.91.
"""
import argparse
import csv
import math
import numpy as np


def wk(f):
    """ISO 2631-1 Wk frequency weighting (magnitude) at frequency f [Hz]."""
    s = 2j * np.pi * np.asarray(f, dtype=float)
    w1, w2, w3, w4, w5, w6 = (2 * np.pi * x for x in (0.4, 100.0, 12.5, 12.5, 2.37, 3.35))
    q1 = q2 = 1 / math.sqrt(2)
    q4, q5, q6 = 0.63, 0.91, 0.91
    hh = s ** 2 / (s ** 2 + w1 * s / q1 + w1 ** 2)
    hl = w2 ** 2 / (s ** 2 + w2 * s / q2 + w2 ** 2)
    ht = (1 + s / w3) / (1 + s / (q4 * w4) + (s / w4) ** 2)
    hs = (1 + s / (q5 * w5) + (s / w5) ** 2) / (1 + s / (q6 * w6) + (s / w6) ** 2) * (w5 / w6) ** 2
    return np.abs(hh * hl * ht * hs)


def read_csv(path):
    rows = []
    with open(path, newline="") as fh:
        for r in csv.reader(fh, delimiter="," if path.endswith(".csv") else "\t"):
            try:
                rows.append([float(x) for x in r if x.strip() != ""])
            except ValueError:
                continue                               # header lines
    a = np.array([r for r in rows if len(r) >= 2])
    return a


def transmissibility(data, base, relative=False):
    f = data[:, 1] if data.shape[1] > 3 else data[:, 0]
    if data.shape[1] > 3:                              # Ansys sometimes exports an index column
        amp, ph = data[:, 2], data[:, 3]
    else:
        amp = data[:, 1]
        ph = data[:, 2] if data.shape[1] > 2 else np.zeros_like(amp)
    resp = amp * np.exp(1j * np.radians(ph))
    if relative:
        resp = base + resp
    return f, np.abs(resp) / base


def seat_value(f, T, psd_f=None, psd=None):
    """SEAT % = 100 * sqrt( int G(f) T^2 Wk^2 df / int G(f) Wk^2 df )."""
    G = np.ones_like(f) if psd is None else np.interp(f, psd_f, psd)
    W2 = wk(f) ** 2
    num = np.trapezoid(G * T ** 2 * W2, f)
    den = np.trapezoid(G * W2, f)
    return 100.0 * math.sqrt(num / den)


def self_test():
    """Wk check values from ISO 2631-1 (1/3-octave table): 1 Hz -6.33 dB, 4 Hz -0.29 dB,
    8 Hz +0.31 dB, 16 Hz -2.28 dB."""
    ref = {1.0: -6.33, 4.0: -0.29, 8.0: 0.31, 16.0: -2.28}
    ok = True
    for fr, db in ref.items():
        got = 20 * math.log10(float(wk(fr)))
        ok &= abs(got - db) < 0.1
        print(f"  Wk({fr:4.1f} Hz) = {got:6.2f} dB (ISO {db:6.2f})")
    # rigid seat: T = 1 everywhere -> SEAT must be 100 %
    f = np.linspace(0.5, 80, 2000)
    s = seat_value(f, np.ones_like(f))
    ok &= abs(s - 100) < 1e-6
    print(f"  SEAT of a rigid seat = {s:.3f} % (expected 100)")
    return ok


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv", nargs="?")
    ap.add_argument("--base", type=float, default=1.0, help="base acceleration amplitude used in Ansys")
    ap.add_argument("--relative", action="store_true", help="results are relative to the base")
    ap.add_argument("--psd", help="optional floor PSD CSV: frequency, PSD")
    ap.add_argument("--out", default="seat_result")
    ap.add_argument("--test", action="store_true")
    a = ap.parse_args()
    if a.test or not a.csv:
        print("self-test:", "PASS" if self_test() else "FAIL")
        return
    data = read_csv(a.csv)
    f, T = transmissibility(data, a.base, a.relative)
    psd_f = psd = None
    if a.psd:
        p = read_csv(a.psd)
        psd_f, psd = p[:, 0], p[:, 1]
    i = int(np.argmax(T))
    seat = seat_value(f, T, psd_f, psd)
    print(f"resonance {f[i]:.2f} Hz, peak transmissibility {T[i]:.3f}, SEAT {seat:.1f} %"
          f" ({'floor PSD' if a.psd else 'flat input'}, {f.min():.1f}-{f.max():.1f} Hz)")
    with open(a.out + ".csv", "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["frequency_Hz", "transmissibility", "Wk"])
        for fi, ti in zip(f, T):
            w.writerow([f"{fi:.4f}", f"{ti:.5f}", f"{float(wk(fi)):.5f}"])
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(figsize=(7, 4))
        ax.plot(f, T, lw=2, label="seat transmissibility")
        ax.plot(f, wk(f), "--", lw=1, label="ISO 2631-1 Wk")
        ax.axhline(1, color="0.6", lw=0.8)
        ax.set_xlabel("Frequency (Hz)")
        ax.set_ylabel("Transmissibility / weighting")
        ax.set_title(f"Resonance {f[i]:.2f} Hz, peak {T[i]:.2f}, SEAT {seat:.0f} %")
        ax.legend()
        fig.tight_layout()
        fig.savefig(a.out + ".png", dpi=130)
    except ImportError:
        pass


if __name__ == "__main__":
    main()
