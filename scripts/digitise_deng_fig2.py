"""Digitise Deng et al. (2025) Materials 18:3526, Fig. 2 (quasi-static stress-strain, loading + unloading)
from the PDF page rendered at 600 dpi. Axis frame located from the plot border lines."""
import cv2, numpy as np, sys, json
im = cv2.imread(sys.argv[1])
X0, X1, Y0, Y1 = 1631.5, 3801.5, 4314.5, 3069.5       # frame: strain 0..0.8, stress 0..0.04 MPa
sx = lambda x: (x - X0) / (X1 - X0) * 0.8
sy = lambda y: (Y0 - y) / (Y0 - Y1) * 0.04
b, g, r = [im[:, :, i].astype(int) for i in range(3)]
red = (r > 150) & (g < 140) & (b < 140)
red[:, :int(X0) + 4] = False; red[:, int(X1) - 3:] = False
red[:int(Y1) + 3, :] = False; red[int(Y0) - 3:, :] = False
load, unload = [], []
for x in range(int(X0) + 4, int(X1) - 3):
    ys = np.nonzero(red[:, x])[0]
    if len(ys) == 0:
        continue
    # split into clusters separated by gaps > 4 px
    cl = np.split(ys, np.nonzero(np.diff(ys) > 4)[0] + 1)
    cents = sorted(float(c.mean()) for c in cl)
    if len(cents) >= 2:
        load.append((sx(x), sy(cents[0])))       # upper curve on screen = higher stress = loading
        unload.append((sx(x), sy(cents[-1])))
    else:
        load.append((sx(x), sy(cents[0]))); unload.append((sx(x), sy(cents[0])))
json.dump({"loading": load, "unloading": unload}, open(sys.argv[2], "w"))
print(len(load), "columns; max strain", round(load[-1][0], 4), "peak stress", round(max(p[1] for p in load), 5))
for e in (0.1, 0.25, 0.4, 0.5, 0.6, 0.65, 0.7):
    i = min(range(len(load)), key=lambda k: abs(load[k][0] - e))
    print(f"  strain {e:.2f}: loading {load[i][1]*1e3:6.2f} kPa  unloading {unload[i][1]*1e3:6.2f} kPa")
