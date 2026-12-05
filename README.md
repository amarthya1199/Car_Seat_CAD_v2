# car-seat-cushion-fea

A parametric CAD model of a front passenger-car seat, with ready-to-use STEP and IGES geometry for finite element analysis.

The seat follows an SAE H-point layout, and its dimensions come from published automotive seat-design guidance. It comes in four cushion configurations: full-foam cushions 75, 85 and 100 mm thick, and a 100 mm composite cushion with six embedded rubber springs.

![Seat preview](Car_Seat_CAD_preview.png)

## What's in this repository

```
car-seat-cushion-fea/
├── scripts/
│   ├── car_seat.py        # seat geometry: foams, frame, tracks, head restraint (parametric)
│   ├── build_seat.py      # rubber spring geometry (detailed and FE-simplified)
│   ├── build_all.py       # builds every part and exports STEP + IGES
│   ├── fe_models.py       # half-symmetry cushion FE models + material check cube
│   ├── mesh_trial.py      # trial quadratic-tet mesh counts (gmsh)
│   ├── material_check.py  # foam constants in Ansys form + cube reference values
│   └── seat_postproc.py   # transmissibility, ISO 2631-1 Wk weighting, SEAT value
├── fe_ready/              # simplified set for meshing (no trim seams or lever)
│   ├── step/              # 4 assemblies + parts/
│   └── iges/              # same, in IGES
├── fe_models/             # half-symmetry cushion models sized for a 128K-node limit
├── design/                # full-detail set (trim-seam grooves, recliner lever)
│   ├── step/
│   └── iges/
└── Car_Seat_CAD_preview.png
```

### Assemblies (in both `fe_ready/` and `design/`)

| File | Cushion |
|---|---|
| `seat_fullfoam_75mm` | 75 mm foam cushion |
| `seat_fullfoam_85mm` | 85 mm foam cushion |
| `seat_fullfoam_100mm` | 100 mm foam cushion |
| `seat_composite_100mm` | 100 mm foam cushion with 6 rubber springs in exact-fit pockets |

Each assembly has the cushion foam, backrest foam, head restraint (with posts and guide sleeves), seat pan, side members, recliners, backrest shell and side plates, and slide tracks (floor feet, lower and upper rails, risers). The `parts/` folders hold every part as a separate file.

Cushion thickness is the foam thickness in the seating zone, measured normal to the seat pan. The bolsters and the rounded front edge are added on top.

### FE models (`fe_models/`)

Cushion-only models, cut at the seat centreline (X = 0) with the outboard half kept. Each includes the
occupant as a rigid buttock-thigh indenter (`occupant_indenter_rigid_half`) resting 0.5 mm above the
cushion's seating zone; in the analysis it carries a point mass (half of the seated mass) under gravity.

| File | Bodies | Trial mesh (quadratic tets) |
|---|---|---|
| `cushion_half_fullfoam_75mm` | foam, pan, indenter | 24K nodes at 15 mm |
| `cushion_half_fullfoam_85mm` | foam, pan, indenter | — |
| `cushion_half_fullfoam_100mm` | foam, pan, indenter | 30K nodes at 15 mm |
| `cushion_half_composite_100mm` | foam with pockets, pan, indenter, 3 springs | 110K nodes at 15 mm foam / 4 mm springs |
| `material_check_cube_50mm` | 50 mm foam cube, 2 rigid platens | — |
| `occupant_indenter_fullwidth_75/85/100mm` | rigid occupant indenter for the full seats in `fe_ready/` | — |

The composite model uses FE-simplified springs (solid end discs, sharp leg bends); leg path, width,
thickness and tabs match the detailed spring.

## Geometry notes

* **Units:** mm.
* **Axes:** X lateral (+X outboard), Y fore-aft (+Y forward), Z up. The floor is at Z = 0.
* **H-point:** (0, 0, 300).
* All parts meet face to face with no overlaps, so the parts can be tied with bonded contacts:
  * floor → tracks → seat pan → cushion
  * seat pan → recliners → backrest → head restraint
  * composite cushion: springs ↔ their pockets in the foam
* Suggested materials: polyurethane foam for the cushion, backrest and head restraint; rubber for the springs; structural steel for everything else.

## Key dimensions

| Item | Value | Guidance |
|---|---|---|
| Cushion angle | 15° | 12–18° |
| Backrest angle from vertical | 25° | 20–30° |
| H-point height above floor | 300 | 250–405 |
| Cushion width | 540 | ≥ 525 |
| Cushion length ahead of the H-point | 300 | ≤ 305 |
| Backrest height above the H-point | 550 | 410–550 |
| Backrest insert width (waist) | 400 | ≥ 384 |
| Side bolsters end | ~288 above the H-point | ≤ 288 |
| Lumbar apex / prominence | 130 above the H-point / 20 mm | 105–155 / 15–20 mm |
| Head-restraint top above the H-point | 810 | ≥ 800 (FMVSS 202a) |

All values in mm. Track spacing, sheet thicknesses, recliner size and head-restraint width are typical values rather than standardised ones.

## Regenerating the files

Requires Python 3.10+ and CadQuery.

```bash
pip install cadquery
python scripts/build_all.py .
```

This rewrites `design/` and `fe_ready/`. `python scripts/fe_models.py .` rewrites `fe_models/`. To change a dimension (cushion width, angles, bolster height, spring layout and so on), edit the parameters at the top of `scripts/car_seat.py` and run the command again.

## Analysis helpers

```bash
python scripts/material_check.py                      # foam constants in Ansys form, cube check values
python scripts/mesh_trial.py fe_models/<model>.step 15 4   # node/element estimate
python scripts/seat_postproc.py --test                # self-test of the ISO 2631-1 weighting
python scripts/seat_postproc.py results.csv --base 1000 --out run1
```

Published hyperfoam constants (2μ/α² form) must be converted for Ansys `TB,HYPER,,,,FOAM` (μ/α form):
μ(Ansys) = 2μ/α, with α and β unchanged. `material_check.py` does this.

## References

* Reed, M.P., Schneider, L.W., Ricci, L.L. (1994). *Survey of Auto Seat Design Recommendations for Improved Comfort*. UMTRI-94-6, University of Michigan Transportation Research Institute.
* SAE J826, *Devices for Use in Defining and Measuring Vehicle Seating Accommodation* (H-point machine).
* 49 CFR §571.202a, FMVSS No. 202a, *Head restraints*.
* Schrodt, M., Benderoth, G., Kühhorn, A. (2005). Hyperelastic description of polymer soft foams at finite deformations. *Technische Mechanik* 25(3–4).
* ISO 2631-1:1997, *Mechanical vibration and shock — Evaluation of human exposure to whole-body vibration — Part 1*.

## License

MIT. See [LICENSE](LICENSE).
