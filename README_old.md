# Front car seat: CAD rebuild for the cushion-comfort FE study

Units are **mm**. X = lateral (+X outboard), Y = fore-aft (+Y forward), Z = up. The floor is at Z = 0.
The layout is built around the SAE J826 **H-point**, which sits at (0, 0, 300).

## Folders

| Folder | Use |
|---|---|
| `design/` | Full detail: trim-seam grooves on the foams, recliner lever |
| `fe_ready/` | The same geometry without the seams or lever. **Use this one for meshing.** |
| `*/step/*.step` | 4 assemblies: full-foam 75 / 85 / 100 mm and composite 100 mm. Parts are named and coloured |
| `*/step/parts/` | Every part as a separate STEP file |
| `*/iges/` | The same files in IGES (BRep solids) |
| `scripts/` | `car_seat.py` (geometry), `build_all.py` (export), `build_seat.py` (spring). Change a parameter and re-run |

## Checks run on the exported files

* Every solid re-imports as valid, and STEP and IGES volumes match.
* All 8 assemblies show **zero interference**.
* Contacts are face-to-face and form one continuous load path:
  * floor feet → lower rails → upper rails → risers → cushion pan → cushion foam
  * cushion pan → side members → recliners → backrest side plates → backrest shell → backrest foam
  * backrest foam → guide sleeves → posts → head restraint
  * composite cushion only: each rubber spring ↔ its exact-fit pocket in the foam

## Dimensions vs published automotive seat guidance

| Item | This model | Guidance | Source |
|---|---|---|---|
| Cushion (thigh-line) angle | 15° | 12–18° | Automotive Digest 2022, Table 1 |
| Backrest (torso) angle from vertical | 25° | 10–30° (typical 20–25°) | Reed et al. 1994 |
| H-point height above floor/heel (H30) | 300 | 250–405 | Automotive Digest 2022 |
| H-point above depressed cushion / free cushion | 100 / 75 | ~100, with about 25 mm cushion sink | Reed et al. (UMTRI child-seat study) |
| Cushion width | 540 | ≥ 525 at the front and as clearance at the H-point | Reed et al. 1994, Table 15 |
| Cushion length ahead of the H-point (thigh line) | 300 | ≤ 305 | Reed et al. 1994 |
| Cushion length from the backrest | 408 | ≤ 440 | Reed et al. 1994 |
| Height of cushion front above floor | 288 | ≤ 346 | Reed et al. 1994 |
| Backrest height above the H-point | 550 | 410–550 | Reed et al. 1994 |
| Backrest insert width between seams | 400 | ≥ 384 at the waist | Reed et al. 1994 |
| Backrest width 318 mm above the H-point | 532 | ≥ 471 | Reed et al. 1994 |
| Side bolsters | Fade out by 295; 1 mm above the insert at 288 | None above 288 | Reed et al. 1994 |
| Lumbar apex / prominence / radius | 130 / 20 / ~300 | 105–155 / 15–20 / ~300 | Reed et al. 1994 |
| Head-restraint top above the H-point (torso line) | 810 | ≥ 800 | FMVSS 202a, 49 CFR 571.202a |

## Kept from the paper

* Cushion foam thickness of **75 / 85 / 100 mm**. This is measured in the seating zone, normal to the pan. The bolsters and the waterfall front are added on top.
* The 6 rubber springs, rebuilt from the dimensions in Fig 2.1. In the composite cushion they sit in a 2 × 3 grid at x = ±100 mm, at 40 mm behind and 72 and 184 mm ahead of the H-point. Each has at least 7 mm of foam above it.
* Material properties (Ogden hyperfoam + Prony series foams, Ogden rubber, steel) are assigned in the FE software. Materials by part:
  * foam: cushion, backrest and head restraint
  * rubber: springs
  * steel: everything else

Foam volumes: 16.7 / 18.8 / 22.0 L for the 75 / 85 / 100 mm cushions. At 60 kg/m³ the 100 mm cushion weighs 1.32 kg (the paper's cushion was 1.43 kg). The cushion is now contoured, so these numbers are new and should be reported as such.

## Assumed values (no published standard; generic choices)

* Track rails at x = ±200 with 460 mm long lower rails.
* Sheet thicknesses: pan and backrest shell 2 mm, side members and plates 3 mm.
* Recliner discs Ø76 mm.
* Head restraint 270 mm wide, on Ø14 mm posts 160 mm apart.
* Trim seams 5 × 5 mm.

## Notes for meshing (Ansys Student limit: 128K nodes/elements)

* Use `fe_ready/`.
* For cushion-only runs, suppress the head restraint, tracks and backrest, and fix the underside of the pan.
* The springs are the densest parts. Mesh them with a few elements across the 4 mm wall, or simplify the spoked end plates in SpaceClaim.

## Sources

* Reed, M.P., Schneider, L.W., Ricci, L.L. (1994). *Survey of Auto Seat Design Recommendations for Improved Comfort*. UMTRI-94-6.
* 49 CFR §571.202a, FMVSS No. 202a, *Head restraints*.
* Reed, M.P. et al., UMTRI report comparing child body dimensions with rear seat geometry (H-point location relative to the seat back and cushion).
* 汽车文摘 (Automotive Digest), 2022, doi:10.19822/j.cnki.1671-6329.20220235, Table 1 (seat layout parameters).
