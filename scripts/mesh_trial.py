"""Trial quadratic-tet meshes (like Ansys SOLID187) to check the Ansys Student 128K limit.

python mesh_trial.py MODEL.step  foam_size  spring_size  [tissue_size]
Each body is meshed separately (non-shared nodes, as with contact pairs in Ansys).
Rigid bodies (names containing 'rigid') and the steel pan are skipped: in the recommended
setup they are rigid or replaced by a fixed support, so they add almost no nodes.
"""
import sys
import cadquery as cq
import gmsh


def count(step, foam_size, spring_size, tissue_size=10.0):
    a = cq.Assembly.importStep(step)
    total_n = total_e = 0
    rows = []
    for name, shape in [(c.name, c.obj) for c in a.children]:
        if "rigid" in name or "steel" in name:
            continue
        size = spring_size if "spring" in name else (tissue_size if "tissue" in name else foam_size)
        gmsh.initialize()
        gmsh.option.setNumber("General.Terminal", 0)
        tmp = f"/tmp/_{name}.brep"
        shape.val().exportBrep(tmp) if isinstance(shape, cq.Workplane) else shape.exportBrep(tmp)
        gmsh.model.occ.importShapes(tmp)
        gmsh.model.occ.synchronize()
        gmsh.option.setNumber("Mesh.MeshSizeMax", size)
        gmsh.option.setNumber("Mesh.MeshSizeMin", size * 0.6 if "spring" in name else min(2.0, size * 0.3))
        gmsh.option.setNumber("Mesh.MeshSizeFromCurvature", 0 if "spring" in name else 12)
        gmsh.option.setNumber("Mesh.Algorithm", 6)
        gmsh.option.setNumber("Mesh.ElementOrder", 2)
        gmsh.option.setNumber("Mesh.Algorithm3D", 1)
        gmsh.model.mesh.generate(3)
        nodes = len(gmsh.model.mesh.getNodes()[0])
        et, tags, _ = gmsh.model.mesh.getElements(3)
        elems = sum(len(t) for t in tags)
        gmsh.finalize()
        rows.append((name, size, nodes, elems))
        total_n += nodes
        total_e += elems
    return rows, total_n, total_e


if __name__ == "__main__":
    rows, n, e = count(sys.argv[1], float(sys.argv[2]), float(sys.argv[3]),
                       float(sys.argv[4]) if len(sys.argv) > 4 else 10.0)
    for r in rows:
        print(f"  {r[0]:40s} h={r[1]:4.1f} nodes={r[2]:7d} elements={r[3]:7d}")
    print(f"  TOTAL nodes={n} elements={e}  -> {'OK' if max(n, e) <= 128000 else 'OVER'} (limit 128000)")
