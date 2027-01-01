"""Step 8a-8b: read a pin and a board from STEP files, find the hole that fits, and write meshes for Drake.

  ./run.sh python src/cad_in.py PIN.step BOARD.step OUTDIR      (lengths in mm unless the name says otherwise)
"""
import json, math, sys
from pathlib import Path
import cadquery as cq, numpy as np
from OCP.BRepAdaptor import BRepAdaptor_Surface

def round_faces(shape):
    """Every cylinder and cone: radius, axis, and whether the material is outside it (a hole)."""
    out = []
    for f in shape.Faces():
        t = f.geomType()
        if t not in ("CYLINDER", "CONE"): continue
        s = BRepAdaptor_Surface(f.wrapped); c = s.Cylinder() if t == "CYLINDER" else s.Cone(); a = c.Axis(); p, d = a.Location(), a.Direction()
        out.append(dict(kind=t, r=c.Radius() if t == "CYLINDER" else None, p=np.array([p.X(), p.Y(), p.Z()]), d=np.array([d.X(), d.Y(), d.Z()]),
                        hole="REVERSED" in f.wrapped.Orientation().name, face=f))
    return out

def to_z(shape, origin, axis):
    """Move the shape so that `origin` is at 0 and `axis` points up."""
    s = shape.translate(cq.Vector(*(-origin))); axis = axis / np.linalg.norm(axis); c = np.cross(axis, [0, 0, 1]); n = np.linalg.norm(c)
    if n > 1e-9: return s.rotate(cq.Vector(0, 0, 0), cq.Vector(*c), math.degrees(math.atan2(n, axis[2])))
    return s if axis[2] > 0 else s.rotate(cq.Vector(0, 0, 0), cq.Vector(1, 0, 0), 180)

def mesh(shape, angle):
    """Triangles. CadQuery repeats the points where two faces meet, so merge them here."""
    v, t = shape.copy().tessellate(1e-3, angle); v = np.array([[p.x, p.y, p.z] for p in v])
    _, first, same = np.unique(np.round(v, 6), axis=0, return_index=True, return_inverse=True)
    t = same.reshape(-1)[np.array(t)]; t = t[(t[:, 0] != t[:, 1]) & (t[:, 1] != t[:, 2]) & (t[:, 0] != t[:, 2])]; v = v[first]
    e = np.sort(np.vstack([t[:, [0, 1]], t[:, [1, 2]], t[:, [2, 0]]]), axis=1); closed = bool((np.unique(e, axis=0, return_counts=True)[1] == 2).all())
    return v, t, closed, float(np.einsum("ij,ij->i", v[t[:, 0]], np.cross(v[t[:, 1]], v[t[:, 2]])).sum() / 6)

def free_radius(v, t, r):
    """Smallest distance from the axis to the hole's flat mesh edges: what is really left of the hole."""
    e = np.vstack([t[:, [0, 1]], t[:, [1, 2]], t[:, [2, 0]]]); a, b = v[e[:, 0], :2], v[e[:, 1], :2]
    on = (abs(np.linalg.norm(a, axis=1) - r) < 1e-3) & (abs(np.linalg.norm(b, axis=1) - r) < 1e-3)
    return float(np.linalg.norm((a[on] + b[on]) / 2, axis=1).min())

def read(pin_file, board_file, out, angle=0.04, side=1):
    out = Path(out); out.mkdir(parents=True, exist_ok=True)
    pin, board = (cq.importers.importStep(str(f)).val() for f in (pin_file, board_file))       # CadQuery converts to mm
    body = max((f for f in round_faces(pin) if f["kind"] == "CYLINDER" and not f["hole"]), key=lambda f: f["face"].Area())
    r = body["r"]; pin = to_z(pin, body["p"], body["d"]); bb = pin.BoundingBox(); pin = pin.translate(cq.Vector(0, 0, -bb.zmin)); L = bb.zlen   # tip at 0
    tip = min((f for f in pin.Faces() if f.geomType() == "PLANE"), key=lambda f: f.Center().z); rt = math.sqrt(tip.Area() / math.pi)
    straight = min(f.BoundingBox().zmin for f in pin.Faces() if f.geomType() == "CYLINDER")                                                    # chamfer height
    holes = {}
    for f in round_faces(board):
        if f["kind"] == "CYLINDER" and f["hole"]:
            q = f["p"] - f["d"] * (f["p"] @ f["d"]); holes.setdefault((round(f["r"], 4), *np.round(q, 2), *np.round(abs(f["d"]), 3)), []).append(f)
    full = [h for h in holes.values() if abs(sum(f["face"].Area() for f in h) / (2 * math.pi * h[0]["r"] * max(np.ptp([np.array(v.toTuple()) @ f["d"] for v in f["face"].Vertices()]) for f in h)) - 1) < .02]
    fits = sorted((h for h in full if r < h[0]["r"] < r + 1), key=lambda h: h[0]["r"])
    if not fits: raise SystemExit(f"No round hole on the board fits a {2*r:.3f} mm pin")
    h = fits[0][0]; axis = h["d"] * side; top = max(np.array(v.toTuple()) @ axis for f in fits[0] for v in f["face"].Vertices()); q = h["p"] - axis * (h["p"] @ axis)
    depth = np.ptp([np.array(v.toTuple()) @ axis for f in fits[0] for v in f["face"].Vertices()])
    piece = to_z(board, q + axis * top, axis); w = 5 * r; piece = piece.intersect(cq.Workplane("XY").box(w, w, 4 * depth).val())               # only the area near the hole
    info = dict(pin_file=Path(pin_file).name, board_file=Path(board_file).name, pin_d=2*r, length=L, tip_d=2*rt, chamfer_h=straight, chamfer_deg=math.degrees(math.atan2(r - rt, straight)),
                hole_d=2*h["r"], depth=float(depth), gap=h["r"] - r, holes_on_board=len(full), holes_that_fit=len(fits), pin_volume=pin.Volume())
    for name, s in (("pin", pin), ("board", piece)):
        use = angle
        while True:
            v, t, closed, vol = mesh(s, use); m = v / 1000; n = np.linalg.norm(np.cross(m[t[:, 1]] - m[t[:, 0]], m[t[:, 2]] - m[t[:, 0]]), axis=1).min()
            if n > 2e-10 or use > 0.2: break                       # Drake stops with an error below 1e-10 ("magnitude is too small")
            use *= 1.15
        info[name + "_mesh"] = dict(triangles=len(t), closed=closed, volume_error=vol / s.Volume() - 1, angle=round(use, 4), smallest=float(n))
        if name == "board": info["gap_in_mesh"] = free_radius(v, t, h["r"]) - r
        (out / f"{name}.obj").write_text("".join("v %.9f %.9f %.9f\n" % tuple(p / 1000) for p in v) + "".join("f %d %d %d\n" % tuple(i + 1) for i in t))   # metres
    json.dump(info, open(out / "parts.json", "w"), indent=1); return info

if __name__ == "__main__":
    for k, v in read(*sys.argv[1:4], **({"angle": float(sys.argv[4])} if len(sys.argv) > 4 else {})).items(): print(f"{k:16}", v)
