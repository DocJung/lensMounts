"""Build a Mamiya 645 lens -> Nikon Z body adapter from the repo's existing mount parts.

Combines:
  - Mamiya 645/STL/mountBodyBase_body_M645.stl   (M645 body bayonet, lens side)
  - Mamiya 645/STL/mountBodyBase_flange_M645.stl (M645 bayonet flange with lip)
  - Nikon Z/STL/mountLensBase_nikonZ.stl          (Z lens bayonet, camera side)
with a conical spacer tube so that the distance between the two flange
reference planes equals FFD(M645) - FFD(Z) - INFINITY_MARGIN.

Fastening (replaces the original 6x M1.6 from the front):
  3x M3 x 10 socket head cap screws (ISO 4762) inserted from the Z side; the head bears
  on a shoulder in the adapter.
  Two flange variants, the adapter is the same for both:
  - insert (default): 3x M3 x 5 x 5 brass heat-set inserts melted into bosses under the flange
  - nut: 3x M3 hex nuts (ISO 4032, 5.5 mm AF, 2.4 mm) slid sideways into slots in the
    bosses; the nut bears on the boss floor, so tightening pulls the flange down.
  The six original M1.6 holes and front counterbores are filled.

Reference planes found in the source STLs (mm, source coordinates):
  - Nikon Z lens mount: seating face z = -4.00 (faces the camera, -z)
  - M645 flange: front face z = +3.00 (flange sits on the body part at z = 0)

Output frame: Z-camera flange plane at z = 0, M645 lens flange plane at z = REGISTER.

Usage:  python build_adapter.py   (needs: numpy, trimesh, manifold3d)
"""
from pathlib import Path

import numpy as np
import trimesh
import manifold3d as m3d

ROOT = Path(__file__).resolve().parent
REPO = ROOT.parent

FFD_M645 = 63.3   # Mamiya 645 flange focal distance
FFD_Z = 16.0      # Nikon Z flange focal distance
INFINITY_MARGIN = 0.1  # make adapter slightly short so infinity is reachable; shim if needed
REGISTER = FFD_M645 - FFD_Z - INFINITY_MARGIN

Z_SEAT = -4.00            # Nikon Z lens-mount seating face (source frame)
Z_TOP = -1.00             # Nikon Z lens-mount top face, r 24.05..34
M645_BODY_BOTTOM = -8.35  # M645 body part bottom face, r 29..38
M645_FLANGE_FRONT = 3.00  # M645 flange front face (M645 source frame)

# Original M1.6 holes (filled)
OLD_HOLE_R = 35.55
OLD_HOLE_ANGLES = (30, 90, 150, 210, 270, 330)

# M3 fastening (M645 source frame); lock lever sits at ~160..190 deg, keep clear
SCREW_R = 35.8
SCREW_ANGLES = (30, 150, 270)
SCREW_LEN = 10.0
SCREW_TIP = 1.5           # screw tip height inside flange (front face at 3.0)
CLEAR_D = 3.4             # M3 clearance hole
HOLE_TOP = 2.0            # blind hole top, leaves 1 mm skin under the flange front face
NUT_AF = 5.5 + 0.3        # nut trap across flats incl. clearance
NUT_Z0, NUT_Z1 = -3.6, -1.0  # side-loaded nut slot (2.6 for a 2.4 nut), open radially outward
INSERT_D = 4.2            # hole for M3 x 5 x 5 (OD 5) heat-set insert
INSERT_TOP = 0.0          # insert hole: boss bottom (-5.0) .. 0.0, insert sits flush with boss bottom
BOSS_D = 7.6              # boss under the flange holding the nut
BOSS_BOTTOM = -5.0        # 1.4 mm boss floor under the nut takes the clamping load
CHANNEL_R = 33.2          # outer radius of the bayonet tab channel in the flange (z 0..1.75)
BOSS_FILLET = 1.2         # concave fillet where the boss meets the flange underside
RECESS_CLEAR = 0.2        # radial / axial clearance of boss in body recess
HEAD_D = 6.5              # access channel for 5.5 mm head and 2.5 mm hex key

SEGMENTS = 256
OVERLAP = 0.2


def load_manifold(path: Path) -> m3d.Manifold:
    mesh = trimesh.load_mesh(path, process=True)
    mesh.merge_vertices()
    if not mesh.is_watertight:
        raise SystemExit(f"{path} is not watertight")
    return m3d.Manifold(m3d.Mesh(
        vert_properties=np.asarray(mesh.vertices, dtype=np.float32),
        tri_verts=np.asarray(mesh.faces, dtype=np.uint32)))


def to_trimesh(m: m3d.Manifold) -> trimesh.Trimesh:
    out = m.to_mesh()
    return trimesh.Trimesh(vertices=out.vert_properties[:, :3], faces=out.tri_verts, process=False)


def polar(r: float, deg: float) -> tuple[float, float]:
    a = np.radians(deg)
    return r * np.cos(a), r * np.sin(a)


def cyl_at(r: float, deg: float, d: float, z0: float, z1: float, segs: int = 64) -> m3d.Manifold:
    x, y = polar(r, deg)
    return m3d.Manifold.cylinder(z1 - z0, d / 2, d / 2, segs).translate((x, y, z0))


def hex_at(r: float, deg: float, af: float, z0: float, z1: float) -> m3d.Manifold:
    """Hex prism with one flat facing radially outward."""
    circ = af / np.sqrt(3)
    hexagon = m3d.Manifold.cylinder(z1 - z0, circ, circ, 6)   # corner on +x
    hexagon = hexagon.rotate((0, 0, 30 + deg))                 # flat on radial direction
    x, y = polar(r, deg)
    return hexagon.translate((x, y, z0))


def nut_slot_at(r: float, deg: float, af: float, z0: float, z1: float) -> m3d.Manifold:
    """Hex pocket plus a straight slot of the same width running radially outward."""
    slot = m3d.Manifold.cube((8.0, af, z1 - z0)).translate((0, -af / 2, 0))   # along +x from center
    slot = slot.rotate((0, 0, deg))
    x, y = polar(r, deg)
    return hex_at(r, deg, af, z0, z1) + slot.translate((x, y, z0))


def fillet_ring(r0: float, rad: float, segs: int = 24) -> m3d.Manifold:
    """Concave fillet around a vertical cylinder of radius r0 hanging below z = 0 (axis at origin)."""
    # arc centre nudged so both arc ends cut slightly into boss and flange (no tangent contact)
    cx, cz = r0 + rad - 0.03, -rad + 0.03
    arc = [(cx + rad * np.cos(t), cz + rad * np.sin(t)) for t in np.linspace(np.pi / 2, np.pi, segs)]
    profile = [(r0 - 0.05, 0.05), (r0 - 0.05, cz)] + arc[::-1] + [(cx, 0.05)]
    pts = profile[:1] + profile[1:]
    cs = m3d.CrossSection([pts])
    if cs.area() <= 0:
        cs = m3d.CrossSection([pts[::-1]])
    return m3d.Manifold.revolve(cs, 96)


def annulus(r_in: float, r_out: float, z0: float, z1: float) -> m3d.Manifold:
    return (m3d.Manifold.cylinder(z1 - z0, r_out, r_out, SEGMENTS)
            - m3d.Manifold.cylinder(z1 - z0 + 2, r_in, r_in, SEGMENTS).translate((0, 0, -1))).translate((0, 0, z0))


def union_all(parts):
    out = parts[0]
    for p in parts[1:]:
        out = out + p
    return out


def m645_parts(fastener: str = "insert") -> tuple[m3d.Manifold, m3d.Manifold]:
    """Return (body, flange) in M645 source frame, modified for M3 screws + inserts or nuts."""
    body = load_manifold(REPO / "Mamiya 645/STL/mountBodyBase_body_M645.stl")
    flange = load_manifold(REPO / "Mamiya 645/STL/mountBodyBase_flange_M645.stl")

    # fill original M1.6 holes / counterbores
    # Holes are 1.8 mm with a countersink from z 1.5 that breaks out at the outer chamfer.
    # Fill: 4.2 mm below z 1.5, 7 mm above, clipped to the flange envelope (0.5 mm outer
    # chamfer) and to r >= 33.3 so the bayonet lip openings / tab channel stay untouched.
    envelope = (m3d.Manifold.cylinder(2.5, 37.95, 37.95, SEGMENTS)
                + m3d.Manifold.cylinder(0.5, 37.95, 37.45, SEGMENTS).translate((0, 0, 2.5)))
    envelope = envelope - m3d.Manifold.cylinder(4, 33.3, 33.3, SEGMENTS).translate((0, 0, -0.5))
    fill = union_all([cyl_at(OLD_HOLE_R, a, 4.2, 0.0, 1.6) + cyl_at(OLD_HOLE_R, a, 7.0, 1.5, M645_FLANGE_FRONT)
                      for a in OLD_HOLE_ANGLES])
    keep_holes = cyl_at(34.55, 37.3, 2.6, -1, 4) + cyl_at(34.1, 169.9, 2.6, -1, 4)  # existing small holes
    # at the screw positions the bayonet lip is closed, so the countersink can be filled completely
    outer_env = (m3d.Manifold.cylinder(2.5, 37.95, 37.95, SEGMENTS)
                 + m3d.Manifold.cylinder(0.5, 37.95, 37.45, SEGMENTS).translate((0, 0, 2.5)))
    fill_full = union_all([cyl_at(OLD_HOLE_R, a, 7.0, 1.75, M645_FLANGE_FRONT) for a in SCREW_ANGLES])
    flange = flange + ((fill ^ envelope) - keep_holes) + ((fill_full ^ outer_env) - keep_holes)
    body = body + union_all([cyl_at(OLD_HOLE_R, a, 4.0, -5.3, 0.0) for a in OLD_HOLE_ANGLES])

    # Bosses under the flange holding the insert / nut. The flange is printed front face down,
    # so the bosses grow upwards from the flange underside. Where they stick out past the
    # flange - outside (r > 38) and inside over the bayonet tab channel (r < 33.2) - they get a
    # 45 deg chamfer starting at the flange edge, so nothing overhangs. Where there is flange
    # material underneath, a concave fillet blends boss and flange.
    bosses = union_all([cyl_at(SCREW_R, a, BOSS_D, BOSS_BOTTOM, 0.05) for a in SCREW_ANGLES])
    h = 0.05 - BOSS_BOTTOM
    chamfer_cone = m3d.Manifold.cylinder(h, 37.85 + h, 37.85, SEGMENTS).translate((0, 0, BOSS_BOTTOM))
    fillets = union_all([fillet_ring(BOSS_D / 2, BOSS_FILLET).translate((*polar(SCREW_R, a), 0))
                         for a in SCREW_ANGLES])
    fillets = fillets ^ annulus(1.0, 37.9, -BOSS_FILLET - 0.1, 0.03)
    hi = 0.1 - BOSS_BOTTOM
    inner_trim = m3d.Manifold.cylinder(hi, CHANNEL_R - hi, CHANNEL_R + 0.1, SEGMENTS).translate((0, 0, BOSS_BOTTOM))
    flange = flange + (((bosses ^ chamfer_cone) + fillets) - inner_trim)
    if fastener == "insert":
        flange = flange - union_all([cyl_at(SCREW_R, a, INSERT_D, BOSS_BOTTOM - 0.1, INSERT_TOP)
                                     for a in SCREW_ANGLES])
    elif fastener == "nut":
        flange = flange - union_all([nut_slot_at(SCREW_R, a, NUT_AF, NUT_Z0, NUT_Z1) for a in SCREW_ANGLES])
    else:
        raise ValueError(fastener)
    flange = flange - union_all([cyl_at(SCREW_R, a, CLEAR_D, BOSS_BOTTOM - 0.1, HOLE_TOP) for a in SCREW_ANGLES])

    # matching recesses + clearance holes in the body
    body = body - union_all([cyl_at(SCREW_R, a, BOSS_D + 2 * RECESS_CLEAR, BOSS_BOTTOM - RECESS_CLEAR, 0.1)
                             for a in SCREW_ANGLES])
    # 45 deg countersink at the recess mouth clears the boss fillet
    r_bot = BOSS_D / 2 + RECESS_CLEAR
    z_bot = -BOSS_FILLET - RECESS_CLEAR
    sink_h = 0.1 - z_bot
    sinks = union_all([m3d.Manifold.cylinder(sink_h, r_bot, r_bot + sink_h, 96)
                       .translate((*polar(SCREW_R, a), z_bot)) for a in SCREW_ANGLES])
    # Recess = plain round hole plus round countersink, nothing else: the flange is pushed on
    # vertically, so the body must have no material above any part of the boss (no undercut).
    body = body - sinks
    body = body - union_all([cyl_at(SCREW_R, a, CLEAR_D, M645_BODY_BOTTOM - 1, 0.1) for a in SCREW_ANGLES])
    return body, flange


def check_insertion(body: m3d.Manifold, flange: m3d.Manifold, travel: float = 6.0, step: float = 0.1) -> float:
    """Sweep the flange straight up from its seated position; return worst overlap with the body (mm3)."""
    worst = 0.0
    for dz in np.arange(0.0, travel + step / 2, step):
        worst = max(worst, (body ^ flange.translate((0, 0, dz))).volume())
    return worst


def build() -> tuple[trimesh.Trimesh, dict[str, trimesh.Trimesh]]:
    z_part = load_manifold(REPO / "Nikon Z/STL/mountLensBase_nikonZ.stl")
    m_body, _ = m645_parts("insert")
    flanges = {}
    for k in ("insert", "nut"):
        body_k, flange_k = m645_parts(k)
        overlap = check_insertion(body_k, flange_k)
        print(f"insertion check ({k}): max overlap {overlap:.4f} mm3")
        if overlap > 0.01:
            raise SystemExit(f"flange ({k}) collides with the adapter while being pushed on")
        flanges[k] = to_trimesh(flange_k)

    # Nikon Z part: seating face to z = 0
    z_part = z_part.translate((0, 0, -Z_SEAT))
    z_top = Z_TOP - Z_SEAT                                   # 3.0

    # M645 parts: flange front face to z = REGISTER
    m_shift = REGISTER - M645_FLANGE_FRONT
    m_body = m_body.translate((0, 0, m_shift))
    m_bottom = M645_BODY_BOTTOM + m_shift

    # Conical spacer tube, Z side r 24.1..34 -> M645 side r 28.6..38
    z0, z1 = z_top - OVERLAP, m_bottom + OVERLAP
    h = z1 - z0
    outer = m3d.Manifold.cylinder(h, 34.0, 38.0, SEGMENTS).translate((0, 0, z0))
    inner = m3d.Manifold.cylinder(h + 2, 24.1, 28.6, SEGMENTS).translate((0, 0, z0 - 1))
    adapter = z_part + (outer - inner) + m_body

    # screw clearance through the tube top + head/key channel open towards the Z side
    seat = SCREW_TIP - SCREW_LEN + m_shift
    adapter = adapter - union_all([cyl_at(SCREW_R, a, CLEAR_D, seat - 1, m_bottom + 1) for a in SCREW_ANGLES])
    adapter = adapter - union_all([cyl_at(SCREW_R, a, HEAD_D, z_top + 0.05, seat) for a in SCREW_ANGLES])

    print(f"register (flange to flange): {REGISTER:.2f} mm")
    print(f"tube: z {z_top:.2f} .. {m_bottom:.2f} (length {m_bottom - z_top:.2f} mm)")
    print(f"screw head seat at z {seat:.2f}, M3 x {SCREW_LEN:g} at r {SCREW_R} deg {SCREW_ANGLES}")
    return to_trimesh(adapter), flanges


def main() -> None:
    adapter, flanges = build()
    out_dir = ROOT / "STL"
    out_dir.mkdir(exist_ok=True)
    adapter.export(out_dir / "adapter_M645_to_nikonZ.stl")
    for kind, fl in flanges.items():               # source frame: front face at z = 3.0
        fl.export(out_dir / f"flange_M3_{kind}_M645.stl")
    flange = flanges["insert"]

    # Print plate: adapter with M645 end on the bed, flange front face on the bed, lock lever flat.
    flip = trimesh.transformations.rotation_matrix(np.pi, (1, 0, 0))
    a = adapter.copy()
    a.apply_transform(flip)
    a.apply_translation((0, 0, -a.bounds[0][2]))
    f = flange.copy()
    f.apply_transform(flip)
    f.apply_translation((90, 0, -f.bounds[0][2]))
    lock = trimesh.load_mesh(REPO / "Mamiya 645/STL/mountBodyBase_lock_M645.stl")
    lock.apply_translation((90 - lock.centroid[0], 58 - lock.centroid[1], -lock.bounds[0][2]))

    scene = trimesh.Scene()
    scene.add_geometry(a, node_name="adapter_M645_to_nikonZ")
    scene.add_geometry(f, node_name="flange_M3_insert_M645")
    scene.add_geometry(lock, node_name="mountBodyBase_lock_M645")
    scene.export(out_dir / "adapter_M645_to_nikonZ_printPlate.3mf")
    for name, m in (("adapter", adapter), *(("flange " + k, v) for k, v in flanges.items())):
        print(name, "bounds:", m.bounds.round(2).tolist(), "watertight:", m.is_watertight)


if __name__ == "__main__":
    main()
