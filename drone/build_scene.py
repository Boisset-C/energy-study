"""
build_scene.py  -  build step 4 of 10: build the CoppeliaSim scene for one
area (rect or wetland) from the metre CSVs made in step 3.

WHAT THIS SCRIPT DOES
    Connects to a running CoppeliaSim (ZeroMQ remote API, D7), builds a
    visual scene, and saves it as drone/scenes/<area>.ttt:
      - ground plane: field extent + 20 m margin
      - field boundary: thin raised bars along every edge
      - each no-fly zone (NFZ): translucent red block, 15 m tall
      - the 3 planned paths: faint bars on the ground (path 1 highlighted)
      - home marker at the origin (start point)
      - stock CoppeliaSim quadcopter at home, with its built-in script
        removed and physics off: a pure visual that the step 5 bridge moves

    The scene is VISUAL ONLY. All geometry the study measures (clearance,
    LOD distance, coverage) comes from the CSVs, not from these objects.

DECISIONS USED (step 4)
    #1 A: scene built by script (reproducible, both areas).
    #2 B: motion = tracking controller with M100-identified tilt dynamics
          (Sa et al. 2017, arXiv 1701.08623) - implemented in the step 5
          bridge, NOT here. Here the quad only needs to be a passive visual.
    #3 A: stock quad model now; an M100 mesh may replace it later
          (--quad-model).

REQUIREMENTS
    - CoppeliaSim 4.10 open, simulation STOPPED, a fresh scene
      (File > New scene). The script refuses to run if the scene already
      contains an "EnergyStudy" object, so it never edits a built scene.
    - Project venv active (coppeliasim-zmqremoteapi-client 2.0.4).

USAGE
    python build_scene.py --area rect
    python build_scene.py --area wetland

CAUTION
    Some API details (script removal from the stock model, mesh creation)
    follow CoppeliaSim 4.x conventions and were NOT tested on 4.10 before
    writing. Each risky call is wrapped so a failure prints which call
    failed instead of a long traceback.

Units: m, rad. Standard library + coppeliasim_zmqremoteapi_client.
"""

import argparse
import csv
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_QUAD = os.path.expanduser(
    "~/Applications/coppeliaSim.app/Contents/Resources/models/robots/mobile/"
    "Quadcopter.ttm")


# ---------------------------------------------------------------------------
# 1. SETTINGS  (visual only; none of these affect results)
# ---------------------------------------------------------------------------

GROUND_MARGIN_M = 20.0       # ground plane extends this far past the field
BOUNDARY_BAR_W_M = 0.6       # boundary bar width
BOUNDARY_BAR_H_M = 0.5       # boundary bar height
NFZ_HEIGHT_M = 15.0          # NFZ block height (taller than 8-10 m flights)
PATH_BAR_W_M = 0.4           # planned-path bar width
PATH_BAR_H_M = 0.02          # planned-path bar height (flat on the ground)
QUAD_START_Z_M = 0.3         # quad placed just above ground at home

COLOR_GROUND = [0.55, 0.65, 0.45]
COLOR_BOUNDARY = [0.95, 0.85, 0.10]
COLOR_NFZ = [0.90, 0.15, 0.15]
NFZ_TRANSPARENCY = 0.55      # 0 = opaque, 1 = invisible
COLOR_PATHS = {1: [0.10, 0.45, 0.95], 2: [0.55, 0.55, 0.60], 3: [0.55, 0.55, 0.60]}
COLOR_HOME = [1.0, 1.0, 1.0]


# ---------------------------------------------------------------------------
# 2. CSV READERS  (files from export_paths.py, step 3)
# ---------------------------------------------------------------------------

def read_xy(path):
    with open(path, newline="") as f:
        return [(float(r["x_m"]), float(r["y_m"])) for r in csv.DictReader(f)]


def find_nfz_files(paths_dir, area):
    out = []
    k = 0
    while os.path.exists(os.path.join(paths_dir, f"{area}_nfz_{k}.csv")):
        out.append(os.path.join(paths_dir, f"{area}_nfz_{k}.csv"))
        k += 1
    return out


# ---------------------------------------------------------------------------
# 3. POLYGON TRIANGULATION  (ear clipping, for the NFZ block)
# ---------------------------------------------------------------------------
# A non-convex polygon (wetland NFZ) cannot be drawn as a simple fan of
# triangles. Ear clipping repeatedly cuts off a "corner" triangle that has no
# other vertex inside it. Standard method, O(n^2), fine for 10 corners.

def signed_area(poly):
    a = 0.0
    for i in range(len(poly)):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % len(poly)]
        a += x1 * y2 - x2 * y1
    return 0.5 * a


def _cross(o, a, b):
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])


def _in_triangle(p, a, b, c):
    return _cross(a, b, p) > 0 and _cross(b, c, p) > 0 and _cross(c, a, p) > 0


def ear_clip(poly):
    """Return triangles as index triples into poly (made counter-clockwise)."""
    idx = list(range(len(poly)))
    if signed_area(poly) < 0:
        idx.reverse()
    tris = []
    guard = 0
    while len(idx) > 3 and guard < 10000:
        guard += 1
        for k in range(len(idx)):
            i0, i1, i2 = idx[k - 1], idx[k], idx[(k + 1) % len(idx)]
            a, b, c = poly[i0], poly[i1], poly[i2]
            if _cross(a, b, c) <= 0:          # reflex corner: not an ear
                continue
            if any(_in_triangle(poly[j], a, b, c)
                   for j in idx if j not in (i0, i1, i2)):
                continue
            tris.append((i0, i1, i2))
            idx.pop(k)
            break
        else:
            raise RuntimeError("ear clipping failed (self-intersecting polygon?)")
    tris.append(tuple(idx))
    return tris


def prism_mesh(poly, height):
    """Vertices (flat list) and indices for an extruded polygon, z 0..height."""
    n = len(poly)
    verts = []
    for x, y in poly:
        verts += [x, y, 0.0]
    for x, y in poly:
        verts += [x, y, height]
    indices = []
    for a, b, c in ear_clip(poly):
        indices += [n + a, n + b, n + c]      # top
        indices += [a, c, b]                  # bottom (reversed)
    for i in range(n):
        j = (i + 1) % n
        indices += [i, j, n + j, i, n + j, n + i]   # side quad as 2 triangles
    return verts, indices


# ---------------------------------------------------------------------------
# 4. COPPELIASIM HELPERS
# ---------------------------------------------------------------------------

def step(label, fn, *args):
    """Run one API call; on failure print which call failed and stop."""
    try:
        return fn(*args)
    except Exception as e:  # noqa: BLE001
        sys.exit(f"FAILED at: {label}\n  {type(e).__name__}: {e}")


def make_static(sim, h):
    """Static, non-respondable shape: never moves, never collides."""
    sim.setObjectInt32Param(h, sim.shapeintparam_static, 1)
    sim.setObjectInt32Param(h, sim.shapeintparam_respondable, 0)


def color(sim, h, rgb, transparency=None):
    sim.setShapeColor(h, None, sim.colorcomponent_ambient_diffuse, rgb)
    if transparency is not None:
        sim.setShapeColor(h, None, sim.colorcomponent_transparency, [transparency])


def bar(sim, parent, name, a, b, width, height, z, rgb):
    """Thin box from point a to point b (x, y), resting at height z."""
    length = math.hypot(b[0] - a[0], b[1] - a[1])
    if length < 1e-3:
        return None
    h = sim.createPrimitiveShape(sim.primitiveshape_cuboid, [length, width, height], 0)
    sim.setObjectPosition(h, [(a[0] + b[0]) / 2, (a[1] + b[1]) / 2, z + height / 2],
                          sim.handle_world)
    sim.setObjectOrientation(h, [0.0, 0.0, math.atan2(b[1] - a[1], b[0] - a[0])],
                             sim.handle_world)
    make_static(sim, h)
    color(sim, h, rgb)
    sim.setObjectAlias(h, name)
    sim.setObjectParent(h, parent, True)
    return h


def group(sim, parent, name):
    d = sim.createDummy(0.01)
    sim.setObjectAlias(d, name)
    if parent is not None:
        sim.setObjectParent(d, parent, True)
    return d


def strip_model(sim, model):
    """Remove every script inside the stock quad and make it non-dynamic.

    Returns the number of scripts removed. CoppeliaSim 4.6+ can hold
    scripts as scene objects or attached to objects; both are handled.
    """
    removed = 0
    tree = sim.getObjectsInTree(model, sim.handle_all, 0)
    # Scripts stored as scene objects (newer style).
    script_type = getattr(sim, "sceneobject_script", None)
    if script_type is not None:
        for o in list(tree):
            try:
                if sim.getObjectType(o) == script_type:
                    sim.removeObjects([o])
                    removed += 1
            except Exception:  # noqa: BLE001
                pass
    # Scripts attached to objects (older style).
    for o in sim.getObjectsInTree(model, sim.handle_all, 0):
        for st in (sim.scripttype_childscript, sim.scripttype_customizationscript):
            try:
                s = sim.getScript(st, o)
                if s != -1:
                    sim.removeScript(s)
                    removed += 1
            except Exception:  # noqa: BLE001
                pass
    # No physics: every shape static and non-respondable.
    shape_type = getattr(sim, "sceneobject_shape", None)
    if shape_type is None:
        shape_type = sim.object_shape_type
    for o in sim.getObjectsInTree(model, shape_type, 0):
        make_static(sim, o)
    sim.setModelProperty(model, sim.getModelProperty(model)
                         | sim.modelproperty_not_dynamic)
    return removed


# ---------------------------------------------------------------------------
# 5. MAIN
# ---------------------------------------------------------------------------

def main():
    ap = argparse.ArgumentParser(description="Build the CoppeliaSim scene for one area.")
    ap.add_argument("--area", required=True, help="rect or wetland")
    ap.add_argument("--paths-dir", default=os.path.join(HERE, "paths"))
    ap.add_argument("--out-dir", default=os.path.join(HERE, "scenes"))
    ap.add_argument("--quad-model", default=DEFAULT_QUAD)
    args = ap.parse_args()
    area = args.area.lower()

    # --- Read the step 3 CSVs ----------------------------------------------
    zone = read_xy(os.path.join(args.paths_dir, f"{area}_fly_zone.csv"))
    nfzs = [read_xy(f) for f in find_nfz_files(args.paths_dir, area)]
    paths = {n: read_xy(os.path.join(args.paths_dir, f"{area}_path_{n}.csv"))
             for n in (1, 2, 3)}
    if not os.path.exists(args.quad_model):
        sys.exit(f"Quad model not found: {args.quad_model}")
    print(f"Area {area}: boundary {len(zone)} corners, {len(nfzs)} NFZ, "
          f"paths {[len(p) for p in paths.values()]} waypoints")

    # --- Connect -------------------------------------------------------------
    from coppeliasim_zmqremoteapi_client import RemoteAPIClient
    print("Connecting to CoppeliaSim (it must be open) ...")
    client = RemoteAPIClient()
    try:
        sim = client.require("sim")
    except AttributeError:
        sim = client.getObject("sim")      # older client style
    try:
        print(f"Connected. CoppeliaSim version code: "
              f"{sim.getInt32Param(sim.intparam_program_full_version)}")
    except Exception:  # noqa: BLE001
        print("Connected (version code not available).")

    if sim.getSimulationState() != sim.simulation_stopped:
        sys.exit("Simulation is running: press Stop in CoppeliaSim and re-run.")
    try:
        sim.getObject("/EnergyStudy")
        sys.exit("This scene already has /EnergyStudy. Open a new scene "
                 "(File > New scene) and re-run.")
    except Exception:  # noqa: BLE001  (not found = good)
        pass

    # Remove the default 5 x 5 m floor so it doesn't overlap our ground.
    try:
        sim.removeModel(sim.getObject("/Floor"))
    except Exception:  # noqa: BLE001
        pass

    root = group(sim, None, "EnergyStudy")

    # --- Ground --------------------------------------------------------------
    xs = [p[0] for p in zone]
    ys = [p[1] for p in zone]
    sx = max(xs) - min(xs) + 2 * GROUND_MARGIN_M
    sy = max(ys) - min(ys) + 2 * GROUND_MARGIN_M
    g = step("create ground plane", sim.createPrimitiveShape,
             sim.primitiveshape_plane, [sx, sy, 0.0], 0)
    sim.setObjectPosition(g, [(max(xs) + min(xs)) / 2, (max(ys) + min(ys)) / 2, 0.0],
                          sim.handle_world)
    make_static(sim, g)
    color(sim, g, COLOR_GROUND)
    sim.setObjectAlias(g, "Ground")
    sim.setObjectParent(g, root, True)

    # --- Boundary ------------------------------------------------------------
    gb = group(sim, root, "Boundary")
    for i in range(len(zone)):
        step(f"boundary bar {i}", bar, sim, gb, f"Edge{i}", zone[i],
             zone[(i + 1) % len(zone)], BOUNDARY_BAR_W_M, BOUNDARY_BAR_H_M, 0.0,
             COLOR_BOUNDARY)

    # --- NFZ blocks ----------------------------------------------------------
    gn = group(sim, root, "NoFlyZones")
    for k, poly in enumerate(nfzs):
        verts, idx = prism_mesh(poly, NFZ_HEIGHT_M)
        h = step(f"NFZ {k} mesh", sim.createMeshShape, 0, 0.0, verts, idx)
        make_static(sim, h)
        color(sim, h, COLOR_NFZ, NFZ_TRANSPARENCY)
        sim.setObjectAlias(h, f"NFZ{k}")
        sim.setObjectParent(h, gn, True)

    # --- Planned paths -------------------------------------------------------
    gp = group(sim, root, "PlannedPaths")
    n_bars = 0
    for n, pts in paths.items():
        gpn = group(sim, gp, f"Path{n}")
        z = 0.01 * n                          # small offset so paths don't z-fight
        for i in range(len(pts) - 1):
            if step(f"path {n} bar {i}", bar, sim, gpn, f"Leg{i}", pts[i],
                    pts[i + 1], PATH_BAR_W_M, PATH_BAR_H_M, z, COLOR_PATHS[n]):
                n_bars += 1

    # --- Home marker ---------------------------------------------------------
    hm = step("home marker", sim.createPrimitiveShape,
              sim.primitiveshape_cylinder, [2.0, 2.0, 0.05], 0)
    sim.setObjectPosition(hm, [0.0, 0.0, 0.025], sim.handle_world)
    make_static(sim, hm)
    color(sim, hm, COLOR_HOME)
    sim.setObjectAlias(hm, "Home")
    sim.setObjectParent(hm, root, True)

    # --- Quad (visual only) ----------------------------------------------------
    quad = step("load quad model", sim.loadModel, args.quad_model)
    n_scripts = step("strip quad scripts/physics", strip_model, sim, quad)
    sim.setObjectPosition(quad, [0.0, 0.0, QUAD_START_Z_M], sim.handle_world)
    sim.setObjectAlias(quad, "Quad")

    # --- Save ----------------------------------------------------------------
    os.makedirs(args.out_dir, exist_ok=True)
    out_path = os.path.join(args.out_dir, f"{area}.ttt")
    step("save scene", sim.saveScene, out_path)

    print(f"Built: ground {sx:.0f} x {sy:.0f} m, {len(zone)} boundary bars, "
          f"{len(nfzs)} NFZ block(s), {n_bars} path bars, home marker, quad "
          f"({n_scripts} script(s) removed)")
    print(f"Saved {out_path}")


if __name__ == "__main__":
    main()
