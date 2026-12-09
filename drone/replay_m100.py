"""
replay_m100.py  -  presentation clips (decision 7.13): play a flown run back
in CoppeliaSim from its log. Nothing is re-flown and no energy is recomputed,
so the clip shows exactly the flight behind the reported numbers.

WHAT YOU SEE
    - The real quad is HIDDEN during the replay (never resized or recoloured).
      In its place flies an 8 m marker cross (--marker-size) at the logged
      position and heading, coloured by mode:
          orange    = everything on
          blue      = LOD sensors low
          grey      = camera asleep
          dark blue = both
      with a trail in the same colours. The marker is NOT to scale; the
      panel says so.
    - Ghost baseline: a magenta 'X' (technique is a '+') + magenta trail flying the same-seed
      baseline log from the same start time.
    - Panel: technique, flight clock, live power split, Wh of technique and
      baseline, % saved at the SAME point of the route, mode in words, legend.
      It is a normal window: drag it where it does not cover the field.
    - During the replay: planned paths of drones 2-3 hidden, path 1 faded,
      CoppeliaSim info text and model browser hidden. Everything the script
      adds or changes is undone at the end (also after Ctrl+C).

CAMERA (your saved view is put back at the end in every mode)
    Default  : top-down over the whole field, long side across the screen,
               set automatically at start, then CoppeliaSim's fit-to-view on
               the field boundary (if that call fails: press the button once).
    --follow : top-down chase, --follow-height (60 m) above the technique
               drone, moving with it.
    --free   : the script does not touch the camera.

    Control clip: --log <baseline log> shows the baseline alone (no ghost,
    magenta marker), with its Wh counter and live power.

PACING
    Each frame waits until 0.05 s of real time has passed, so the screen
    shows exactly --speed x real time (default 2 = 2x, 1 = real time). --no-pace
    skips the waiting. Record with macOS Cmd+Shift+5 ("Record Selected
    Portion" over the view + panel); CoppeliaSim's own recorder likely
    captures the 3D view only.

USAGE (CoppeliaSim open with drone/scenes/rect.ttt, simulation stopped)
    python replay_m100.py --log results/rect_path1_baseline_seed1.csv   # control
    python replay_m100.py --log results/rect_path1_racing-a4_seed1.csv
    python replay_m100.py --log results/rect_path1_lod_seed1.csv
    python replay_m100.py --log results/rect_path1_sleep_seed1.csv
    python replay_m100.py --log results/rect_path1_allon_seed1.csv

    Do NOT save the scene afterwards; reopening the .ttt is always a safe reset.

Read-only on logs. Needs coppeliasim_zmqremoteapi_client (same as
fly_m100.py). Units: m, s, W, Wh.
"""
import argparse
import bisect
import csv
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from fly_m100 import DT_S, SimLink  # noqa: E402  (CoppeliaSim link: scene, dt, stepping)
from metrics_m100 import read_xy  # noqa: E402

LOG_NAME_SPLIT = "_seed"
SEG_ORDER = {"takeoff": 0, "path": 1, "hover": 2, "landing": 3}

# Colours (RGB 0-1).
C_ON = [1.0, 0.55, 0.1]          # orange: everything on
C_LOD = [0.15, 0.45, 1.0]        # blue: LOD sensors low
C_SLEEP = [0.6, 0.6, 0.6]        # grey: camera asleep
C_BOTH = [0.05, 0.15, 0.55]      # dark blue: both
C_BASE = [0.90, 0.0, 0.55]       # magenta: baseline
MODE_COLOUR = {"on": C_ON, "lod": C_LOD, "sleep": C_SLEEP, "both": C_BOTH}
MODE_WORDS = {"on": "everything on", "lod": "LOD: sensors low",
              "sleep": "camera asleep", "both": "LOD sensors low + camera asleep"}
GHOST_TRANSPARENCY = 0.85        # CoppeliaSim: 0 = invisible ... 1 = opaque
PATH1_FADE = 0.25                # planned path 1 faded to this during the replay
TRAIL_PX = 4
PANEL_EVERY = 5                  # refresh the panel every Nth frame

TECH_TITLE = {
    "baseline": "Baseline (control)",
    "racing-a4": "Racing line (4 m/s²)",
    "lod": "LOD: sensors low far from edges",
    "sleep": "Sleeping: camera off the lanes",
    "allon": "All on: racing + LOD + sleeping",
}


TECH_SHORT = {"racing-a4": "racing line", "lod": "LOD", "sleep": "sleeping", "allon": "all-on"}


def mode_words(tech, mode):
    words = MODE_WORDS[mode]
    if tech.startswith("racing"):
        return "racing at 4 m/s², all sensors on"
    if tech.startswith("allon"):
        return "racing 4 m/s², " + words
    return words


def hexc(rgb):
    return "#%02x%02x%02x" % tuple(int(round(255 * c)) for c in rgb)


# ---------------------------------------------------------------------------
# Log reading
# ---------------------------------------------------------------------------

def read_log(fn):
    with open(fn, newline="") as f:
        rows = list(csv.DictReader(f))
    out, dist, prev_ref = [], 0.0, None
    for r in rows:
        ref = (float(r["ref_x_m"]), float(r["ref_y_m"]))
        if r["segment"] == "path":
            if prev_ref is not None:
                dist += math.hypot(ref[0] - prev_ref[0], ref[1] - prev_ref[1])
            prev_ref = ref
        out.append({
            "t": float(r["t_s"]), "seg": r["segment"],
            "x": float(r["x_m"]), "y": float(r["y_m"]), "z": float(r["z_m"]),
            "yaw": math.radians(float(r["yaw_deg"])),
            "wh": float(r["e_total_wh"]),
            "p_prop": float(r["p_propulsion_w"]) + float(r["p_turns_w"]),
            "p_avi": float(r["p_manifold_w"]) + float(r["p_guidance_w"]),
            "p_cam": float(r["p_camera_w"]),
            "far": r.get("lod_far", "0") == "1",
            "asleep": r.get("camera_awake", "1") == "0",
            "dist": dist,
        })
    # Mission progress key for "same point of the route" comparisons.
    seg_t0 = {}
    for row in out:
        seg_t0.setdefault(row["seg"], row["t"])
        prog = row["dist"] if row["seg"] == "path" else row["t"] - seg_t0[row["seg"]]
        row["key"] = (SEG_ORDER.get(row["seg"], 9), prog)
    return out


def wh_at_key(rows, keys, key):
    """Baseline Wh at the same mission progress (linear in progress)."""
    i = bisect.bisect_left(keys, key)
    if i <= 0:
        return rows[0]["wh"]
    if i >= len(rows):
        return rows[-1]["wh"]
    a, b = rows[i - 1], rows[i]
    if a["key"][0] != b["key"][0] or b["key"][1] == a["key"][1]:
        return b["wh"]
    w = (key[1] - a["key"][1]) / (b["key"][1] - a["key"][1])
    return a["wh"] + w * (b["wh"] - a["wh"])


def mode_of(row):
    if row["far"] and row["asleep"]:
        return "both"
    if row["far"]:
        return "lod"
    if row["asleep"]:
        return "sleep"
    return "on"


# ---------------------------------------------------------------------------
# CoppeliaSim helpers
# ---------------------------------------------------------------------------

def set_matrix(sim, h, m12):
    try:
        sim.setObjectMatrix(h, m12, sim.handle_world)
    except Exception:  # noqa: BLE001  (older argument order)
        sim.setObjectMatrix(h, sim.handle_world, m12)


def yaw_matrix(x, y, z, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return [c, -s, 0.0, x, s, c, 0.0, y, 0.0, 0.0, 1.0, z]


def colour_shapes(sim, shapes, rgb, transparency=None):
    for s in shapes:
        try:
            sim.setShapeColor(s, None, sim.colorcomponent_ambient_diffuse, rgb)
            if transparency is not None:
                sim.setShapeColor(s, None, sim.colorcomponent_transparency, [transparency])
        except Exception:  # noqa: BLE001
            pass


def make_marker(sim, size_m, rgb, transparency=None, x_shape=False):
    """'+' cross with a centre ball (technique) or an 'X' without ball
    (baseline ghost), under one dummy. Static, non-colliding, visual only.
    Returns (dummy, [shapes])."""
    d = sim.createDummy(0.01)
    shapes = []
    rots = (math.pi / 4, -math.pi / 4) if x_shape else (0.0, math.pi / 2)
    for rot in rots:
        h = sim.createPrimitiveShape(sim.primitiveshape_cuboid, [size_m, size_m / 8, 0.3], 0)
        sim.setObjectOrientation(h, [0.0, 0.0, rot], sim.handle_world)
        shapes.append(h)
    if not x_shape:
        dot = size_m / 4
        shapes.append(sim.createPrimitiveShape(sim.primitiveshape_spheroid, [dot, dot, dot], 0))
    for h in shapes:
        sim.setObjectInt32Param(h, sim.shapeintparam_static, 1)
        sim.setObjectInt32Param(h, sim.shapeintparam_respondable, 0)
        sim.setObjectParent(h, d, True)
    colour_shapes(sim, shapes, rgb, transparency)
    return d, shapes


def hide_tree(sim, root, st):
    for h in sim.getObjectsInTree(root, sim.handle_all, 0):
        try:
            old = sim.getObjectInt32Param(h, sim.objintparam_visibility_layer)
            st["vis"].append((h, old))
            sim.setObjectInt32Param(h, sim.objintparam_visibility_layer, 0)
        except Exception:  # noqa: BLE001
            pass


def declutter(sim, st):
    """Hide paths 2-3, fade path 1, hide info text + model browser.
    Every step is optional: missing objects are skipped. Undone in cleanup."""
    for n in (2, 3):
        try:
            hide_tree(sim, sim.getObject(f"/EnergyStudy/PlannedPaths/Path{n}"), st)
        except Exception:  # noqa: BLE001
            pass
    try:
        g = sim.getObject("/EnergyStudy/PlannedPaths/Path1")
        for h in sim.getObjectsInTree(g, sim.object_shape_type, 0):
            rgb = sim.getShapeColor(h, None, sim.colorcomponent_ambient_diffuse)
            rgb = rgb[1] if isinstance(rgb, (list, tuple)) and len(rgb) == 2 else rgb
            tr_ = sim.getShapeColor(h, None, sim.colorcomponent_transparency)
            tr_ = tr_[1] if isinstance(tr_, (list, tuple)) and len(tr_) == 2 else tr_
            st["path1"].append((h, list(rgb), list(tr_)))
            colour_shapes(sim, [h], [0.85, 0.85, 0.85], PATH1_FADE)
    except Exception:  # noqa: BLE001
        pass
    for pname in ("boolparam_infotext_visible", "boolparam_browser_visible"):
        try:
            p = getattr(sim, pname)
            st["bools"].append((p, sim.getBoolParam(p)))
            sim.setBoolParam(p, False)
        except Exception:  # noqa: BLE001
            pass


def find_camera(sim):
    for name in ("/DefaultCamera", "/Camera", "/camera"):
        try:
            return sim.getObject(name)
        except Exception:  # noqa: BLE001
            pass
    return None


def look_at_matrix(eye, target):
    """Camera pose: looks along its +z axis, +y is image up (CoppeliaSim)."""
    z = [target[i] - eye[i] for i in range(3)]
    n = math.sqrt(sum(c * c for c in z))
    z = [c / n for c in z]
    up = [0.0, 0.0, 1.0]
    x = [up[1] * z[2] - up[2] * z[1], up[2] * z[0] - up[0] * z[2], up[0] * z[1] - up[1] * z[0]]
    n = math.sqrt(sum(c * c for c in x)) or 1.0
    x = [c / n for c in x]
    y = [z[1] * x[2] - z[2] * x[1], z[2] * x[0] - z[0] * x[2], z[0] * x[1] - z[1] * x[0]]
    return [x[0], y[0], z[0], eye[0],
            x[1], y[1], z[1], eye[1],
            x[2], y[2], z[2], eye[2]]


def top_down_matrix(cx, cy, h, long_is_y):
    """Camera straight down (+z axis = view direction = world -z) at height h,
    with the field's long side across the screen (camera x = image right)."""
    x = (0.0, 1.0, 0.0) if long_is_y else (1.0, 0.0, 0.0)
    y = (1.0, 0.0, 0.0) if long_is_y else (0.0, -1.0, 0.0)
    z = (0.0, 0.0, -1.0)
    return [x[0], y[0], z[0], cx,
            x[1], y[1], z[1], cy,
            x[2], y[2], z[2], h]


def field_top(field, fov_deg):
    """Centre, height and orientation that fit the whole field top-down."""
    xs, ys = [p[0] for p in field], [p[1] for p in field]
    cx, cy = (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2
    w, l = max(xs) - min(xs), max(ys) - min(ys)
    span = max(w, l) * 1.15
    h = (span / 2) / math.tan(math.radians(fov_deg) / 2)
    return cx, cy, h, l >= w


def field_view(field, elev_deg=50.0, fov_deg=60.0):
    """Eye and target for an elevated 3/4 view of the whole field."""
    xs, ys = [p[0] for p in field], [p[1] for p in field]
    cx, cy = (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2
    w, l = max(xs) - min(xs), max(ys) - min(ys)
    span = max(w, l) * 1.35
    d = (span / 2) / math.tan(math.radians(fov_deg) / 2)
    e, a = math.radians(elev_deg), math.radians(25.0)
    h = math.cos(e) * d
    if l >= w:
        sx, sy = -h * math.cos(a), -h * math.sin(a)
    else:
        sx, sy = -h * math.sin(a), -h * math.cos(a)
    return [cx + sx, cy + sy, math.sin(e) * d], [cx, cy, 0.0]


class Panel:
    """On-screen panel via simUI: static title + legend, one live text label
    (one call per refresh)."""

    def __init__(self, simUI, title, legend, n_lines):
        self.simUI, self.ui, self.n = simUI, None, n_lines
        try:
            leg = "".join(
                f'<label text="&#9632; {txt}" style="background-color: #1b1b1b; '
                f'color: {col}; font-size: 20px; font-weight: bold; padding: 2px 8px;" />'
                for txt, col in legend)
            xml = (f'<ui title="Energy study replay" closeable="false" placement="relative" '
                   f'position="20,20" layout="vbox" style="background-color: #1b1b1b;">'
                   f'<label text="{title}" style="background-color: #1b1b1b; color: #ffffff; '
                   f'font-size: 28px; font-weight: bold; padding: 4px 8px;" />'
                   + "".join(f'<label id="{i + 1}" text=" " style="background-color: #1b1b1b; '
                             f'color: #ffffff; font-size: 20px; padding: 1px 8px;" />'
                             for i in range(n_lines))
                   + f'{leg}</ui>')
            self.ui = simUI.create(xml)
        except Exception as e:  # noqa: BLE001
            print(f"  NOTE: on-screen panel unavailable ({e}); printing to the terminal.")

    def set(self, lines):
        if self.ui is not None:
            for i, s in enumerate(lines[: self.n]):
                self.simUI.setLabelText(self.ui, i + 1, s if s else " ")


# ---------------------------------------------------------------------------
# Clean-up (also after Ctrl+C, through a fresh connection)
# ---------------------------------------------------------------------------

def cleanup(sim, simUI, st):
    try:
        sim.stopSimulation()
        t0 = time.time()
        while sim.getSimulationState() != sim.simulation_stopped and time.time() - t0 < 5:
            time.sleep(0.05)
    except Exception:  # noqa: BLE001
        pass
    if st.get("ui") is not None and simUI is not None:
        try:
            simUI.destroy(st["ui"])
        except Exception:  # noqa: BLE001
            pass
    for h in st.get("trails", []):
        try:
            sim.removeDrawingObject(h)
        except Exception:  # noqa: BLE001
            pass
    for h in st.get("added", []):
        try:
            sim.removeObjects(list(sim.getObjectsInTree(h, sim.handle_all, 0)))
        except Exception:  # noqa: BLE001
            pass
    for h, old in st.get("vis", []):
        try:
            sim.setObjectInt32Param(h, sim.objintparam_visibility_layer, old)
        except Exception:  # noqa: BLE001
            pass
    for h, rgb, tr_ in st.get("path1", []):
        try:
            sim.setShapeColor(h, None, sim.colorcomponent_ambient_diffuse, rgb)
            sim.setShapeColor(h, None, sim.colorcomponent_transparency, tr_)
        except Exception:  # noqa: BLE001
            pass
    for p, old in st.get("bools", []):
        try:
            sim.setBoolParam(p, old)
        except Exception:  # noqa: BLE001
            pass
    if st.get("cam") is not None and st.get("cam_m") is not None:
        try:
            set_matrix(sim, st["cam"], st["cam_m"])
        except Exception:  # noqa: BLE001
            pass


# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------

def main():
    ap = argparse.ArgumentParser(description="Replay a flown M100 run in CoppeliaSim.")
    ap.add_argument("--log", required=True, help="technique (or baseline) log from fly_m100.py")
    ap.add_argument("--baseline-log", default=None, help="override the same-seed baseline log")
    ap.add_argument("--speed", type=int, default=2, help="log rows per frame (2 = 2x real time)")
    ap.add_argument("--no-pace", action="store_true", help="do not wait for real time")
    ap.add_argument("--hold", type=float, default=3.0, help="seconds to hold the last frame")
    ap.add_argument("--marker-size", type=float, default=8.0, help="marker cross width, m (arms 1/8 as thick)")
    cam_grp = ap.add_mutually_exclusive_group()
    cam_grp.add_argument("--follow", action="store_true",
                         help="top-down chase above the technique drone (restored at end)")
    cam_grp.add_argument("--free", action="store_true", help="do not touch the camera")
    ap.add_argument("--follow-height", type=float, default=60.0, help="--follow: metres above the drone")
    ap.add_argument("--cam-fov", type=float, default=60.0, help="camera view angle, deg")
    ap.add_argument("--paths-dir", default=os.path.join(HERE, "paths"))
    args = ap.parse_args()
    if args.speed < 1:
        sys.exit("--speed must be >= 1")

    name = os.path.basename(args.log)
    if LOG_NAME_SPLIT not in name:
        sys.exit(f"Unexpected log name: {name}")
    head, seed_rest = name.split(LOG_NAME_SPLIT, 1)
    area_path, tech = head.rsplit("_", 1)
    area = area_path.split("_")[0]
    control = tech == "baseline"
    tech_rows = read_log(args.log)
    base_rows = base_keys = None
    if not control:
        bfn = args.baseline_log or os.path.join(os.path.dirname(os.path.abspath(args.log)),
                                                f"{area_path}_baseline{LOG_NAME_SPLIT}{seed_rest}")
        if not os.path.exists(bfn):
            sys.exit(f"Same-seed baseline log not found: {bfn}")
        base_rows = read_log(bfn)
        base_keys = [r["key"] for r in base_rows]
    title = TECH_TITLE.get(tech, tech)
    n_frames = max(len(tech_rows), len(base_rows or [])) // args.speed + 1
    print(f"Replaying {name} ({title}) at {args.speed}x: {n_frames} frames "
          f"= {n_frames * DT_S:.0f} s at 20 fps, + {args.hold:g} s hold")

    link = SimLink()                     # checks the scene, dt and stepping
    sim, client, quad = link.sim, link.client, link.quad
    try:
        simUI = client.require("simUI")
    except Exception:  # noqa: BLE001
        simUI = None
        print("  NOTE: simUI not reachable: no on-screen panel, printing to the terminal.")

    st = {"added": [], "trails": [], "vis": [], "path1": [], "bools": [], "ui": None}
    interrupted = False
    cam = None
    try:
        long_is_y = True
        if not args.free:
            cam = find_camera(sim)
            if cam is None:
                print("  NOTE: no camera object found; camera left alone.")
            else:
                st["cam"] = cam
                try:
                    st["cam_m"] = sim.getObjectMatrix(cam, sim.handle_world)
                except Exception:  # noqa: BLE001
                    st["cam_m"] = None
                for pname, val in (("camerafloatparam_far_clipping", 2000.0),
                                   ("camerafloatparam_perspective_angle",
                                    math.radians(args.cam_fov))):
                    try:
                        sim.setObjectFloatParam(cam, getattr(sim, pname), val)
                    except Exception:  # noqa: BLE001
                        pass
                fz = os.path.join(args.paths_dir, f"{area}_fly_zone.csv")
                if os.path.exists(fz):
                    cx, cy, h, long_is_y = field_top(read_xy(fz), args.cam_fov)
                    if not args.follow:
                        set_matrix(sim, cam, top_down_matrix(cx, cy, h, long_is_y))
                        # Same as the fit-to-view button, on the field boundary.
                        try:
                            bnd = sim.getObject("/EnergyStudy/Boundary")
                            objs = list(sim.getObjectsInTree(bnd, sim.object_shape_type, 0))
                            sim.cameraFitToView(0, objs, 0, 1.0)
                        except Exception as e:  # noqa: BLE001
                            print(f"  NOTE: automatic fit-to-view failed ({e}); "
                                  "press the fit-to-view button once.")
                else:
                    print(f"  NOTE: {fz} not found; camera height not fitted to the field.")

        hide_tree(sim, quad, st)         # real quad hidden, never modified
        declutter(sim, st)

        tech_rgb = C_BASE if control else C_ON
        marker, marker_shapes = make_marker(sim, args.marker_size, tech_rgb)
        st["added"].append(marker)
        ghost = None
        if not control:
            ghost, _ = make_marker(sim, args.marker_size, C_BASE, GHOST_TRANSPARENCY,
                                   x_shape=True)
            st["added"].append(ghost)
        trails = {}
        for mode, rgb in ({"on": C_BASE} if control else MODE_COLOUR).items():
            trails[mode] = sim.addDrawingObject(sim.drawing_lines, TRAIL_PX, 0, -1, 200000, rgb)
        if not control:
            trails["ghost"] = sim.addDrawingObject(sim.drawing_lines, TRAIL_PX - 1, 0, -1,
                                                   200000, C_BASE)
        st["trails"] = list(trails.values())

        if control:
            legend = [("magenta = baseline, no techniques (all sensors on)", hexc(C_BASE))]
        else:
            short = TECH_SHORT.get(tech, tech)
            if tech.startswith("racing"):
                legend = [(f"orange + = {short} drone", hexc(C_ON))]
            else:
                legend = [(f"+ = {short} drone, coloured by mode:", "#ffffff"),
                          ("orange = everything on", hexc(C_ON))]
            if tech.startswith(("lod", "allon")):
                legend.append(("blue = LOD sensors low", hexc(C_LOD)))
            if tech.startswith(("sleep", "allon")):
                legend.append(("grey = camera asleep", hexc(C_SLEEP)))
            if tech.startswith("allon"):
                legend.append(("dark blue = both", hexc(C_BOTH)))
            legend.append(("magenta X = baseline drone", hexc(C_BASE)))
        legend.append((f"markers {args.marker_size:g} m wide, not to scale", "#cccccc"))
        panel = Panel(simUI, title, legend, 4 if control else 8) if simUI is not None else None
        if panel is not None:
            st["ui"] = panel.ui

        link.start()
        cur_mode, prev_t, prev_b = None, None, None
        hold_frames = int(round(args.hold / DT_S))
        last = n_frames + hold_frames - 1
        t_wall = time.perf_counter()
        for k in range(n_frames + hold_frames):
            i = min(k * args.speed, len(tech_rows) - 1)
            tr = tech_rows[i]
            set_matrix(sim, marker, yaw_matrix(tr["x"], tr["y"], tr["z"], tr["yaw"]))
            mode = "on" if control else mode_of(tr)
            if mode != cur_mode and not control:
                colour_shapes(sim, marker_shapes, MODE_COLOUR[mode])
            cur_mode = mode
            xyz = [tr["x"], tr["y"], tr["z"]]
            if prev_t is not None and xyz != prev_t:
                sim.addDrawingObjectItem(trails[mode], prev_t + xyz)
            prev_t = xyz
            if args.follow and cam is not None:
                set_matrix(sim, cam, top_down_matrix(tr["x"], tr["y"],
                                                     tr["z"] + args.follow_height, long_is_y))

            p_tot = tr["p_prop"] + tr["p_avi"] + tr["p_cam"]
            lines = [f"t = {tr['t']:6.1f} s   ({args.speed}x)   {tr['seg']}",
                     f"Power now {p_tot:4.0f} W  (propulsion {tr['p_prop']:.0f} W)",
                     f"sensors + computer {tr['p_avi']:.1f} W,  camera {tr['p_cam']:.1f} W",
                     f"{'Energy' if control else (lambda w: w[:1].upper() + w[1:])(TECH_SHORT.get(tech, tech))}:  {tr['wh']:6.3f} Wh"]
            if not control:
                j = min(k * args.speed, len(base_rows) - 1)
                br = base_rows[j]
                set_matrix(sim, ghost, yaw_matrix(br["x"], br["y"], br["z"], br["yaw"]))
                bxyz = [br["x"], br["y"], br["z"]]
                if prev_b is not None and bxyz != prev_b:
                    sim.addDrawingObjectItem(trails["ghost"], prev_b + bxyz)
                prev_b = bxyz
                b_same = wh_at_key(base_rows, base_keys, tr["key"])
                saved_pct = 100.0 * (b_same - tr["wh"]) / b_same if b_same > 0 else 0.0
                short = TECH_SHORT.get(tech, tech)
                if tr["seg"] == "path" and br["seg"] == "path":
                    gap = tr["dist"] - br["dist"]
                    lead = (f"{(short[:1].upper() + short[1:])} is {abs(gap):.0f} m "
                            f"{'ahead of' if gap >= 0 else 'behind'} baseline")
                elif SEG_ORDER.get(tr["seg"], 9) > SEG_ORDER.get(br["seg"], 9):
                    lead = f"{(short[:1].upper() + short[1:])} has finished the route; baseline still flying"
                else:
                    lead = " "
                lines += [f"Baseline at same point of route:  {b_same:6.3f} Wh",
                          f"Saved:  {saved_pct:4.1f}%",
                          lead,
                          f"Mode:  {mode_words(tech, mode)}"]
            if k % PANEL_EVERY == 0 or k == last:
                if panel is not None and panel.ui is not None:
                    panel.set(lines)
                elif k % (PANEL_EVERY * 20) == 0:
                    print("  " + " | ".join(lines))
            link.step()
            if not args.no_pace:
                t_wall += DT_S
                wait = t_wall - time.perf_counter()
                if wait > 0:
                    time.sleep(wait)
                else:
                    t_wall = time.perf_counter()     # fell behind: do not rush to catch up
        final = tech_rows[-1]["wh"]
        msg = f"Final: {final:.3f} Wh"
        if not control:
            fb = base_rows[-1]["wh"]
            msg += f" vs baseline {fb:.3f} Wh = {100 * (fb - final) / fb:+.1f}% saved"
        print(msg)
    except KeyboardInterrupt:
        interrupted = True
        print("\nStopped by Ctrl+C.")
    finally:
        if interrupted:
            # The old connection may be mid-message and unusable: open a new one.
            try:
                from coppeliasim_zmqremoteapi_client import RemoteAPIClient
                c2 = RemoteAPIClient()
                sim2 = c2.require("sim")
                try:
                    ui2 = c2.require("simUI")
                except Exception:  # noqa: BLE001
                    ui2 = None
                cleanup(sim2, ui2, st)
                print("Scene restored. Do not save the scene.")
            except Exception:  # noqa: BLE001
                print("Could not clean up: reopen rect.ttt WITHOUT saving.")
        else:
            try:
                cleanup(sim, simUI, st)
                try:
                    sim.setStepping(False)
                except Exception:  # noqa: BLE001
                    pass
                print("Scene restored (quad shown again, markers, trails and panel removed). "
                      "Do not save the scene.")
            except Exception:  # noqa: BLE001
                print("Could not clean up: reopen rect.ttt WITHOUT saving.")


if __name__ == "__main__":
    main()
