"""
metrics_m100.py  -  build step 6 of 10: score one flight log on the three
quality metrics (D12) and check the pass rules (6.3).

WHAT THIS SCRIPT DOES
    Reads a per-step log written by fly_m100.py plus the step 3 geometry
    (field outline, no-fly zones, planned path) and reports:

    1. COVERAGE (6.1 A)
       A 0.5 m grid over the field (no-fly zones removed). A cell counts as
       covered if the drone's TRUE track, during the path part of the flight,
       passed within half a lane width of it (Rect 8 m lanes -> 4 m,
       wetland 10 m lanes -> 5 m). This is the rule the planner used to
       space the lanes.
       Only steps with the camera AWAKE count (log column camera_awake,
       sleeping technique D21 / decision 7.10 A): ground flown over with the
       camera asleep is not imaged. Logs without the column (older runs)
       count as always awake; baseline, racing and LOD never sleep.
       Also reported: "planned coverage" = the same rule applied to the
       planned route itself. The planner keeps a buffer from the edge, so
       the plan does not reach 100% either; the flown figure should be
       compared to the planned one, not to 100%.

    2. CLEARANCE (6.3 C, absolute safety rule)
       Smallest distance from the drone's true position to the field edge
       or a no-fly zone, over the whole airborne flight (takeoff, path,
       hover, landing). Negative = outside the field or inside a no-fly
       zone = crossing = FAIL, whatever the technique.

    3. POSITION ERROR (6.2 B)
       Sideways distance from the true position to the planned route
       (straight lines through Prof. Newaz's waypoints), path part only.
       Mean, 95th percentile (headline) and max. Timing does not count:
       being late on the line is not an error.

    PASS RULES (6.3 C)
       Safety : never crosses the edge or a no-fly zone (absolute).
       Quality: compared with the baseline flown with the SAME GPS seed:
                coverage may drop at most 1 point, position error (p95)
                may rise at most 1 m. Both limits are OUR CHOICE (stated
                on the assumptions slide).
       A baseline log is its own reference: only the safety rule applies.

USAGE
    python metrics_m100.py --log results/rect_path1_baseline_seed1.csv
    (area, path, technique and seed are read from the log's file name)

OUTPUT
    Printed scores + one row in results/metrics.csv (a row for the same log
    file is replaced, so re-scoring a log does not create duplicates).

Read-only on logs and geometry. Standard library only. Units: m, %.
"""

import argparse
import csv
import math
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))

# ---------------------------------------------------------------------------
# 1. SETTINGS
# ---------------------------------------------------------------------------

GRID_M = 0.5                         # 6.1 A: coverage grid cell size
LANE_WIDTH_M = {"rect": 8.0,         # from his config.json (step 3)
                "wetland": 10.0}
MAX_COVERAGE_DROP_PTS = 1.0          # 6.3 C, our choice
MAX_P95_RISE_M = 1.0                 # 6.3 C, our choice
AIRBORNE_Z_M = 0.05                  # below this the drone is on the pad
PLAN_SAMPLE_M = 0.25                 # spacing when sampling the planned route

LOG_NAME = re.compile(r"^(?P<area>[a-z]+)_path(?P<path>\d+)_(?P<tech>.+?)"
                      r"_seed(?P<seed>\d+)(?P<rest>.*)\.csv$")


# ---------------------------------------------------------------------------
# 2. GEOMETRY HELPERS  (same maths as export_paths.py)
# ---------------------------------------------------------------------------

def read_xy(fn):
    with open(fn, newline="") as f:
        return [(float(r["x_m"]), float(r["y_m"])) for r in csv.DictReader(f)]


def point_in_polygon(p, poly):
    """Ray casting: True if p is inside the polygon."""
    x, y = p
    inside = False
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        if (y1 > y) != (y2 > y):
            xc = x1 + (y - y1) * (x2 - x1) / (y2 - y1)
            if xc > x:
                inside = not inside
    return inside


def dist_point_segment(p, a, b):
    ax, ay = a
    dx, dy = b[0] - ax, b[1] - ay
    L2 = dx * dx + dy * dy
    if L2 == 0.0:
        return math.hypot(p[0] - ax, p[1] - ay)
    t = max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / L2))
    return math.hypot(p[0] - (ax + t * dx), p[1] - (ay + t * dy))


def dist_to_ring(p, poly):
    """Distance from p to the polygon's edges (closed ring)."""
    n = len(poly)
    return min(dist_point_segment(p, poly[i], poly[(i + 1) % n]) for i in range(n))


def dist_to_polyline(p, line):
    return min(dist_point_segment(p, line[i], line[i + 1]) for i in range(len(line) - 1))


def signed_clearance(p, field, nfzs):
    """+ = safely inside the field and outside every no-fly zone (m to the
    nearest hazard edge); - = outside the field or inside a no-fly zone."""
    d = dist_to_ring(p, field)
    c = d if point_in_polygon(p, field) else -d
    for z in nfzs:
        dz = dist_to_ring(p, z)
        c = min(c, -dz if point_in_polygon(p, z) else dz)
    return c


def percentile(values, q):
    """Linear-interpolated percentile, q in 0..100."""
    s = sorted(values)
    if not s:
        return float("nan")
    k = (len(s) - 1) * q / 100.0
    lo, hi = int(math.floor(k)), int(math.ceil(k))
    return s[lo] + (s[hi] - s[lo]) * (k - lo)


# ---------------------------------------------------------------------------
# 3. COVERAGE GRID
# ---------------------------------------------------------------------------

class CoverageGrid:
    """0.5 m cells whose centres lie in the field and outside every NFZ."""

    def __init__(self, field, nfzs):
        xs, ys = [p[0] for p in field], [p[1] for p in field]
        self.x0, self.y0 = min(xs), min(ys)
        self.nx = int(math.ceil((max(xs) - self.x0) / GRID_M))
        self.ny = int(math.ceil((max(ys) - self.y0) / GRID_M))
        # valid[i] = 1 if cell i is part of the area to cover.
        self.valid = bytearray(self.nx * self.ny)
        for j in range(self.ny):
            yc = self.y0 + (j + 0.5) * GRID_M
            for i in range(self.nx):
                c = (self.x0 + (i + 0.5) * GRID_M, yc)
                if point_in_polygon(c, field) and not any(point_in_polygon(c, z) for z in nfzs):
                    self.valid[j * self.nx + i] = 1
        self.n_valid = sum(self.valid)

    def cover(self, points, radius_m):
        """Fraction (%) of valid cells within radius_m of any point."""
        hit = bytearray(self.nx * self.ny)
        r2 = radius_m * radius_m
        rc = int(math.ceil(radius_m / GRID_M)) + 1
        last = None
        for (x, y) in points:
            # Skip points almost on top of the last one (speed-up only;
            # a 0.25 m skip cannot open a gap on a 0.5 m grid with r >= 4 m).
            if last and (x - last[0]) ** 2 + (y - last[1]) ** 2 < 0.0625:
                continue
            last = (x, y)
            ci = int((x - self.x0) / GRID_M)
            cj = int((y - self.y0) / GRID_M)
            for j in range(max(0, cj - rc), min(self.ny, cj + rc + 1)):
                dy = self.y0 + (j + 0.5) * GRID_M - y
                dy2 = dy * dy
                if dy2 > r2:
                    continue
                row = j * self.nx
                for i in range(max(0, ci - rc), min(self.nx, ci + rc + 1)):
                    dx = self.x0 + (i + 0.5) * GRID_M - x
                    if dx * dx + dy2 <= r2:
                        hit[row + i] = 1
        n_hit = sum(1 for k in range(len(hit)) if hit[k] and self.valid[k])
        return 100.0 * n_hit / self.n_valid


def sample_polyline(line, step_m):
    out = [line[0]]
    for a, b in zip(line, line[1:]):
        L = math.hypot(b[0] - a[0], b[1] - a[1])
        n = max(1, int(math.ceil(L / step_m)))
        for k in range(1, n + 1):
            out.append((a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n))
    return out


# ---------------------------------------------------------------------------
# 4. SCORE ONE LOG
# ---------------------------------------------------------------------------

def read_log(fn):
    with open(fn, newline="") as f:
        return list(csv.DictReader(f))


def score(log_fn, area, path_n, paths_dir, grid_cache):
    field = read_xy(os.path.join(paths_dir, f"{area}_fly_zone.csv"))
    nfzs, k = [], 0
    while os.path.exists(os.path.join(paths_dir, f"{area}_nfz_{k}.csv")):
        nfzs.append(read_xy(os.path.join(paths_dir, f"{area}_nfz_{k}.csv")))
        k += 1
    plan = read_xy(os.path.join(paths_dir, f"{area}_path_{path_n}.csv"))
    rows = read_log(log_fn)

    path_pts = [(float(r["x_m"]), float(r["y_m"])) for r in rows if r["segment"] == "path"]
    # Coverage only from camera-awake steps (missing column = awake).
    cam_pts = [(float(r["x_m"]), float(r["y_m"])) for r in rows
               if r["segment"] == "path" and r.get("camera_awake", "1") != "0"]
    air_pts = [(float(r["x_m"]), float(r["y_m"])) for r in rows
               if float(r["z_m"]) > AIRBORNE_Z_M]
    if not path_pts:
        sys.exit(f"{log_fn}: no 'path' rows. Did the flight finish?")

    # Coverage (planned and flown), same grid for both.
    if area not in grid_cache:
        print(f"Building {GRID_M} m coverage grid for {area} (once per run) ...")
        grid_cache[area] = CoverageGrid(field, nfzs)
    grid = grid_cache[area]
    r = LANE_WIDTH_M[area] / 2.0
    cov_plan = grid.cover(sample_polyline(plan, PLAN_SAMPLE_M), r)
    cov_flown = grid.cover(cam_pts, r) if cam_pts else 0.0

    # Clearance over the whole airborne flight.
    min_clear = min(signed_clearance(p, field, nfzs) for p in air_pts)

    # Sideways position error, path part only.
    errs = [dist_to_polyline(p, plan) for p in path_pts]
    return {
        "coverage_planned_pct": cov_plan,
        "coverage_flown_pct": cov_flown,
        "min_clearance_m": min_clear,
        "crossed": min_clear < 0.0,
        "poserr_mean_m": sum(errs) / len(errs),
        "poserr_p95_m": percentile(errs, 95),
        "poserr_max_m": max(errs),
        "n_path_steps": len(path_pts),
    }


# ---------------------------------------------------------------------------
# 5. MAIN: score, compare with baseline, save
# ---------------------------------------------------------------------------

def main():
    ap = argparse.ArgumentParser(description="Score one flight log on the quality metrics.")
    ap.add_argument("--log", required=True, help="per-step log from fly_m100.py")
    ap.add_argument("--paths-dir", default=os.path.join(HERE, "paths"))
    ap.add_argument("--baseline-log", default=None,
                    help="override the automatic same-seed baseline log")
    args = ap.parse_args()

    log_fn = args.log
    name = os.path.basename(log_fn)
    m = LOG_NAME.match(name)
    if not m:
        sys.exit(f"Unexpected log name '{name}' (expected <area>_path<N>_<technique>_seed<S>.csv)")
    area, path_n, tech, seed, rest = (m["area"], int(m["path"]), m["tech"],
                                      int(m["seed"]), m["rest"])
    if area not in LANE_WIDTH_M:
        sys.exit(f"No lane width set for area '{area}'")
    log_dir = os.path.dirname(os.path.abspath(log_fn))

    cache = {}
    s = score(log_fn, area, path_n, args.paths_dir, cache)
    print(f"\n{name}")
    print(f"  Coverage  : flown {s['coverage_flown_pct']:.2f}%   "
          f"(planned route {s['coverage_planned_pct']:.2f}%, "
          f"half lane {LANE_WIDTH_M[area] / 2:g} m, {GRID_M} m grid)")
    print(f"  Clearance : closest {s['min_clearance_m']:.2f} m to edge / no-fly zone"
          f"{'  << CROSSED' if s['crossed'] else ''}")
    print(f"  Position  : mean {s['poserr_mean_m']:.2f} m, p95 {s['poserr_p95_m']:.2f} m, "
          f"max {s['poserr_max_m']:.2f} m (sideways from planned route)")

    # Pass rules.
    pass_safety = not s["crossed"]
    base_name, d_cov, d_p95 = "", None, None
    pass_cov = pass_err = None
    if tech == "baseline":
        print("  Baseline run: it is the reference; only the safety rule applies.")
    else:
        base_fn = args.baseline_log or os.path.join(
            log_dir, f"{area}_path{path_n}_baseline_seed{seed}{rest}.csv")
        if not os.path.exists(base_fn):
            print(f"  No same-seed baseline found ({os.path.basename(base_fn)}): "
                  "quality rules not checked.")
        else:
            b = score(base_fn, area, path_n, args.paths_dir, cache)
            base_name = os.path.basename(base_fn)
            d_cov = s["coverage_flown_pct"] - b["coverage_flown_pct"]
            d_p95 = s["poserr_p95_m"] - b["poserr_p95_m"]
            pass_cov = d_cov >= -MAX_COVERAGE_DROP_PTS
            pass_err = d_p95 <= MAX_P95_RISE_M
            print(f"  vs baseline {base_name}: coverage {d_cov:+.2f} pts, p95 {d_p95:+.2f} m")

    print("\nPASS CHECKS")
    print(f"  {'PASS' if pass_safety else 'FAIL'}  safety: never crosses edge or no-fly zone")
    if pass_cov is not None:
        print(f"  {'PASS' if pass_cov else 'FAIL'}  coverage drop <= {MAX_COVERAGE_DROP_PTS:g} pt")
        print(f"  {'PASS' if pass_err else 'FAIL'}  position error p95 rise <= {MAX_P95_RISE_M:g} m")
    checks = [pass_safety] + [c for c in (pass_cov, pass_err) if c is not None]

    # Save (replace any earlier row for the same log).
    out_fn = os.path.join(log_dir, "metrics.csv")
    row = {"log_file": name, "area": area, "path": path_n, "technique": tech, "seed": seed,
           **{k: (round(v, 4) if isinstance(v, float) else v) for k, v in s.items()},
           "baseline_log": base_name,
           "d_coverage_pts": "" if d_cov is None else round(d_cov, 4),
           "d_p95_m": "" if d_p95 is None else round(d_p95, 4),
           "pass_safety": pass_safety,
           "pass_coverage": "" if pass_cov is None else pass_cov,
           "pass_poserr": "" if pass_err is None else pass_err,
           "pass_all": all(checks)}
    old = []
    if os.path.exists(out_fn):
        with open(out_fn, newline="") as f:
            old = [r for r in csv.DictReader(f) if r.get("log_file") != name]
    with open(out_fn, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(row.keys()))
        w.writeheader()
        for r in old:
            w.writerow({k: r.get(k, "") for k in row.keys()})
        w.writerow(row)
    print(f"\nRow saved to {out_fn}")
    sys.exit(0 if all(checks) else 2)


if __name__ == "__main__":
    main()
