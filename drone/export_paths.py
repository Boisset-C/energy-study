"""
export_paths.py  -  build step 3 of 10: turn Prof. Newaz's MRCPP paths into
metre waypoints that CoppeliaSim can fly, and check their geometry.

WHAT THIS SCRIPT DOES
    Reads the planner output for one benchmark area (Raxit et al. 2026,
    github.com/AiRLab-UNO/mrcpp_public, run in Docker on Cosme's Mac, D6),
    converts GPS latitude/longitude to local metres, counts turns, checks
    path lengths against his planner where we have his numbers, checks that
    every path stays inside the field and outside every no-fly zone (NFZ),
    and writes simple CSV files.

    Areas used (decisions D5, D8, NFZ decision Dec 5):
      rect     core runs. No NFZ; the field boundary is the hazard.
      wetland  live demo + spare runs. One NFZ. (Its config.json says
               "Island_v2"; that is a leftover label: its fly_zone.csv
               differs from Island's, checked on Cosme's Mac.)

INPUT FILES  (in the area folder, passed with --area-dir)
    start_point.csv            one line "lat, lon" (degrees, WGS84), shared
                               home point of all 3 drones
    fly_zone.csv               boundary polygon "lat,lon" per line, no header
    no_fly_zone_K.csv          (optional, K = 0, 1, ...) NFZ polygons, same
                               format
    config.json                planner settings; we read "altitude" (m)
    mrcpp_results/path_N.csv   header "Latitude,Longitude", N = 1..3

DECISIONS USED
    Step 3 #1 (A): local flat-earth projection, origin = start point,
                   x = east, y = north, z = up, WGS84 local radii.
    Step 3 #2 (A): a turn = heading change above 5 degrees at a waypoint,
                   binned "other" (5-45), "~90" (45-135), "~180" (>135).
    Wetland check (C): geometry only (inside boundary, outside NFZ), since
                   the conversion code is already proven on Rect.
    D11: z = commanded altitude from config.json.

OUTPUT FILES  (in drone/paths/ next to this script, or --out)
    <area>_path_1.csv .. _3.csv   columns x_m, y_m, z_m
    <area>_fly_zone.csv           columns x_m, y_m (boundary polygon)
    <area>_nfz_K.csv              columns x_m, y_m (one file per NFZ)
    <area>_summary.csv            per-path numbers printed below
    <area> = the area folder name in lower case (e.g. rect, wetland).
    Re-running replaces these files and nothing else.

USAGE
    python3 export_paths.py --area-dir \
        ~/energy-study/mrcpp_public/results/experiments/experiments_benchmark/rect

Standard library only. Python 3.8+. Units: m, degrees, rad where noted.
"""

import argparse
import csv
import glob
import json
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))


# ---------------------------------------------------------------------------
# 1. SETTINGS
# ---------------------------------------------------------------------------

# WGS84 ellipsoid (standard constants).
WGS84_A_M = 6378137.0                 # equatorial radius, m
WGS84_F = 1.0 / 298.257223563         # flattening
WGS84_E2 = WGS84_F * (2.0 - WGS84_F)  # first eccentricity squared

TURN_MIN_DEG = 5.0          # decision step 3 #2: smaller changes = straight
BIN_90_LO_DEG = 45.0        # 45-135 deg  -> "~90"
BIN_180_LO_DEG = 135.0      # >135 deg    -> "~180"
DUPLICATE_M = 0.01          # consecutive points closer than 1 cm = duplicate
HOME_TOL_M = 1.0            # "starts/ends at home" if within 1 m of origin
SAMPLE_STEP_M = 0.5         # geometry check: test a point every 0.5 m

# His planner's path lengths, from his energy_estimator output (Cosme's
# Docker run, D6; Rect fleet total 68.21 Wh). 2D lengths in m. Only areas
# listed here get the length check; others print "n/a".
HIS_LENGTHS_M = {
    "rect": {1: 1187.98, 2: 1209.16, 3: 1260.03},
}
LENGTH_TOL_PCT = 0.1        # PASS if our length is within 0.1 % of his


# ---------------------------------------------------------------------------
# 2. PROJECTION  (lat/lon degrees -> local x/y metres)
# ---------------------------------------------------------------------------
# Over a few-hundred-metre field the Earth is flat to far below 1 mm per
# metre, so a local tangent-plane projection is exact enough (our simulated
# GPS noise is +/-2.5 m). At the origin latitude lat0:
#   M = a (1 - e^2) / (1 - e^2 sin^2 lat0)^1.5   north-south radius, m
#   N = a / (1 - e^2 sin^2 lat0)^0.5             east-west radius, m
#   x = (lon - lon0) [rad] * N * cos(lat0)        east, m
#   y = (lat - lat0) [rad] * M                    north, m
# Hand check for Rect (lat0 = 49.3631 deg): 1 deg latitude ~ 111,217 m,
# 1 deg longitude ~ 72,638 m (N = 6,390,457 m, cos(lat0) = 0.65126).
# The script prints both for every area.

class LocalProjection:
    def __init__(self, lat0_deg, lon0_deg):
        self.lat0 = math.radians(lat0_deg)
        self.lon0 = math.radians(lon0_deg)
        s2 = math.sin(self.lat0) ** 2
        self.m_north = WGS84_A_M * (1 - WGS84_E2) / (1 - WGS84_E2 * s2) ** 1.5
        self.n_east = WGS84_A_M / math.sqrt(1 - WGS84_E2 * s2)

    def to_xy(self, lat_deg, lon_deg):
        x = (math.radians(lon_deg) - self.lon0) * self.n_east * math.cos(self.lat0)
        y = (math.radians(lat_deg) - self.lat0) * self.m_north
        return x, y

    def metres_per_degree(self):
        """(north m per deg latitude, east m per deg longitude)."""
        k = math.pi / 180.0
        return self.m_north * k, self.n_east * math.cos(self.lat0) * k


# ---------------------------------------------------------------------------
# 3. READERS  (his file formats, as seen on Cosme's Mac)
# ---------------------------------------------------------------------------

def read_latlon_no_header(path):
    """Lines 'lat, lon' or 'lat,lon', no header."""
    pts = []
    with open(path) as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            lat, lon = (float(v) for v in line.split(","))
            pts.append((lat, lon))
    return pts


def read_path_csv(path):
    """Header 'Latitude,Longitude', one waypoint per row."""
    pts = []
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            pts.append((float(r["Latitude"]), float(r["Longitude"])))
    return pts


def open_polygon(pts):
    """Drop a repeated closing point, so each corner appears once."""
    if len(pts) > 1 and pts[0] == pts[-1]:
        return pts[:-1]
    return pts


# ---------------------------------------------------------------------------
# 4. PATH GEOMETRY  (length, turns)
# ---------------------------------------------------------------------------

def drop_duplicates(xy):
    """Remove consecutive points closer than DUPLICATE_M (zero-length legs
    have no heading). Returns (clean_points, n_removed)."""
    out = [xy[0]]
    for p in xy[1:]:
        if math.hypot(p[0] - out[-1][0], p[1] - out[-1][1]) >= DUPLICATE_M:
            out.append(p)
    return out, len(xy) - len(out)


def leg_lengths(xy):
    return [math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(xy, xy[1:])]


def turn_angles_deg(xy):
    """Heading change at each interior waypoint, 0-180 degrees."""
    angles = []
    for a, b, c in zip(xy, xy[1:], xy[2:]):
        h1 = math.atan2(b[1] - a[1], b[0] - a[0])
        h2 = math.atan2(c[1] - b[1], c[0] - b[0])
        d = math.degrees(h2 - h1)
        d = (d + 180.0) % 360.0 - 180.0      # wrap to -180..180
        angles.append(abs(d))
    return angles


def summarize(xy):
    legs = leg_lengths(xy)
    angles = turn_angles_deg(xy)
    turns = [a for a in angles if a > TURN_MIN_DEG]
    near = lambda p: math.hypot(p[0], p[1]) <= HOME_TOL_M  # noqa: E731
    return {
        "waypoints": len(xy),
        "length_m": sum(legs),
        "turns": len(turns),
        "turns_other": sum(1 for a in turns if a <= BIN_90_LO_DEG),
        "turns_90": sum(1 for a in turns if BIN_90_LO_DEG < a <= BIN_180_LO_DEG),
        "turns_180": sum(1 for a in turns if a > BIN_180_LO_DEG),
        "longest_leg_m": max(legs),
        "shortest_leg_m": min(legs),
        "starts_home": near(xy[0]),
        "ends_home": near(xy[-1]),
    }


# ---------------------------------------------------------------------------
# 5. POLYGON GEOMETRY  (inside/outside, clearance)
# ---------------------------------------------------------------------------
# Used for the wetland check (decision C) and as the D12 quality baseline
# (clearance of the unmodified path) for every area.

def point_in_polygon(p, poly):
    """Ray casting: True if point p is inside polygon poly (list of x,y)."""
    x, y = p
    inside = False
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        if (y1 > y) != (y2 > y):
            x_cross = x1 + (y - y1) * (x2 - x1) / (y2 - y1)
            if x < x_cross:
                inside = not inside
    return inside


def dist_point_segment(p, a, b):
    """Shortest distance from point p to segment a-b, m."""
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    seg2 = dx * dx + dy * dy
    if seg2 == 0.0:
        return math.hypot(p[0] - ax, p[1] - ay)
    t = max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / seg2))
    return math.hypot(p[0] - (ax + t * dx), p[1] - (ay + t * dy))


def dist_to_edges(p, poly):
    """Distance from p to the nearest polygon edge, m."""
    n = len(poly)
    return min(dist_point_segment(p, poly[i], poly[(i + 1) % n]) for i in range(n))


def sample_path(xy):
    """Points every SAMPLE_STEP_M (or closer) along the path, waypoints
    included."""
    pts = [xy[0]]
    for a, b in zip(xy, xy[1:]):
        length = math.hypot(b[0] - a[0], b[1] - a[1])
        steps = max(1, int(math.ceil(length / SAMPLE_STEP_M)))
        for k in range(1, steps + 1):
            t = k / steps
            pts.append((a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])))
    return pts


def clearance_check(xy, boundary, nfzs):
    """Signed clearances along the path, m.

    Boundary: + = inside the field by that much, - = outside.
    NFZ:      + = outside the zone by that much, - = inside.
    Returns (min_boundary_m, min_nfz_m or None, n_violating_samples).
    """
    min_b = float("inf")
    min_n = float("inf") if nfzs else None
    violations = 0
    for p in sample_path(xy):
        d = dist_to_edges(p, boundary)
        inside = point_in_polygon(p, boundary)
        min_b = min(min_b, d if inside else -d)
        bad = not inside
        for poly in nfzs:
            dn = dist_to_edges(p, poly)
            in_nfz = point_in_polygon(p, poly)
            min_n = min(min_n, -dn if in_nfz else dn)
            bad = bad or in_nfz
        violations += 1 if bad else 0
    return min_b, min_n, violations


# ---------------------------------------------------------------------------
# 6. WRITERS
# ---------------------------------------------------------------------------

def write_rows(path, header, rows):
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(header)
        w.writerows(rows)


def xy_rows(points):
    return [(f"{x:.3f}", f"{y:.3f}") for x, y in points]


# ---------------------------------------------------------------------------
# 7. MAIN
# ---------------------------------------------------------------------------

def main():
    ap = argparse.ArgumentParser(description="Export MRCPP paths to metres.")
    ap.add_argument("--area-dir", required=True,
                    help="his area results folder, e.g. .../rect or .../wetland")
    ap.add_argument("--out", default=os.path.join(HERE, "paths"),
                    help="output folder (default: drone/paths)")
    args = ap.parse_args()
    area_dir = os.path.expanduser(args.area_dir).rstrip("/")
    area = os.path.basename(area_dir).lower()
    out = os.path.expanduser(args.out)

    # --- Inputs -------------------------------------------------------------
    start = read_latlon_no_header(os.path.join(area_dir, "start_point.csv"))[0]
    zone_ll = open_polygon(read_latlon_no_header(os.path.join(area_dir, "fly_zone.csv")))
    nfz_files = sorted(glob.glob(os.path.join(area_dir, "no_fly_zone_*.csv")))
    nfz_ll = [open_polygon(read_latlon_no_header(f)) for f in nfz_files]
    with open(os.path.join(area_dir, "config.json")) as f:
        cfg = json.load(f)
    z_m = float(cfg["altitude"])

    proj = LocalProjection(*start)
    m_lat, m_lon = proj.metres_per_degree()
    print(f"Area: {area}")
    print(f"Origin (start point): lat {start[0]:.8f}, lon {start[1]:.8f}")
    print(f"Metres per degree: latitude {m_lat:,.0f} m, longitude {m_lon:,.0f} m")
    print(f"Altitude from config.json: {z_m:g} m   NFZ files: {len(nfz_files)}")

    zone_xy = [proj.to_xy(lat, lon) for lat, lon in zone_ll]
    nfz_xy = [[proj.to_xy(lat, lon) for lat, lon in poly] for poly in nfz_ll]
    xs = [p[0] for p in zone_xy]
    ys = [p[1] for p in zone_xy]
    print(f"Fly zone: {len(zone_xy)} corners, extent about "
          f"{max(xs) - min(xs):.1f} m (E-W) x {max(ys) - min(ys):.1f} m (N-S)")
    print(f"Home inside fly zone: {point_in_polygon((0.0, 0.0), zone_xy)}")
    for k, poly in enumerate(nfz_xy):
        print(f"NFZ {k}: {len(poly)} corners")
    print()

    os.makedirs(out, exist_ok=True)
    write_rows(os.path.join(out, f"{area}_fly_zone.csv"), ["x_m", "y_m"],
               xy_rows(zone_xy))
    for k, poly in enumerate(nfz_xy):
        write_rows(os.path.join(out, f"{area}_nfz_{k}.csv"), ["x_m", "y_m"],
                   xy_rows(poly))

    # --- Paths ----------------------------------------------------------------
    his_lengths = HIS_LENGTHS_M.get(area)
    summary_rows = []
    all_pass = True
    print(f"{'path':>4} {'wpts':>4} {'length_m':>9} {'his_m':>8} {'diff_%':>7} "
          f"{'len':>4} {'turns':>5} {'~90':>3} {'~180':>4} {'oth':>3} "
          f"{'home':>5} {'clr_bnd':>7} {'clr_nfz':>7} {'viol':>4}")
    for n in (1, 2, 3):
        latlon = read_path_csv(os.path.join(area_dir, "mrcpp_results", f"path_{n}.csv"))
        xy_raw = [proj.to_xy(lat, lon) for lat, lon in latlon]
        xy, n_dup = drop_duplicates(xy_raw)
        s = summarize(xy)
        min_b, min_n, viol = clearance_check(xy, zone_xy, nfz_xy)

        # Length check only where we have his numbers (Rect).
        if his_lengths:
            his = his_lengths[n]
            diff_pct = 100.0 * (s["length_m"] - his) / his
            len_ok = abs(diff_pct) <= LENGTH_TOL_PCT
            his_s = f"{his:.2f}"
            diff_s = f"{diff_pct:.3f}"
            len_s = "PASS" if len_ok else "FAIL"
        else:
            len_ok = True
            his_s, diff_s, len_s = "", "", "n/a"
        all_pass = all_pass and len_ok and viol == 0

        home = f"{'Y' if s['starts_home'] else 'N'}>{'Y' if s['ends_home'] else 'N'}"
        nfz_s = f"{min_n:7.2f}" if min_n is not None else f"{'-':>7}"
        print(f"{n:>4} {s['waypoints']:>4} {s['length_m']:9.2f} {his_s:>8} "
              f"{diff_s:>7} {len_s:>4} {s['turns']:>5} {s['turns_90']:>3} "
              f"{s['turns_180']:>4} {s['turns_other']:>3} {home:>5} "
              f"{min_b:7.2f} {nfz_s} {viol:>4}")
        if n_dup:
            print(f"      ({n_dup} duplicate point(s) removed)")

        write_rows(os.path.join(out, f"{area}_path_{n}.csv"), ["x_m", "y_m", "z_m"],
                   [(f"{x:.3f}", f"{y:.3f}", f"{z_m:.3f}") for x, y in xy])
        summary_rows.append([
            n, s["waypoints"], f"{s['length_m']:.2f}", his_s, diff_s, len_s,
            s["turns"], s["turns_90"], s["turns_180"], s["turns_other"],
            f"{s['longest_leg_m']:.2f}", f"{s['shortest_leg_m']:.2f}",
            s["starts_home"], s["ends_home"], n_dup,
            f"{min_b:.2f}", (f"{min_n:.2f}" if min_n is not None else ""), viol,
        ])

    write_rows(os.path.join(out, f"{area}_summary.csv"),
               ["path", "waypoints", "length_m", "his_length_m", "diff_pct",
                "length_check", "turns", "turns_90", "turns_180", "turns_other",
                "longest_leg_m", "shortest_leg_m", "starts_home", "ends_home",
                "duplicates_removed", "min_clear_boundary_m", "min_clear_nfz_m",
                "violations"],
               summary_rows)

    print()
    print("home    = starts at home > ends at home (Y/N)")
    print("clr_bnd = min distance inside the boundary, m (negative = outside)")
    print("clr_nfz = min distance outside any NFZ, m (negative = inside)")
    print(f"viol    = sample points (every {SAMPLE_STEP_M} m) outside the "
          "boundary or inside an NFZ")
    print("ALL CHECKS PASS" if all_pass else "SOME CHECKS FAILED (see len / viol)")
    print(f"Wrote {area}_path_1..3.csv, {area}_fly_zone.csv, "
          f"{len(nfz_xy)} NFZ file(s), {area}_summary.csv to {out}")


if __name__ == "__main__":
    main()
