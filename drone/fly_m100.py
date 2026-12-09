"""
fly_m100.py  -  build step 5 of 10: fly one M100 mission in CoppeliaSim and
log energy every 0.05 s.

WHAT THIS SCRIPT DOES
    1. Reads one path from step 3 (drone/paths/<area>_path_<N>.csv).
    2. Turns the waypoints into a flyable reference: 2 m corner cuts,
       8.39 m/s cruise, 2 m/s^2 speed-up / slow-down and corner limits (D9,
       D10). Starts and ends at rest at home.
    3. Flies the mission: take off at home (2.5 m/s), fly the loop, hover
       until settled over home, land (1.5 m/s). Decisions 5.4, 5.5.
    4. Moves the quad with a tracking controller and M100-identified tilt
       dynamics (Sa et al. 2017), capped at DJI's limits (5.2).
    5. The controller only sees a GPS estimate with slowly wandering error
       (Virágh et al. 2014 model, fixed seed) (5.6). No cheating: the drone
       never reads its true position.
    6. Calls energy_m100.py every step (D17). Energy is split by mission
       segment (takeoff / path / hover / landing) and by subsystem.
    7. Writes a per-step log + appends one summary row to results/runs.csv
       (5.7).

    CoppeliaSim only SHOWS the quad: Python advances the sim one 0.05 s step
    at a time (5.1) and places the quad each step. The motion maths lives in
    this file so every run is repeatable.

LAYERS (as in energy_m100.py)
    Simulated : motion, GPS error, mission logic (this file).
    Empirical : tilt dynamics (Sa 2017), DJI limits, Rodrigues climb/descent
                speeds, power values (energy_m100.py).
    Derived   : energy = power x dt on simulated time.

ASSUMPTIONS FLAGGED IN THIS FILE (all are parameters in section 1)
    - Outer position-controller gains (KP, KD): ours, not DJI's.
    - Vertical speed response: first-order, 0.3 s time constant.
    - Corner geometry: a circular arc whose middle passes CUT_M = 2 m inside
      the corner. This is our reading of "2 m corner deviation" in Prof.
      Newaz's estimator, not his code.
    - No aerodynamic drag in the motion (energy comes from Rodrigues, which
      already includes drag).
    - GPS error spread: GPS_SIGMA_M per axis (see section 1).
    - Heading (yaw) is known exactly (compass).

USAGE (CoppeliaSim open with drone/scenes/<area>.ttt, simulation stopped)
    python fly_m100.py --area rect --path 1
    python fly_m100.py --area rect --path 1 --no-sim     # maths only, no GUI
    python fly_m100.py --area rect --path 1 --technique racing            # a = 4
    python fly_m100.py --area rect --path 1 --technique racing --accel 3  # spare
    python fly_m100.py --area rect --path 1 --technique lod
    python fly_m100.py --area rect --path 1 --technique lod --lod-dist 20  # spare (D28)
    python fly_m100.py --area rect --path 1 --technique sleep
    python fly_m100.py --area rect --path 1 --technique allon

TECHNIQUES (build step 7)
    baseline : D9 profile, 2 m/s^2 braking / speeding up / cornering.
    racing   : decision 7.2 C, same route, limits raised to --accel
               (default 4 m/s^2; spares 3 and 5). Mission-level technique
               (Jaiem): changes the trajectory, saves through shorter time.
    lod      : D19 + decision 7.8 A. Two device levels by distance to the
               nearest hazard edge (fly-zone border or no-fly zone), measured
               from the GPS estimate only. Near (< --lod-dist, default
               12.5 m) = baseline devices; far = 2 Guidance sensors +
               Manifold at idle. Predictive wake: near if the GPS position
               OR the GPS position 0.5 s ahead (GPS speed x 0.5 s) is within
               the distance, so sensors are fully on before 12.5 m.
               Decision 7.9 B: GPS margin --lod-margin (default 2.5 m), so
               sensors go low only at >= 15 m by GPS.
               Takeoff, hover and landing always near. System-level technique
               (Jaiem): same trajectory as baseline (2 m/s^2).
               Guidance per-sensor power-off is a FLAGGED assumption (D19).
    sleep    : D21 + decision 7.10 A. X3 camera (11 -> 9 W) and the Manifold
               image-processing task (1 W -> 0) sleep outside the mapping
               lanes. Lanes = legs at least SLEEP_LANE_FRAC of the longest
               leg (from the mission plan the drone carries). Awake while
               the planned route is within SLEEP_LANE_TOL_M of a lane, woken
               SLEEP_WAKE_LEAD_S early; a gap shorter than --min-sleep
               (default 2 s, batch-then-sleep rule) stays awake. Switching
               follows the mission timeline (path clock), not GPS: the
               camera is payload, not safety. Takeoff, hover, landing asleep.
               System-level technique (Jaiem): same trajectory as baseline.
    allon    : decision 7.12 A. racing (4 m/s^2) + lod + sleep in one flight.
               Device settings stack per step (LOD sensors/Manifold idle +
               camera asleep); sleep windows come from the racing timeline.
    Energy now includes the thrust factor (energy_m100.py, decision 7.3 C):
    the drone's true horizontal acceleration is passed in every step, so
    braking, speeding up and cornering cost extra thrust, baseline included.

Units: SI (m, s, m/s, m/s^2, rad internally, degrees only in the log).
Standard library + coppeliasim_zmqremoteapi_client (not needed for --no-sim).
"""

import argparse
import bisect
import csv
import datetime
import math
import os
import random
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from energy_m100 import M100, EnergyModel, State  # noqa: E402
# Same hazard geometry as the quality scoring (step 6), so LOD and the
# clearance metric measure "edge" identically.
from metrics_m100 import read_xy, signed_clearance, dist_point_segment  # noqa: E402


# ---------------------------------------------------------------------------
# 1. SETTINGS  (every number: unit + source or "ASSUMPTION")
# ---------------------------------------------------------------------------

DT_S = 0.05              # sim step, s (D27, D14)
N_SUB = 10               # physics sub-steps per sim step (0.005 s each),
                         # so the 5 rad/s tilt dynamics integrate accurately
G_MPS2 = 9.81

# --- Mission profile --------------------------------------------------------
V_CRUISE_MPS = 8.39      # D10: Prof. Newaz's estimator speed
A_LONG_MPS2 = 2.0        # D9: speed-up / slow-down limit (his estimator)
A_LAT_MPS2 = 2.0         # D9: corner (sideways) limit, same 2 m/s^2
CUT_M = 2.0              # D9: corner cut. ASSUMPTION on geometry, see top
STRAIGHT_DEG = 5.0       # step 3 #2: heading change below this = straight
DS_REF_M = 0.1           # reference sampling, m
R_MIN_M = 1.0            # hairpin rule (Dec 6, our choice): a corner whose
                         # arc would be tighter than 1 m radius becomes
                         # "stop at the waypoint, turn, go" (no arc)
J_MAX = 8.0              # jerk limit, m/s^3 (Dec 6): the baseline's own S-curve
                         # (2 m/s^2 swing in 0.5 s each way). Harder settings
                         # ramp longer: T = max(T_RAMP_S, 2 a / J_MAX)
YAW_ALIGN_DEG = 10.0     # stop-and-turn: go once facing the next leg within 10 deg
T_RAMP_S = 0.5           # decision 7.6 A: acceleration ramps in/out over
                         # ~0.5 s ("S-curve"), matching the M100's measured
                         # tilt response (Sa et al. 2017: ~0.5 s to a new tilt)

V_CLIMB_MPS = 2.5        # 5.5 A: Rodrigues et al. 2021 takeoff speed
V_DESCENT_MPS = 1.5      # 5.5 A: Rodrigues et al. 2021 landing speed
HOVER_SETTLE_M = 0.5     # path done -> land once GPS says within 0.5 m of
HOVER_SETTLE_MPS = 0.3   #   home and slower than 0.3 m/s (our choice)
HOVER_MAX_S = 10.0       #   or after 10 s, whichever comes first

# --- DJI M100 limits (5.2 A), DJI M100 spec page -----------------------------
MAX_TILT_RAD = math.radians(35.0)
MAX_YAW_RATE_RADPS = math.radians(150.0)
MAX_CLIMB_MPS = 5.0
MAX_DESCENT_MPS = 4.0
MAX_SPEED_MPS = 17.0     # GPS mode

# --- Tilt dynamics: Sa et al. 2017, arXiv 1701.08623, Table II (M100) ------
# Second order: theta'' = wn^2 * (K * theta_cmd - theta) - 2 * zeta * wn * theta'
PITCH = {"zeta": 0.573, "wn": 5.24, "K": 1.052}   # forward tilt
ROLL = {"zeta": 0.512, "wn": 5.20, "K": 0.975}    # sideways tilt

# --- Outer position controller (ASSUMPTION, swept in spares) ---------------
# a_cmd = a_ref + KP * (p_ref - p_gps) + KD * (v_ref - v_gps)
# KP = wn^2 and KD = 2*zeta*wn with wn = 1 rad/s, zeta = 0.9: well below the
# 5.2 rad/s tilt loop, so the two loops do not fight.
KP = 1.0                 # 1/s^2
KD = 1.8                 # 1/s
KZ = 1.0                 # 1/s, altitude: vz_cmd = vz_ref + KZ * (z_ref - z_gps)
TAU_VZ_S = 0.3           # ASSUMPTION: vertical speed follows command, 0.3 s

# --- GPS error (5.6 B): Virágh et al. 2014, arXiv 1310.3601, Appendix B ----
# Per axis:  e'' = -D * e - LAM * e' + noise   (slowly wandering error,
# pulled back toward the true position). LAM and D set HOW it wanders
# (Virágh's fitted values as we read them); GPS_SIGMA_M sets HOW FAR.
GPS_LAM = 0.1            # 1/s  (Virágh lambda_s)
GPS_D = math.sqrt(0.2 * 0.005) / 3.0   # 1/s^2 ~= 0.0105 (Virágh D_s,
                                       # our reading of the units)
# Spread. Decision 5.8 C: 1.02 m core runs, one spare at 2.1 m
# (--gps-sigma 2.1 = Virágh "2.5 m median" reading). DJI "hover accuracy
# +/-2.5 m" read as 95% of horizontal errors within 2.5 m. For a 2D normal
# error, 95% radius = 2.448 * sigma -> sigma = 2.5 / 2.448 = 1.02 m per axis.
GPS_SIGMA_M = 1.02
# Vertical: DJI +/-0.5 m read the same way (1D, 95% = 1.96 sigma).
GPS_SIGMA_Z_M = 0.5 / 1.96

# --- Devices in the baseline (all on, D26) ----------------------------------
BASELINE_DEVICES = dict(guidance_on=5, camera_awake=True, lod_far=False)

# --- LOD (D19, decision 7.8 A) ----------------------------------------------
LOD_DIST_M = 12.5            # near if within this of a hazard edge (D19)
LOD_LOOKAHEAD_S = 0.5        # wake delay assumed in D19 -> predict this far ahead
# Decision 7.9 B: GPS margin. Sensors go low only if GPS says >= LOD_DIST_M +
# margin, so the TRUE distance stays >= LOD_DIST_M while GPS error is within
# DJI's 95% bound (+/-2.5 m, same source as GPS_SIGMA_M). Margin 0 = first
# LOD run (true closest 11.41 m, check FAIL).
LOD_GPS_MARGIN_M = 2.5
LOD_FAR_DEVICES = dict(guidance_on=2, camera_awake=True, lod_far=True)

# --- Sleeping (D21, decision 7.10 A) ----------------------------------------
SLEEP_LANE_FRAC = 0.8        # a leg is a mapping lane if >= 80% of the longest leg
SLEEP_LANE_TOL_M = 1.0       # route counts as "on a lane" within this of the lane line
SLEEP_WAKE_LEAD_S = 0.5      # wake this long before the route enters a lane
MIN_SLEEP_S = 2.0            # batch-then-sleep: shorter gaps stay awake

# --- All-on (decision 7.12 A) -------------------------------------------------
ALLON_ACCEL_MPS2 = 4.0       # racing setting used in the combined run
_LOADS = State().manifold_load
SLEEP_DEVICES = dict(guidance_on=5, camera_awake=False, lod_far=False,
                     manifold_load={**_LOADS, "image_processing": 0.0})

# --- Visual only --------------------------------------------------------------
QUAD_VIS_Z_OFFSET_M = 0.3   # model origin sits 0.3 m above its feet (step 4)

# --- Prof. Newaz reference for the pass check (D8, D11) ---------------------
# His Table I Rect fleet total (3 drones) = 68.21 Wh -> 22.74 Wh per path on
# average. The real comparison (sum of 3 paths) is step 8.
HIS_RECT_FLEET_WH = 68.21


# ---------------------------------------------------------------------------
# 2. SMALL HELPERS
# ---------------------------------------------------------------------------

def wrap_pi(a):
    """Angle to (-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def read_hazards(paths_dir, area):
    """Fly-zone polygon and no-fly-zone polygons (step 3 files)."""
    fn = os.path.join(paths_dir, f"{area}_fly_zone.csv")
    if not os.path.exists(fn):
        sys.exit(f"Fly-zone file not found: {fn}")
    field = read_xy(fn)
    nfzs, k = [], 0
    while os.path.exists(os.path.join(paths_dir, f"{area}_nfz_{k}.csv")):
        nfzs.append(read_xy(os.path.join(paths_dir, f"{area}_nfz_{k}.csv")))
        k += 1
    return field, nfzs


def awake_windows(ref, wps, min_sleep_s):
    """Path-clock intervals (t0, t1) when the camera is awake (sleep technique).

    Awake while the planned route is within SLEEP_LANE_TOL_M of a mapping
    lane, starting SLEEP_WAKE_LEAD_S early; gaps between lanes shorter than
    min_sleep_s are merged (stay awake). Before the first and after the last
    lane the camera sleeps (those gaps join takeoff / landing).
    """
    legs = [(wps[i], wps[i + 1]) for i in range(len(wps) - 1)]
    lens = [math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in legs]
    lanes = [lg for lg, L in zip(legs, lens) if L >= SLEEP_LANE_FRAC * max(lens)]
    on = [min(dist_point_segment(p, a, b) for a, b in lanes) <= SLEEP_LANE_TOL_M
          for p in ref["p"]]
    win, start = [], None
    for t, o in zip(ref["t"], on):
        if o and start is None:
            start = t
        elif not o and start is not None:
            win.append([start, t])
            start = None
    if start is not None:
        win.append([start, ref["t"][-1]])
    for w_ in win:
        w_[0] = max(0.0, w_[0] - SLEEP_WAKE_LEAD_S)
    merged = []
    for w_ in win:
        if merged and w_[0] - merged[-1][1] < min_sleep_s:
            merged[-1][1] = max(merged[-1][1], w_[1])
        else:
            merged.append(w_)
    return merged, len(lanes)


def read_path(paths_dir, area, n):
    """Waypoints (x, y) and altitude z from a step 3 CSV."""
    fn = os.path.join(paths_dir, f"{area}_path_{n}.csv")
    if not os.path.exists(fn):
        sys.exit(f"Path file not found: {fn}")
    with open(fn, newline="") as f:
        rows = list(csv.DictReader(f))
    xy = [(float(r["x_m"]), float(r["y_m"])) for r in rows]
    z = float(rows[0]["z_m"])
    clean = [xy[0]]
    for p in xy[1:]:                       # drop repeated points
        if math.hypot(p[0] - clean[-1][0], p[1] - clean[-1][1]) > 1e-6:
            clean.append(p)
    return clean, z


# ---------------------------------------------------------------------------
# 3. REFERENCE TRAJECTORY  (where the drone SHOULD be at each time)
# ---------------------------------------------------------------------------
# a) Geometry: each corner becomes a circular arc whose middle sits CUT_M
#    inside the corner. If the neighbouring legs are too short (8 m lane
#    ends), the arc shrinks to fit. A near-U-turn (no room for an arc)
#    stays a sharp corner and the drone stops there.
# b) Speed limits: cruise speed on straights, sqrt(A_LAT * r) on arcs,
#    0 at sharp corners and at both ends (start and finish at rest).
# c) Forward pass (speed-up limit) + backward pass (slow-down limit), the
#    usual time-optimal profile under an acceleration limit.
#    Decision 7.4 B, "friction circle": braking / speeding up and cornering
#    share ONE budget. At each point the curve uses v^2 * curvature; only
#    sqrt(a^2 - (v^2 * curvature)^2) is left for braking or speeding up.
#    So the drone finishes braking before a curve and speeds up after it,
#    and the combined acceleration never exceeds the limit. Same rule for
#    baseline (2 m/s^2) and racing (4 m/s^2).
# d) Time stamps from distance / average speed. Velocity and acceleration
#    vectors become the controller's "feed-forward".

def _unit(a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    L = math.hypot(dx, dy)
    return (dx / L, dy / L), L


def build_reference(wps, v_max, a_long, a_lat):
    n = len(wps)
    dirs, lens = [], []
    for i in range(n - 1):
        d, L = _unit(wps[i], wps[i + 1])
        dirs.append(d)
        lens.append(L)

    # Corner arcs: tangent length t, radius r, turn angle th, side sgn.
    corner = [None] * n
    for k in range(1, n - 1):
        din, dout = dirs[k - 1], dirs[k]
        dot = clamp(din[0] * dout[0] + din[1] * dout[1], -1.0, 1.0)
        th = math.acos(dot)                       # heading change, rad
        if th < math.radians(STRAIGHT_DEG):
            continue                              # counts as straight
        sgn = 1.0 if din[0] * dout[1] - din[1] * dout[0] > 0 else -1.0
        alpha = (math.pi - th) / 2.0              # half the inside angle
        if alpha < 1e-3:
            corner[k] = {"sharp": True}
            continue
        r = CUT_M * math.sin(alpha) / (1.0 - math.sin(alpha))
        t = r / math.tan(alpha)
        t = min(t, 0.5 * lens[k - 1], 0.5 * lens[k])   # fit short legs
        r = t * math.tan(alpha)
        if r < R_MIN_M:                           # hairpin: stop and turn
            corner[k] = {"sharp": True}
            continue
        corner[k] = {"sharp": False, "t": t, "r": r, "th": th, "sgn": sgn}

    pts, vlim, curv = [], [], []

    def add(p, v, kappa):
        if pts and math.hypot(p[0] - pts[-1][0], p[1] - pts[-1][1]) < 1e-6:
            vlim[-1] = min(vlim[-1], v)
            return
        pts.append(p)
        vlim.append(v)
        curv.append(kappa)

    add(wps[0], 0.0, 0.0)                         # start at rest
    for k in range(n - 1):
        d = dirs[k]
        c0 = corner[k] if k > 0 else None
        c1 = corner[k + 1] if k + 1 < n - 1 else None
        t0 = c0["t"] if c0 and not c0["sharp"] else 0.0
        t1 = c1["t"] if c1 and not c1["sharp"] else 0.0
        a = (wps[k][0] + d[0] * t0, wps[k][1] + d[1] * t0)
        L = lens[k] - t0 - t1
        m = max(1, int(math.ceil(L / DS_REF_M)))
        for j in range(1, m + 1):                 # straight part
            s = L * j / m
            add((a[0] + d[0] * s, a[1] + d[1] * s), v_max, 0.0)
        if c1 is None:
            continue
        if c1["sharp"]:
            vlim[-1] = 0.0                        # stop at the corner
            continue
        # Arc around centre c, from the end of this leg to the next leg.
        r, th, sgn = c1["r"], c1["th"], c1["sgn"]
        nrm = (-d[1] * sgn, d[0] * sgn)           # towards the centre
        p0 = pts[-1]
        c = (p0[0] + nrm[0] * r, p0[1] + nrm[1] * r)
        phi0 = math.atan2(p0[1] - c[1], p0[0] - c[0])
        v_arc = min(v_max, math.sqrt(a_lat * r))      # true corner limit
        m = max(2, int(math.ceil(r * th / DS_REF_M)))
        for j in range(1, m + 1):
            phi = phi0 + sgn * th * j / m
            add((c[0] + r * math.cos(phi), c[1] + r * math.sin(phi)), v_arc, 1.0 / r)
    vlim[-1] = 0.0                                # finish at rest

    # Distances between samples.
    N = len(pts)
    ds = [0.0] + [math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1])
                  for i in range(1, N)]
    # Speed plan in three parts (decisions 7.4 B, 7.6 A, hairpin fix):
    #   plan_passes : forward / backward passes, braking + cornering share
    #                 one budget (friction circle), under a per-point cap.
    #   smooth      : S-curve. Average v^2 over +/- h metres, separately for
    #                 each stretch between stops (path ends and hairpins),
    #                 mirrored at each stop so every stop stays at 0 m/s.
    #   loop        : wherever the smoothed speed exceeds a point's true
    #                 limit (curve or stop), lower the cap there and redo,
    #                 up to 20 rounds. No sudden cut-off.
    def a_left(v_mps, kappa):
        """Acceleration left for braking / speeding up after cornering."""
        a_corner = v_mps * v_mps * kappa
        return math.sqrt(max(a_long * a_long - a_corner * a_corner, 0.0))

    def plan_passes(cap):
        v = list(cap)
        v[0] = 0.0
        for i in range(1, N):
            k = max(curv[i - 1], curv[i])        # conservative over the step
            v[i] = min(v[i], math.sqrt(v[i - 1] ** 2 + 2 * a_left(v[i - 1], k) * ds[i]))
        for i in range(N - 2, -1, -1):
            k = max(curv[i], curv[i + 1])
            v[i] = min(v[i], math.sqrt(v[i + 1] ** 2 + 2 * a_left(v[i + 1], k) * ds[i + 1]))
        return v

    s_cum = [0.0] * N
    for i in range(1, N):
        s_cum[i] = s_cum[i - 1] + ds[i]
    T_eff = max(T_RAMP_S, 2.0 * a_long / J_MAX)
    h = 0.5 * v_max * T_eff                       # half window, m
    true_v2 = [x * x for x in vlim]               # true limit per point
    stops = [i for i in range(N) if vlim[i] == 0.0]
    if stops[0] != 0:
        stops.insert(0, 0)
    if stops[-1] != N - 1:
        stops.append(N - 1)

    def smooth(v):
        v2 = [x * x for x in v]
        out = [0.0] * N
        for a_i, b_i in zip(stops, stops[1:]):
            if b_i - a_i < 2:
                continue
            s0, L = s_cum[a_i], s_cum[b_i] - s_cum[a_i]
            idx = list(range(a_i, b_i + 1))
            sl = [s_cum[i] - s0 for i in idx]
            F = [0.0] * len(idx)                  # integral of v^2 ds
            for k in range(1, len(idx)):
                F[k] = F[k - 1] + 0.5 * (v2[idx[k - 1]] + v2[idx[k]]) * (sl[k] - sl[k - 1])

            def F_at(x):
                x = clamp(x, 0.0, L)
                j = min(max(1, bisect.bisect_left(sl, x)), len(sl) - 1)
                span = sl[j] - sl[j - 1]
                w = (x - sl[j - 1]) / span if span > 0 else 0.0
                return F[j - 1] + w * (F[j] - F[j - 1])

            def G(x):                             # odd extension at both stops
                if x < 0.0:
                    return F_at(-x)
                if x > L:
                    return F_at(2.0 * L - x)
                return F_at(x)

            hh = min(h, 0.5 * L)                  # short stretch: smaller window
            for k in range(1, len(idx) - 1):
                x = sl[k]
                out[idx[k]] = max((G(x + hh) - G(x - hh)) / (2.0 * hh), 0.0)
        return out

    cap2 = list(true_v2)
    for _round in range(20):
        v = plan_passes([math.sqrt(c) for c in cap2])
        v2s = smooth(v)
        worst = 0.0
        lower = {}                                # point -> how much to lower cap
        for i in range(N):
            ex = v2s[i] - true_v2[i]
            if ex > 1e-4:
                worst = max(worst, ex)
                # Lower the cap over the whole smoothing window around i, so
                # the averaged speed at i actually comes down next round.
                j0 = bisect.bisect_left(s_cum, s_cum[i] - h)
                j1 = bisect.bisect_right(s_cum, s_cum[i] + h)
                for j in range(j0, j1):
                    lower[j] = max(lower.get(j, 0.0), 1.5 * ex)
        if worst <= 1e-4:
            break
        for j, d in lower.items():
            cap2[j] = max(cap2[j] - d, 0.0)
    else:
        print(f"  WARNING: speed plan still {math.sqrt(worst):.3f} m/s over a limit "
              "after 20 rounds (clipped)")
    v = [math.sqrt(min(v2s[i], true_v2[i])) for i in range(N)]
    for i in stops:
        v[i] = 0.0

    # Time stamps.
    t = [0.0] * N
    for i in range(1, N):
        t[i] = t[i - 1] + ds[i] / max(0.5 * (v[i - 1] + v[i]), 0.05)
    # Velocity vectors along the path.
    vel = []
    for i in range(N):
        j0, j1 = (i, i + 1) if i < N - 1 else (i - 1, i)
        (ux, uy), _ = _unit(pts[j0], pts[j1])
        vel.append((v[i] * ux, v[i] * uy))
    # Acceleration vectors (central difference in time).
    acc = []
    for i in range(N):
        j0, j1 = max(0, i - 1), min(N - 1, i + 1)
        dt = t[j1] - t[j0]
        acc.append(((vel[j1][0] - vel[j0][0]) / dt, (vel[j1][1] - vel[j0][1]) / dt)
                   if dt > 1e-9 else (0.0, 0.0))
    # Check value: largest combined acceleration along the planned route,
    # from the exact profile (corner v^2*curvature and along-track dv/dt).
    a_max_ref = 0.0
    ta, aa, ok = [], [], []                      # along-route acceleration vs time
    for i in range(1, N):
        dt = t[i] - t[i - 1]
        a_along = (v[i] - v[i - 1]) / dt if dt > 1e-9 else 0.0
        a_corner = v[i] ** 2 * curv[i]
        a_max_ref = max(a_max_ref, math.hypot(a_along, a_corner))
        ta.append(0.5 * (t[i] + t[i - 1]))
        aa.append(a_along)
        # Points next to a stop are skipped: the drone brakes to 0 and leaves
        # the other way (sign flip along the route, but the stop-and-turn
        # pause separates the two).
        ok.append(min(abs(s_cum[i] - s_cum[j]) for j in stops) >= 0.5)
    # Largest change of braking / speeding-up acceleration, m/s^3, measured
    # over 0.1 s windows so the 0.1 m sampling does not dominate.
    jerk_max, j = 0.0, 0
    for i in range(len(ta)):
        while j < len(ta) - 1 and ta[j] < ta[i] + 0.1:
            j += 1
        if ok[i] and ok[j] and ta[j] > ta[i]:
            jerk_max = max(jerk_max, abs(aa[j] - aa[i]) / (ta[j] - ta[i]))
    stop_t = sorted(t[i] for i in stops if i < N - 1)   # start + hairpins
    return {"t": t, "p": pts, "v": vel, "a": acc, "curv": curv, "stop_t": stop_t,
            "length_m": sum(ds), "duration_s": t[-1], "a_max_ref": a_max_ref,
            "jerk_max_ref": jerk_max, "t_ramp_s": T_eff}


def heading_after(ref, tau):
    """Direction the reference moves in just after time tau (rad)."""
    p0 = sample_reference(ref, tau)[0]
    for k in range(1, 200):
        p1 = sample_reference(ref, tau + 0.05 * k)[0]
        if math.hypot(p1[0] - p0[0], p1[1] - p0[1]) > 0.2:
            return math.atan2(p1[1] - p0[1], p1[0] - p0[0])
    return None


def sample_reference(ref, tau):
    """Reference position, velocity, acceleration, curvature at time tau."""
    t = ref["t"]
    if tau >= t[-1]:
        return ref["p"][-1], (0.0, 0.0), (0.0, 0.0), 0.0
    i = max(1, bisect.bisect_right(t, tau))
    w = (tau - t[i - 1]) / (t[i] - t[i - 1])

    def lerp(a, b):
        return (a[0] + w * (b[0] - a[0]), a[1] + w * (b[1] - a[1]))
    return (lerp(ref["p"][i - 1], ref["p"][i]), lerp(ref["v"][i - 1], ref["v"][i]),
            lerp(ref["a"][i - 1], ref["a"][i]), ref["curv"][i])


# ---------------------------------------------------------------------------
# 4. GPS ERROR  (Virágh et al. 2014, one instance per axis)
# ---------------------------------------------------------------------------

class GpsAxisError:
    """Slowly wandering error e(t) with steady spread sigma (m).

    e'' = -D e - LAM e' + white noise of intensity q = 2 LAM D sigma^2,
    which gives std(e) = sigma and std(e') = sigma * sqrt(D) (~0.1 m/s).
    Integrated with Euler-Maruyama (as Virágh did). Starts already "warm"
    (random draw from the steady spread), so there is no start-up artefact.
    """

    def __init__(self, rng, sigma_m):
        self.rng = rng
        self.q = 2.0 * GPS_LAM * GPS_D * sigma_m ** 2
        self.e = rng.gauss(0.0, sigma_m)
        self.ed = rng.gauss(0.0, sigma_m * math.sqrt(GPS_D))

    def step(self, dt):
        self.ed += (-GPS_D * self.e - GPS_LAM * self.ed) * dt \
            + math.sqrt(self.q * dt) * self.rng.gauss(0.0, 1.0)
        self.e += self.ed * dt
        return self.e, self.ed


# ---------------------------------------------------------------------------
# 5. QUAD MOTION  (true state; tilt dynamics; DJI caps)
# ---------------------------------------------------------------------------

class Quad:
    """True state of the drone. The controller never reads this directly."""

    def __init__(self):
        self.x = self.y = self.z = 0.0
        self.vx = self.vy = self.vz = 0.0
        self.yaw = 0.0
        self.pitch = self.pitch_d = 0.0   # forward tilt, rad (+ = speeds up forward)
        self.roll = self.roll_d = 0.0     # sideways tilt, rad (+ = pushes left)
        self.caps = {"tilt": 0, "climb": 0, "descent": 0, "speed": 0}
        self.yaw_limited_steps = 0

    def advance(self, a_cmd_w, vz_cmd, yaw_cmd, dt, on_ground):
        """Move the quad forward by dt (one sim step)."""
        # --- Yaw: turn toward the command at no more than 150 deg/s ---------
        dyaw = wrap_pi(yaw_cmd - self.yaw)
        lim = MAX_YAW_RATE_RADPS * dt
        if abs(dyaw) > lim:
            self.yaw_limited_steps += 1            # normal at start-up, logged
        self.yaw = wrap_pi(self.yaw + clamp(dyaw, -lim, lim))

        # --- Vertical speed command, capped at DJI climb/descent ------------
        if vz_cmd > MAX_CLIMB_MPS:
            self.caps["climb"] += 1
        if vz_cmd < -MAX_DESCENT_MPS:
            self.caps["descent"] += 1
        vz_cmd = clamp(vz_cmd, -MAX_DESCENT_MPS, MAX_CLIMB_MPS)

        # --- World acceleration command -> body tilt commands ---------------
        cy, sy = math.cos(self.yaw), math.sin(self.yaw)
        a_fwd = cy * a_cmd_w[0] + sy * a_cmd_w[1]
        a_lat = -sy * a_cmd_w[0] + cy * a_cmd_w[1]
        pitch_cmd = math.atan2(a_fwd, G_MPS2)      # tilt needed for that accel
        roll_cmd = math.atan2(a_lat, G_MPS2)
        pitch_cmd = clamp(pitch_cmd, -MAX_TILT_RAD, MAX_TILT_RAD)
        roll_cmd = clamp(roll_cmd, -MAX_TILT_RAD, MAX_TILT_RAD)
        if on_ground:                               # no sliding on the pad
            pitch_cmd = roll_cmd = 0.0

        h = dt / N_SUB
        tilt_capped = False
        for _ in range(N_SUB):
            # Tilt dynamics (Sa 2017): second order toward K * command.
            for ax, prm, cmd in (("pitch", PITCH, pitch_cmd), ("roll", ROLL, roll_cmd)):
                th, thd = getattr(self, ax), getattr(self, ax + "_d")
                thdd = prm["wn"] ** 2 * (prm["K"] * cmd - th) - 2 * prm["zeta"] * prm["wn"] * thd
                thd += thdd * h
                th += thd * h
                # Decision 7.6 A: the ACTUAL tilt is held at 35 deg, as the
                # M100's attitude controller does (the command cap alone let
                # overshoot reach -43 deg).
                if abs(th) > MAX_TILT_RAD:
                    th = math.copysign(MAX_TILT_RAD, th)
                    thd = 0.0
                    tilt_capped = True
                setattr(self, ax, th)
                setattr(self, ax + "_d", thd)
            # Tilt -> horizontal acceleration (altitude held, no drag).
            if on_ground:
                ax_w = ay_w = 0.0
                self.vx = self.vy = 0.0
            else:
                af, al = G_MPS2 * math.tan(self.pitch), G_MPS2 * math.tan(self.roll)
                ax_w, ay_w = cy * af - sy * al, sy * af + cy * al
            self.vx += ax_w * h
            self.vy += ay_w * h
            self.x += self.vx * h
            self.y += self.vy * h
            # Vertical: first-order response to the speed command.
            self.vz += (vz_cmd - self.vz) * h / TAU_VZ_S
            self.z += self.vz * h
            if self.z < 0.0:                        # ground contact
                self.z = 0.0
                self.vz = max(self.vz, 0.0)
        if tilt_capped:
            self.caps["tilt"] += 1                  # steps where actual tilt hit 35 deg
        if math.hypot(self.vx, self.vy) > MAX_SPEED_MPS:
            self.caps["speed"] += 1

    def matrix(self):
        """3x4 pose matrix (row-major, 12 numbers) for CoppeliaSim.

        R = Rz(yaw) * Ry(pitch) * Rx(-roll): nose-down pitch speeds up
        forward, roll toward +y (left) pushes left.
        """
        cz, sz = math.cos(self.yaw), math.sin(self.yaw)
        cb, sb = math.cos(self.pitch), math.sin(self.pitch)
        ca, sa = math.cos(-self.roll), math.sin(-self.roll)
        Rz = [[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]]
        Ry = [[cb, 0, sb], [0, 1, 0], [-sb, 0, cb]]
        Rx = [[1, 0, 0], [0, ca, -sa], [0, sa, ca]]

        def mm(A, B):
            return [[sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)]
                    for i in range(3)]
        R = mm(mm(Rz, Ry), Rx)
        p = (self.x, self.y, self.z + QUAD_VIS_Z_OFFSET_M)
        return [R[0][0], R[0][1], R[0][2], p[0],
                R[1][0], R[1][1], R[1][2], p[1],
                R[2][0], R[2][1], R[2][2], p[2]]


# ---------------------------------------------------------------------------
# 6. COPPELIASIM LINK  (only used without --no-sim)
# ---------------------------------------------------------------------------
# Call names follow the ZeroMQ remote API for CoppeliaSim 4.x. Two details
# changed between versions (where stepping lives, argument order of
# setObjectMatrix), so each is tried once at start-up and the working form
# is kept. A failure prints which call failed.

class SimLink:
    def __init__(self):
        from coppeliasim_zmqremoteapi_client import RemoteAPIClient
        print("Connecting to CoppeliaSim (it must be open with the scene) ...")
        self.client = RemoteAPIClient()
        try:
            self.sim = self.client.require("sim")
        except AttributeError:
            self.sim = self.client.getObject("sim")
        sim = self.sim
        if sim.getSimulationState() != sim.simulation_stopped:
            sys.exit("Simulation is running: press Stop in CoppeliaSim and re-run.")
        try:
            self.quad = sim.getObject("/Quad")
        except Exception:  # noqa: BLE001
            sys.exit("No /Quad in the open scene. Open drone/scenes/<area>.ttt first.")
        dt = sim.getSimulationTimeStep()
        if abs(dt - DT_S) > 1e-6:
            sys.exit(f"CoppeliaSim time step is {dt} s, expected {DT_S} s. "
                     "Set it in the simulation settings (dt = 50 ms) and re-run.")
        # Stepping mode (5.1): the sim only advances when we call step().
        try:
            sim.setStepping(True)
            self._step = sim.step
        except Exception:  # noqa: BLE001  (older client style)
            self.client.setStepping(True)
            self._step = self.client.step
        self._set_matrix = None

    def start(self):
        self.sim.startSimulation()

    def place(self, m12):
        sim = self.sim
        if self._set_matrix is None:               # find the argument order once
            try:
                sim.setObjectMatrix(self.quad, m12, sim.handle_world)
                self._set_matrix = lambda m: sim.setObjectMatrix(self.quad, m, sim.handle_world)
                return
            except Exception:  # noqa: BLE001
                sim.setObjectMatrix(self.quad, sim.handle_world, m12)
                self._set_matrix = lambda m: sim.setObjectMatrix(self.quad, sim.handle_world, m)
                return
        self._set_matrix(m12)

    def step(self):
        self._step()

    def sim_time(self):
        return self.sim.getSimulationTime()

    def stop(self):
        sim = self.sim
        sim.stopSimulation()
        t0 = time.time()
        while sim.getSimulationState() != sim.simulation_stopped and time.time() - t0 < 5:
            time.sleep(0.05)
        try:
            sim.setStepping(False)
        except Exception:  # noqa: BLE001
            pass


# ---------------------------------------------------------------------------
# 7. MISSION LOOP
# ---------------------------------------------------------------------------

LOG_COLUMNS = [
    "t_s", "segment", "phase",
    "ref_x_m", "ref_y_m", "ref_z_m", "ref_curv_1pm",
    "x_m", "y_m", "z_m", "gps_x_m", "gps_y_m", "gps_z_m",
    "vx_mps", "vy_mps", "vz_mps", "speed_mps", "accel_mps2",
    "pitch_deg", "roll_deg", "yaw_deg",
    "track_err_gps_m", "track_err_true_m",
    "p_propulsion_w", "p_turns_w", "p_manifold_w", "p_guidance_w", "p_camera_w",
    "p_total_w", "e_total_wh", "lod_far", "edge_dist_gps_m", "camera_awake",
    "caps_tilt", "caps_climb", "caps_descent", "caps_speed", "events",
]
SEGMENTS = ("takeoff", "path", "hover", "landing")


def fly(args):
    area = args.area.lower()
    wps, alt = read_path(args.paths_dir, area, args.path)
    if args.alt is not None:
        alt = args.alt
    ref = build_reference(wps, args.speed, args.accel, args.accel)
    print(f"{area} path {args.path} [{args.technique}]: {len(wps)} waypoints, "
          f"altitude {alt:g} m, reference {ref['length_m']:.1f} m, "
          f"{ref['duration_s']:.1f} s at {args.speed:g} m/s, "
          f"accel/corner limit {args.accel:g} m/s^2")
    print(f"  planned route: max combined acceleration {ref['a_max_ref']:.2f} m/s^2 "
          f"(limit {args.accel:g}, braking + cornering share one budget)")
    print(f"  planned route: max change of braking/speed-up acceleration "
          f"{ref['jerk_max_ref']:.1f} m/s^3 (S-curve ramp {ref['t_ramp_s']:g} s; "
          f"an instant switch would be ~{args.accel / 0.1:.0f})")

    rng = random.Random(args.seed)
    gps = [GpsAxisError(rng, args.gps_sigma), GpsAxisError(rng, args.gps_sigma),
           GpsAxisError(rng, GPS_SIGMA_Z_M)]

    lod_on = args.technique in ("lod", "allon")
    field, nfzs = read_hazards(args.paths_dir, area) if lod_on else (None, None)
    lod = {"far_s": 0.0, "switches": 0, "prev_far": False,
           "min_true_clear_far": float("inf")}

    sleep_on = args.technique in ("sleep", "allon")
    if sleep_on:
        wins, n_lanes = awake_windows(ref, wps, args.min_sleep)
        print(f"  sleep: {n_lanes} mapping lanes, {len(wins)} awake windows on the path "
              f"(min sleep {args.min_sleep:g} s, wake {SLEEP_WAKE_LEAD_S:g} s early)")
    slp = {"asleep_s": 0.0, "path_asleep_s": 0.0, "switches": 0, "prev_awake": False}

    quad = Quad()
    total = EnergyModel(M100)
    seg_models = {s: EnergyModel(M100) for s in SEGMENTS}

    os.makedirs(args.results_dir, exist_ok=True)
    tech_tag = args.technique
    if args.technique == "allon":
        if args.accel != ALLON_ACCEL_MPS2:
            tech_tag += f"-a{args.accel:g}"      # plain "allon" = racing at 4
    elif args.technique == "racing" or args.accel != A_LONG_MPS2:
        tech_tag += f"-a{args.accel:g}"          # e.g. racing-a4
    if lod_on and args.lod_dist != LOD_DIST_M:
        tech_tag += f"-d{args.lod_dist:g}"       # e.g. lod-d20 (D28 spare)
    if sleep_on and args.min_sleep != MIN_SLEEP_S:
        tech_tag += f"-s{args.min_sleep:g}"      # e.g. sleep-s5
    if lod_on and args.lod_margin != LOD_GPS_MARGIN_M:
        tech_tag += f"-m{args.lod_margin:g}"     # e.g. lod-m0 (no GPS margin)
    tag = f"{area}_path{args.path}_{tech_tag}_seed{args.seed}"
    if args.speed != V_CRUISE_MPS:
        tag += f"_v{args.speed:g}"
    if args.alt is not None:
        tag += f"_alt{args.alt:g}"
    log_path = os.path.join(args.results_dir, tag + ".csv")
    if os.path.exists(log_path) and not args.overwrite:
        sys.exit(f"{log_path} exists. Re-run with --overwrite to replace it.")

    link = None if args.no_sim else SimLink()

    segment, seg_t0 = "takeoff", 0.0
    # Path clock (hairpin fix): advances with sim time, except it pauses at
    # each stop (path start, hairpins) until the drone faces the next leg
    # (within YAW_ALIGN_DEG), like a DJI waypoint turn: stop, rotate, go.
    path_tau = 0.0
    stop_queue = list(ref["stop_t"])
    yaw_first = heading_after(ref, 0.0)
    t = 0.0
    max_t = 3.0 * ref["duration_s"] + 120.0        # safety stop
    stats = {"track_gps": [], "track_true": [], "max_track_true": 0.0}
    completed = False
    wall0 = time.time()
    next_print = 0.0

    f = open(log_path, "w", newline="")
    w = csv.writer(f)
    w.writerow(LOG_COLUMNS)
    if link:
        link.start()
    try:
        while t < max_t:
            # --- What GPS says (the only position the drone knows) ----------
            ex, exd = gps[0].step(DT_S)
            ey, eyd = gps[1].step(DT_S)
            ez, ezd = gps[2].step(DT_S)
            gx, gy, gz = quad.x + ex, quad.y + ey, quad.z + ez
            gvx, gvy, gvz = quad.vx + exd, quad.vy + eyd, quad.vz + ezd
            events = []

            # --- Mission logic: which segment, what reference ----------------
            ts = t - seg_t0
            curv = 0.0
            yaw_target = None
            if segment == "takeoff":
                p_ref, v_ref, a_ref = wps[0], (0.0, 0.0), (0.0, 0.0)
                yaw_target = yaw_first                # turn to face leg 1 while climbing
                z_ref = min(alt, V_CLIMB_MPS * ts)
                vz_ref = V_CLIMB_MPS if z_ref < alt else 0.0
                if z_ref >= alt and abs(gz - alt) < 0.3:
                    segment, seg_t0 = "path", t
                    seg_models["path"].reset(initial_speed_mps=math.hypot(quad.vx, quad.vy))
                    events.append("start_path")
                    ts = 0.0
            if segment == "path":
                if ts == 0.0:
                    path_tau = 0.0
                p_ref, v_ref, a_ref, curv = sample_reference(ref, path_tau)
                z_ref, vz_ref = alt, 0.0
                # Advance the path clock, pausing at stops until aligned.
                holding = False
                if stop_queue and path_tau >= stop_queue[0] - 1e-9:
                    hd = heading_after(ref, stop_queue[0])
                    if hd is not None and abs(wrap_pi(hd - quad.yaw)) > math.radians(YAW_ALIGN_DEG):
                        holding = True
                        yaw_target = hd
                        events.append("hold_turn")
                    else:
                        stop_queue.pop(0)
                if not holding:
                    nxt = path_tau + DT_S
                    if stop_queue and path_tau < stop_queue[0] < nxt:
                        nxt = stop_queue[0]           # land exactly on the stop
                    path_tau = nxt
                ts = path_tau
                if ts >= ref["duration_s"]:
                    segment, seg_t0 = "hover", t
                    seg_models["hover"].reset(initial_speed_mps=math.hypot(quad.vx, quad.vy))
                    events.append("path_done")
                    ts = 0.0
            if segment == "hover":
                p_ref, v_ref, a_ref = wps[-1], (0.0, 0.0), (0.0, 0.0)
                z_ref, vz_ref = alt, 0.0
                settled = (math.hypot(gx - wps[-1][0], gy - wps[-1][1]) < HOVER_SETTLE_M
                           and math.hypot(gvx, gvy) < HOVER_SETTLE_MPS)
                if settled or ts >= HOVER_MAX_S:
                    segment, seg_t0 = "landing", t
                    seg_models["landing"].reset(initial_speed_mps=math.hypot(quad.vx, quad.vy))
                    events.append("land" if settled else "land_after_max_hover")
                    ts = 0.0
            if segment == "landing":
                p_ref, v_ref, a_ref = wps[-1], (0.0, 0.0), (0.0, 0.0)
                # Keep descending past 0 until the feet touch (a real drone
                # descends until it detects touchdown).
                z_ref, vz_ref = alt - V_DESCENT_MPS * ts, -V_DESCENT_MPS

            # --- Controller (uses GPS only) ----------------------------------
            a_cmd = (a_ref[0] + KP * (p_ref[0] - gx) + KD * (v_ref[0] - gvx),
                     a_ref[1] + KP * (p_ref[1] - gy) + KD * (v_ref[1] - gvy))
            vz_cmd = vz_ref + KZ * (z_ref - gz)
            if yaw_target is not None:
                yaw_cmd = yaw_target
            elif math.hypot(*v_ref) > 0.5:
                yaw_cmd = math.atan2(v_ref[1], v_ref[0])   # face direction of travel
            else:
                yaw_cmd = quad.yaw

            # --- Move the quad one step --------------------------------------
            # On the pad (feet down): no tilting or sliding, only lift-off.
            on_ground = quad.z <= 0.01
            vx0, vy0 = quad.vx, quad.vy
            quad.advance(a_cmd, vz_cmd, yaw_cmd, DT_S, on_ground)
            # True horizontal acceleration over this step (braking, speeding
            # up and cornering together) -> thrust factor in energy_m100.
            accel = math.hypot(quad.vx - vx0, quad.vy - vy0) / DT_S
            t += DT_S

            # --- Energy (true speed: energy is physics, not what GPS says) ---
            speed = math.hypot(quad.vx, quad.vy)
            phase = {"takeoff": "takeoff", "path": "cruise", "hover": "hover",
                     "landing": "landing"}[segment]
            # --- LOD: choose device level from GPS only (D19, 7.8 A) ---------
            far, edge_gps = False, float("nan")
            if lod_on:
                edge_gps = abs(signed_clearance((gx, gy), field, nfzs))
                ahead = (gx + gvx * LOD_LOOKAHEAD_S, gy + gvy * LOD_LOOKAHEAD_S)
                edge_ahead = abs(signed_clearance(ahead, field, nfzs))
                far_dist = args.lod_dist + args.lod_margin   # 7.9 B
                far = (segment == "path" and edge_gps >= far_dist
                       and edge_ahead >= far_dist)
                if far != lod["prev_far"]:
                    lod["switches"] += 1
                    events.append("lod_far" if far else "lod_near")
                    lod["prev_far"] = far
                if far:
                    lod["far_s"] += DT_S
                    lod["min_true_clear_far"] = min(
                        lod["min_true_clear_far"],
                        signed_clearance((quad.x, quad.y), field, nfzs))
            devices = LOD_FAR_DEVICES if far else BASELINE_DEVICES
            # --- Sleeping: camera by mission timeline (D21, 7.10 A) ----------
            cam_awake = True
            if sleep_on:
                cam_awake = (segment == "path"
                             and any(a <= path_tau <= b for a, b in wins))
                if segment == "path" and cam_awake != slp["prev_awake"]:
                    slp["switches"] += 1
                    events.append("cam_wake" if cam_awake else "cam_sleep")
                slp["prev_awake"] = cam_awake
                if not cam_awake:
                    # Stack on top of LOD's choice (all-on): keep its
                    # Guidance count / Manifold idle, add camera asleep and
                    # image task off. LOD far already idles the Manifold, so
                    # the 1 W image task is not counted twice.
                    devices = {**devices, "camera_awake": False,
                               "manifold_load": SLEEP_DEVICES["manifold_load"]}
                    slp["asleep_s"] += DT_S
                    if segment == "path":
                        slp["path_asleep_s"] += DT_S
            st = State(phase=phase, speed_mps=speed, accel_mps2=accel, **devices)
            pw = total.step(DT_S, st)
            seg_models[segment].step(DT_S, st)

            # --- Tracking error (path segment only) --------------------------
            err_gps = math.hypot(gx - p_ref[0], gy - p_ref[1])
            err_true = math.hypot(quad.x - p_ref[0], quad.y - p_ref[1])
            if segment == "path":
                stats["track_gps"].append(err_gps)
                stats["track_true"].append(err_true)
                stats["max_track_true"] = max(stats["max_track_true"], err_true)

            # --- Show + log ----------------------------------------------------
            if link:
                link.place(quad.matrix())
                link.step()
            e_wh = sum(total.energy_j.values()) / 3600.0
            w.writerow([
                f"{t:.2f}", segment, phase,
                f"{p_ref[0]:.3f}", f"{p_ref[1]:.3f}", f"{z_ref:.3f}", f"{curv:.4f}",
                f"{quad.x:.3f}", f"{quad.y:.3f}", f"{quad.z:.3f}",
                f"{gx:.3f}", f"{gy:.3f}", f"{gz:.3f}",
                f"{quad.vx:.3f}", f"{quad.vy:.3f}", f"{quad.vz:.3f}", f"{speed:.3f}", f"{accel:.3f}",
                f"{math.degrees(quad.pitch):.2f}", f"{math.degrees(quad.roll):.2f}",
                f"{math.degrees(quad.yaw):.1f}",
                f"{err_gps:.3f}", f"{err_true:.3f}",
                f"{pw['propulsion']:.2f}", f"{pw['turns']:.2f}", f"{pw['manifold']:.2f}",
                f"{pw['guidance']:.2f}", f"{pw['camera']:.2f}",
                f"{sum(pw.values()):.2f}", f"{e_wh:.4f}",
                int(far), "" if math.isnan(edge_gps) else f"{edge_gps:.3f}",
                int(cam_awake),
                quad.caps["tilt"], quad.caps["climb"], quad.caps["descent"],
                quad.caps["speed"], ";".join(events),
            ])
            if t >= next_print:
                print(f"  t {t:6.1f} s  {segment:8s} {speed:5.2f} m/s  z {quad.z:5.2f} m  "
                      f"{e_wh:7.3f} Wh")
                next_print += 10.0

            # --- Touchdown ends the mission --------------------------------
            if segment == "landing" and quad.z <= 0.0 and ts > 0.5:
                completed = True
                break
    except KeyboardInterrupt:
        print("\nStopped by Ctrl+C. Log kept, run NOT added to runs.csv.")
    finally:
        f.close()
        sim_t = None
        if link:
            try:
                sim_t = link.sim_time()
            except Exception:  # noqa: BLE001
                pass
            link.stop()

    wall = time.time() - wall0
    if not completed:
        if t >= max_t:
            print(f"Safety stop at {max_t:.0f} s: mission did not finish.")
        print(f"Log: {log_path}")
        return 1

    # -----------------------------------------------------------------------
    # 8. SUMMARY + PASS CHECKS
    # -----------------------------------------------------------------------
    land_err = math.hypot(quad.x - wps[-1][0], quad.y - wps[-1][1])
    s_tot = total.summary()
    seg_wh = {s: sum(seg_models[s].energy_j.values()) / 3600.0 for s in SEGMENTS}
    path_prop_wh = seg_models["path"].energy_j["propulsion"] / 3600.0
    path_turn_wh = seg_models["path"].energy_j["turns"] / 3600.0
    tg, tt = stats["track_gps"], stats["track_true"]
    caps_hit = sum(quad.caps.values())

    print(f"\nDone: {t:.1f} s simulated in {wall:.1f} s wall time"
          + (f" (CoppeliaSim clock {sim_t:.2f} s)" if sim_t is not None else ""))
    print("Energy by segment (Wh): " + ", ".join(f"{s} {seg_wh[s]:.3f}" for s in SEGMENTS))
    print("Energy by subsystem (Wh): " + ", ".join(
        f"{k} {s_tot[k]['Wh']:.3f}" for k in ("propulsion", "turns", "manifold",
                                               "guidance", "camera")))
    print(f"Total {s_tot['total']['Wh']:.3f} Wh")
    print(f"Path segment: propulsion {path_prop_wh:.3f} Wh + turns {path_turn_wh:.3f} Wh "
          f"(comparable to Prof. Newaz = propulsion only)")
    print(f"Tracking on path: controller (GPS vs reference) mean {sum(tg)/len(tg):.2f} m; "
          f"true vs reference mean {sum(tt)/len(tt):.2f} m, max {stats['max_track_true']:.2f} m")
    print(f"Cap hits: {quad.caps}   yaw-rate-limited steps: {quad.yaw_limited_steps}")

    print("\nPASS CHECKS")
    checks = [("mission finished (took off, flew, landed)", True),
              (f"landed {land_err:.2f} m from home (<= 2.5 m, GPS limit)", land_err <= 2.5),
              ("no DJI cap hit (tilt, climb, descent, speed)", caps_hit == 0)]
    if lod_on:
        path_s = seg_models["path"].sim_time_s
        mcf = lod["min_true_clear_far"]
        print(f"LOD (sensors low at >= {args.lod_dist:g} + {args.lod_margin:g} m by GPS): "
              f"far {lod['far_s']:.1f} s of {path_s:.1f} s path "
              f"({100 * lod['far_s'] / path_s:.1f}%), {lod['switches']} switches, "
              f"closest TRUE distance to an edge while far "
              + ("n/a (never far)" if mcf == float('inf') else f"{mcf:.2f} m"))
        checks.append((f"LOD early wake: true distance to edge while far >= "
                       f"{args.lod_dist:g} m", mcf >= args.lod_dist))
    if sleep_on:
        print(f"Sleep: camera asleep {slp['asleep_s']:.1f} s of {t:.1f} s flight "
              f"({slp['path_asleep_s']:.1f} s on the path), {slp['switches']} switches on the path "
              f"(coverage while asleep is not counted by metrics_m100.py)")
    if area == "rect":
        avg = HIS_RECT_FLEET_WH / 3.0
        ratio = path_prop_wh / avg
        checks.append((f"path propulsion {path_prop_wh:.2f} Wh vs his fleet average "
                       f"{avg:.2f} Wh per path: ratio {ratio:.2f} (0.75-1.25)",
                       0.75 <= ratio <= 1.25))
    for label, ok in checks:
        print(f"  {'PASS' if ok else 'FAIL'}  {label}")

    # Summary row (one per run).
    runs = os.path.join(args.results_dir, "runs.csv")
    row = {
        "timestamp": datetime.datetime.now().isoformat(timespec="seconds"),
        "area": area, "path": args.path, "technique": args.technique,
        "seed": args.seed, "speed_mps": args.speed, "accel_mps2": args.accel, "alt_m": alt,
        "thrust_factor_k": M100["thrust_factor_k"] if M100["thrust_factor_on"] else 0,
        "gps_sigma_m": args.gps_sigma, "no_sim": args.no_sim,
        "flight_time_s": round(t, 2), "path_time_s": round(seg_models["path"].sim_time_s, 2),
        "ref_length_m": round(ref["length_m"], 2),
        **{f"{s}_wh": round(seg_wh[s], 4) for s in SEGMENTS},
        **{f"{k}_wh": round(s_tot[k]["Wh"], 4)
           for k in ("propulsion", "turns", "manifold", "guidance", "camera")},
        "total_wh": round(s_tot["total"]["Wh"], 4),
        "path_propulsion_wh": round(path_prop_wh, 4),
        "path_turns_wh": round(path_turn_wh, 4),
        "track_mean_true_m": round(sum(tt) / len(tt), 3),
        "track_max_true_m": round(stats["max_track_true"], 3),
        "landing_err_m": round(land_err, 3),
        **{f"caps_{k}": v for k, v in quad.caps.items()},
        "yaw_limited_steps": quad.yaw_limited_steps,
        "lod_dist_m": args.lod_dist if lod_on else "",
        "lod_margin_m": args.lod_margin if lod_on else "",
        "min_sleep_s": args.min_sleep if sleep_on else "",
        "cam_asleep_s": round(slp["asleep_s"], 2) if sleep_on else "",
        "cam_path_asleep_s": round(slp["path_asleep_s"], 2) if sleep_on else "",
        "cam_switches": slp["switches"] if sleep_on else "",
        "lod_far_s": round(lod["far_s"], 2) if lod_on else "",
        "lod_switches": lod["switches"] if lod_on else "",
        "lod_min_true_clear_far_m": (round(lod["min_true_clear_far"], 3)
                                     if lod_on and lod["far_s"] > 0 else ""),
        "log_file": os.path.basename(log_path),
    }
    # If runs.csv was written by an older version (fewer columns), rewrite it
    # with the merged header so old rows stay aligned (missing cells blank).
    old_rows, fields = [], list(row.keys())
    if os.path.exists(runs):
        with open(runs, newline="") as rf:
            rd = csv.DictReader(rf)
            old_rows = list(rd)
            fields = list(rd.fieldnames or []) + [k for k in row if k not in (rd.fieldnames or [])]
    with open(runs, "w", newline="") as rf:
        rw = csv.DictWriter(rf, fieldnames=fields)
        rw.writeheader()
        for r in old_rows:
            rw.writerow({k: r.get(k, "") for k in fields})
        rw.writerow({k: row.get(k, "") for k in fields})
    print(f"\nLog: {log_path}\nSummary row added to {runs}")
    return 0 if all(ok for _, ok in checks) else 2


def main():
    ap = argparse.ArgumentParser(description="Fly one M100 mission and log energy.")
    ap.add_argument("--area", required=True, help="rect or wetland")
    ap.add_argument("--path", type=int, default=1, help="path number 1-3")
    ap.add_argument("--seed", type=int, default=1, help="GPS error seed (same seed = same GPS error)")
    ap.add_argument("--speed", type=float, default=V_CRUISE_MPS, help="cruise speed, m/s (D10)")
    ap.add_argument("--alt", type=float, default=None, help="override path altitude, m (D11)")
    ap.add_argument("--gps-sigma", type=float, default=GPS_SIGMA_M,
                    help="GPS error spread per axis, m (decision 5.8)")
    ap.add_argument("--technique", default="baseline", choices=["baseline", "racing", "lod", "sleep", "allon"],
                    help="baseline, racing, lod, sleep (final drone set, decision 7.11) "
                         "or allon = all three together (decision 7.12)")
    ap.add_argument("--min-sleep", type=float, default=MIN_SLEEP_S,
                    help="sleep technique: shortest gap worth sleeping, s (D21)")
    ap.add_argument("--lod-dist", type=float, default=LOD_DIST_M,
                    help="LOD near/far distance to a hazard edge, m (D19; spares 5/10/20, D28)")
    ap.add_argument("--lod-margin", type=float, default=LOD_GPS_MARGIN_M,
                    help="extra GPS margin before sensors go low, m (decision 7.9 B)")
    ap.add_argument("--accel", type=float, default=None,
                    help="braking / speeding-up / cornering limit, m/s^2 "
                         "(default 2 for baseline, 4 for racing)")
    ap.add_argument("--no-sim", action="store_true", help="run the maths without CoppeliaSim")
    ap.add_argument("--overwrite", action="store_true", help="replace an existing log")
    ap.add_argument("--paths-dir", default=os.path.join(HERE, "paths"))
    ap.add_argument("--results-dir", default=os.path.join(HERE, "results"))
    args = ap.parse_args()
    if args.accel is None:
        args.accel = 4.0 if args.technique in ("racing", "allon") else A_LONG_MPS2
    a_tilt_max = G_MPS2 * math.tan(MAX_TILT_RAD)       # ~6.87 m/s^2 at 35 deg
    if not 0 < args.accel < a_tilt_max:
        sys.exit(f"--accel must be in (0, {a_tilt_max:.2f}) m/s^2 (DJI 35 deg tilt)")
    if args.speed <= 0 or args.speed > MAX_SPEED_MPS:
        sys.exit(f"--speed must be in (0, {MAX_SPEED_MPS}] m/s (DJI GPS-mode limit)")
    sys.exit(fly(args))


if __name__ == "__main__":
    main()
