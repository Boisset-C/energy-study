"""
validate_m100.py  -  build step 2 of 10: check our M100 propulsion model
against measured flights (Rodrigues et al. 2021 dataset).

WHAT THIS SCRIPT DOES
    Step 1 (energy_m100.py self-check) showed the code does the arithmetic
    we intended. This step checks whether that arithmetic matches a real
    drone: it compares our predicted cruise power (Rodrigues 2022 model,
    3.68 kg, from energy_m100.py) with battery power measured on real
    Matrice 100 flights.

DATA
    Rodrigues, T. A., et al. (2021). In-flight positional and energy use data
    set of a DJI Matrice 100 quadcopter for small package delivery.
    Scientific Data 8:155. Data: figshare DOI 10.1184/R1/12683453,
    file flights.csv (all flights in one table, ~5 Hz, irregular timing).
    Columns used (units from the dataset README):
        flight           flight code (integer)
        time             s since start of flight
        battery_voltage  V, measured right after the battery
        battery_current  A, measured right after the battery
                         (positive while discharging in flights.csv)
        position_z       m above SEA LEVEL (ground is ~269 m at the site)
        velocity_x, _y   m/s, ground speed components
        speed            m/s, commanded cruise speed
        payload          g
        altitude         m, commanded cruise height above takeoff
        route            R1-R7 = full cruise flights, H = hover test,
                         A1-A3 = ground tests (skipped)

WHAT IS COMPARED
    Measured: average power over the cruise segment = energy / time, with
    energy = integral of V*I over the real timestamps (trapezoid rule).
    Predicted: energy_m100.propulsion_power_w(M100, "cruise") = ~456.26 W.
    Only payload 0 g flights (3.68 kg takeoff mass = our model mass).

    NOTE ON WHAT "MEASURED" INCLUDES: V*I right after the battery is the
    whole aircraft (motors, flight controller, and anything else on the
    main battery). Rodrigues fitted their coefficients on the same kind of
    total, so this is a like-for-like check of the propulsion line.

CRUISE SEGMENT RULES (decision step 2 #2 = C: both, A is the headline)
    The files have no phase labels. Each flight climbs vertically, flies a
    triangle stopping at each waypoint, then descends.
    Rule A (headline): from the first sample within 5 m of the commanded
        altitude to the last such sample. Waypoint stops included.
        5 m = the paper's altitude tolerance.
    Rule B (moving only): rule A samples where horizontal speed > 1 m/s.
        Only consecutive pairs that both qualify are integrated.
    Rodrigues 2022 used their own segmentation (supplement Figs. S3-S6,
    not read), so both rules are ours and must be stated on the slide.

USAGE (on Cosme's Mac)
    python3 validate_m100.py --data ~/energy-study/drone/data/flights.csv
    Writes the per-flight table to results/validation_rodrigues2021.csv
    next to this script (re-running replaces that file; nothing else).

Standard library only. Python 3.8+.
"""

import argparse
import csv
import math
import os
import statistics
import sys
from collections import OrderedDict

# Import our energy model from the same folder as this script.
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import energy_m100 as em  # noqa: E402


# ---------------------------------------------------------------------------
# 1. SETTINGS  (all thresholds in one place, with units)
# ---------------------------------------------------------------------------

ALT_TOL_M = 5.0          # rule A: within 5 m of commanded altitude
MOVING_MIN_MPS = 1.0     # rule B: horizontal speed above 1 m/s
MAX_GAP_S = 1.0          # skip pairs further apart than this (data gaps);
                         # normal spacing is ~0.2 s (5 Hz)
MIN_SEGMENT_S = 10.0     # ignore segments shorter than this (too little data)
PAYLOAD_G = 0.0          # only 0 g flights (3.68 kg = model mass)
CRUISE_ROUTES = {"R1", "R2", "R3", "R4", "R5", "R6", "R7"}
HOVER_ROUTES = {"H"}
HOVER_MIN_POWER_W = 150.0  # hover only: airborne = V*I above this (3 m hover
                           # is inside GNSS +/-5 m noise; A3 ground tests 31-35 W)
RHO_SITE_KG_M3 = 1.19    # approx. air density ~270 m above sea level
                         # (ISA estimate, not measured); sensitivity only


# ---------------------------------------------------------------------------
# 2. LOAD  (read only the flights we need, grouped by flight code)
# ---------------------------------------------------------------------------

def load_flights(path):
    """Return {flight_code: {"route", "speed", "altitude", "rows": [...]}}.

    Each row is a tuple (time_s, power_w, z_m, hspeed_mps).
    power_w = battery_voltage * battery_current (W = V * A).
    """
    flights = OrderedDict()
    wanted = CRUISE_ROUTES | HOVER_ROUTES
    with open(path, newline="") as f:
        reader = csv.DictReader(f)
        for r in reader:
            route = r["route"].strip()
            if route not in wanted:
                continue
            if float(r["payload"]) != PAYLOAD_G:
                continue
            code = int(r["flight"])
            if code not in flights:
                flights[code] = {
                    "route": route,
                    "speed_mps": float(r["speed"]),
                    "altitude_m": float(r["altitude"]) if r["altitude"].replace(".", "", 1).isdigit() else None,  # None = multi-altitude (R7 '25-50-100-25')
                    "rows": [],
                }
            t_s = float(r["time"])
            p_w = float(r["battery_voltage"]) * float(r["battery_current"])
            z_m = float(r["position_z"])
            vx = float(r["velocity_x"])
            vy = float(r["velocity_y"])
            flights[code]["rows"].append((t_s, p_w, z_m, math.hypot(vx, vy)))
    # Sort each flight by time (the file should already be in order).
    for fl in flights.values():
        fl["rows"].sort(key=lambda row: row[0])
    return flights


# ---------------------------------------------------------------------------
# 3. SEGMENT + INTEGRATE
# ---------------------------------------------------------------------------

def cruise_mask_rule_a(rows, altitude_m):
    """Rule A: True from first to last sample within 5 m of commanded height.

    Height above takeoff = position_z - position_z of the first sample
    (the drone is on the ground at t = 0).
    """
    z0 = rows[0][2]
    near = [(row[2] - z0) >= altitude_m - ALT_TOL_M for row in rows]
    if not any(near):
        return [False] * len(rows)
    first = near.index(True)
    last = len(near) - 1 - near[::-1].index(True)
    return [first <= i <= last for i in range(len(rows))]


def average_power(rows, mask):
    """Trapezoid energy / time over consecutive pairs where both are in mask.

    Returns (avg_power_w, duration_s, energy_j, gaps_skipped).
    """
    energy_j = 0.0
    duration_s = 0.0
    gaps = 0
    for k in range(len(rows) - 1):
        if not (mask[k] and mask[k + 1]):
            continue
        dt = rows[k + 1][0] - rows[k][0]
        if dt <= 0.0 or dt > MAX_GAP_S:
            gaps += 1
            continue
        energy_j += 0.5 * (rows[k][1] + rows[k + 1][1]) * dt
        duration_s += dt
    if duration_s < MIN_SEGMENT_S:
        return None, duration_s, energy_j, gaps
    return energy_j / duration_s, duration_s, energy_j, gaps


def pct_error(predicted, measured):
    """Model error in %: positive = model over-predicts."""
    return 100.0 * (predicted - measured) / measured


# ---------------------------------------------------------------------------
# 4. MAIN
# ---------------------------------------------------------------------------

def describe(values):
    """n, mean, SD (SD = 0 when n < 2)."""
    n = len(values)
    if n == 0:
        return 0, float("nan"), float("nan")
    sd = statistics.stdev(values) if n > 1 else 0.0
    return n, statistics.mean(values), sd


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[1])
    ap.add_argument("--data", required=True, help="path to flights.csv")
    ap.add_argument("--out", default=os.path.join(
        HERE, "results", "validation_rodrigues2021.csv"),
        help="per-flight CSV output path")
    args = ap.parse_args()

    data_path = os.path.expanduser(args.data)
    params = em.M100
    pred_w = em.propulsion_power_w(params, "cruise")
    pred_site_w = em.propulsion_power_w(
        dict(params, rho_kg_m3=RHO_SITE_KG_M3), "cruise")
    pred_hover_w = em.propulsion_power_w(params, "hover")

    print(f"Reading {data_path} ...")
    flights = load_flights(data_path)
    print(f"0 g flights found: "
          f"{sum(f['route'] in CRUISE_ROUTES for f in flights.values())} cruise, "
          f"{sum(f['route'] in HOVER_ROUTES for f in flights.values())} hover")
    print(f"Predicted cruise power (3.68 kg, rho 1.225): {pred_w:.2f} W")
    print()

    results = []
    skipped = []
    for code, fl in flights.items():
        rows = fl["rows"]
        if fl["altitude_m"] is None:          # multi-altitude flight: skip
            skipped.append((code, fl["route"], 0.0))
            continue
        if fl["route"] in HOVER_ROUTES:       # hover: airborne by power
            mask_a = [row[1] > HOVER_MIN_POWER_W for row in rows]
        else:                                 # cruise: rule A by altitude
            mask_a = cruise_mask_rule_a(rows, fl["altitude_m"])
        mask_b = [m and row[3] > MOVING_MIN_MPS for m, row in zip(mask_a, rows)]
        p_a, d_a, _, gaps_a = average_power(rows, mask_a)
        p_b, d_b, _, _ = average_power(rows, mask_b)
        if p_a is None:
            skipped.append((code, fl["route"], d_a))
            continue
        pred = pred_hover_w if fl["route"] in HOVER_ROUTES else pred_w
        results.append({
            "flight": code,
            "route": fl["route"],
            "kind": "hover" if fl["route"] in HOVER_ROUTES else "cruise",
            "cmd_speed_mps": fl["speed_mps"],
            "cmd_altitude_m": fl["altitude_m"],
            "seg_a_s": round(d_a, 1),
            "meas_a_w": round(p_a, 2),
            "err_a_pct": round(pct_error(pred, p_a), 2),
            "seg_b_s": round(d_b, 1),
            "meas_b_w": round(p_b, 2) if p_b is not None else "",
            "err_b_pct": round(pct_error(pred, p_b), 2) if p_b is not None else "",
            "pred_w": round(pred, 2),
            "gaps_skipped": gaps_a,
        })

    if not results:
        sys.exit("No usable flights: check the --data path and file.")

    # --- Per-flight table ---------------------------------------------------
    print(f"{'flight':>6} {'route':>5} {'v_cmd':>5} {'seg_A_s':>7} "
          f"{'meas_A_W':>8} {'err_A_%':>7} {'meas_B_W':>8} {'err_B_%':>7}")
    for r in results:
        mb = f"{r['meas_b_w']:8.1f}" if r["meas_b_w"] != "" else f"{'-':>8}"
        eb = f"{r['err_b_pct']:7.1f}" if r["err_b_pct"] != "" else f"{'-':>7}"
        print(f"{r['flight']:>6} {r['route']:>5} {r['cmd_speed_mps']:5.0f} "
              f"{r['seg_a_s']:7.1f} {r['meas_a_w']:8.1f} {r['err_a_pct']:7.1f} "
              f"{mb} {eb}")
    if skipped:
        print("Skipped (segment shorter than "
              f"{MIN_SEGMENT_S:.0f} s or altitude never reached):")
        for code, route, d in skipped:
            print(f"  flight {code} ({route}), {d:.1f} s")
    print()

    # --- Summary by commanded speed (cruise, rule A and B) ------------------
    cruise = [r for r in results if r["kind"] == "cruise"]
    print("Cruise summary by commanded speed  (error = model vs measured)")
    print(f"{'v_cmd':>5} {'n':>3} {'meas_A_W':>9} {'SD':>6} {'err_A_%':>8} "
          f"{'meas_B_W':>9} {'err_B_%':>8}")
    for v in sorted({r["cmd_speed_mps"] for r in cruise}):
        grp = [r for r in cruise if r["cmd_speed_mps"] == v]
        n, m_a, sd_a = describe([r["meas_a_w"] for r in grp])
        _, m_b, _ = describe([r["meas_b_w"] for r in grp if r["meas_b_w"] != ""])
        print(f"{v:5.0f} {n:3d} {m_a:9.1f} {sd_a:6.1f} "
              f"{pct_error(pred_w, m_a):8.1f} {m_b:9.1f} "
              f"{pct_error(pred_w, m_b):8.1f}")

    # --- Overall ------------------------------------------------------------
    errs_a = [r["err_a_pct"] for r in cruise]
    errs_b = [r["err_b_pct"] for r in cruise if r["err_b_pct"] != ""]
    n, mean_a, sd_a = describe(errs_a)
    print()
    print(f"Overall cruise, rule A (headline): n={n}, mean error "
          f"{mean_a:+.1f}%, SD {sd_a:.1f}%, mean |error| "
          f"{statistics.mean(abs(e) for e in errs_a):.1f}%")
    if errs_b:
        n_b, mean_b, sd_b = describe(errs_b)
        print(f"Overall cruise, rule B (moving):   n={n_b}, mean error "
              f"{mean_b:+.1f}%, SD {sd_b:.1f}%, mean |error| "
              f"{statistics.mean(abs(e) for e in errs_b):.1f}%")
    meas_mean_a = statistics.mean(r["meas_a_w"] for r in cruise)
    print(f"Sensitivity: at site air density {RHO_SITE_KG_M3} kg/m^3 the "
          f"prediction is {pred_site_w:.1f} W, error vs mean measured "
          f"{pct_error(pred_site_w, meas_mean_a):+.1f}%")

    # --- Hover --------------------------------------------------------------
    hover = [r for r in results if r["kind"] == "hover"]
    print()
    if hover:
        n_h, m_h, sd_h = describe([r["meas_a_w"] for r in hover])
        print(f"Hover (route H, rule A): n={n_h}, measured {m_h:.1f} W "
              f"(SD {sd_h:.1f}), model (cruise coefficients) "
              f"{pred_hover_w:.1f} W, error {pct_error(pred_hover_w, m_h):+.1f}%")
    else:
        print("Hover: no usable route H flights found.")

    # --- Write per-flight CSV ----------------------------------------------
    out_path = os.path.expanduser(args.out)
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    with open(out_path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(results[0].keys()))
        w.writeheader()
        w.writerows(results)
    print()
    print(f"Wrote {len(results)} rows to {out_path}")


if __name__ == "__main__":
    main()
