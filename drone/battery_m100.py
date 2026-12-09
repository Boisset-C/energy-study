"""
battery_m100.py  -  build step 9 of 10: light battery layer (decisions 9.0 B,
9.1 B, D29). Offline post-processing of flown runs; nothing is re-flown.

WHAT IT DOES
    Turns each run's Wh into planning numbers for one DJI TB47D battery:
      - % of a usable battery the mission uses
      - missions per battery
      - flight minutes per battery (usable Wh / average power)
      - metres of route and m^2 covered per battery
      - gain vs the same-seed baseline for each
    Usable window: 80 % headline, 70 % and 90 % shown (D29, our choice).
    Peukert (9.1 B): headline k = 1.00 (no penalty: Omar et al. 2013 find
    k close to 1 for Li-ion at room temperature; Doerffel & Abu-Sharkh 2006
    find Peukert misleading for Li-ion). Rows at k = 1.05, 1.10, 1.28
    (1.28 = top of Omar's measured range = worst case).
        usable_Wh(k) = 99.9 Wh * window * (I_ref / I) ** (k - 1)   for I > I_ref
        I     = average power / 22.2 V nominal   (no voltage curve, 9.0 B)
        I_ref = 1C = 4.5 A                        (OUR CHOICE, flagged)

INPUTS (read-only)
    results/runs.csv     latest row per log file (Wh, flight time, route length)
    results/metrics.csv  coverage (if the run was scored)
    paths/<area>_fly_zone.csv, <area>_nfz_<k>.csv  field area

OUTPUT
    Printed tables + results/battery.csv (rewritten each run).

USAGE
    python battery_m100.py                      # rect, path 1, seed 1
    python battery_m100.py --area rect --path 1 --seed 2

Standard library only. Units: Wh, W, A, V, min, m, m^2, %.
"""
import argparse
import csv
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))

# --- Battery (D29) -----------------------------------------------------------
BATT_WH = 99.9               # DJI TB47D rated energy
BATT_V = 22.2                # 6S nominal
BATT_AH = 4.5                # rated capacity
I_REF_A = BATT_AH * 1.0      # Peukert reference current = 1C (OUR CHOICE)
WINDOWS = (0.70, 0.80, 0.90)
WINDOW_HEADLINE = 0.80
PEUKERT_K = (1.00, 1.05, 1.10, 1.28)

ORDER = ["baseline", "racing-a4", "lod", "sleep", "allon"]


def read_rows(fn):
    if not os.path.exists(fn):
        return []
    with open(fn, newline="") as f:
        return list(csv.DictReader(f))


def read_xy(fn):
    with open(fn, newline="") as f:
        return [(float(r["x_m"]), float(r["y_m"])) for r in csv.DictReader(f)]


def poly_area(p):
    return abs(sum(p[i][0] * p[(i + 1) % len(p)][1] - p[(i + 1) % len(p)][0] * p[i][1]
                   for i in range(len(p)))) / 2.0


def usable_wh(window, k, current_a):
    factor = 1.0
    if k != 1.0 and current_a > I_REF_A:
        factor = (I_REF_A / current_a) ** (k - 1.0)
    return BATT_WH * window * factor


def main():
    ap = argparse.ArgumentParser(description="Battery planning numbers for flown M100 runs.")
    ap.add_argument("--area", default="rect")
    ap.add_argument("--path", type=int, default=1)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--results-dir", default=os.path.join(HERE, "results"))
    ap.add_argument("--paths-dir", default=os.path.join(HERE, "paths"))
    args = ap.parse_args()

    runs = read_rows(os.path.join(args.results_dir, "runs.csv"))
    if not runs:
        sys.exit("results/runs.csv not found or empty.")
    cov = {r["log_file"]: r for r in read_rows(os.path.join(args.results_dir, "metrics.csv"))}

    # Field area to cover (field minus no-fly zones), same as the coverage grid.
    fz = os.path.join(args.paths_dir, f"{args.area}_fly_zone.csv")
    area_m2 = None
    if os.path.exists(fz):
        area_m2 = poly_area(read_xy(fz))
        k = 0
        while os.path.exists(os.path.join(args.paths_dir, f"{args.area}_nfz_{k}.csv")):
            area_m2 -= poly_area(read_xy(os.path.join(args.paths_dir, f"{args.area}_nfz_{k}.csv")))
            k += 1

    # Latest row per log file for this area / path / seed; default speed and altitude only.
    latest = {}
    for r in runs:
        lf = r.get("log_file", "")
        if (r.get("area") == args.area and str(r.get("path")) == str(args.path)
                and str(r.get("seed")) == str(args.seed)
                and lf.endswith(f"_seed{args.seed}.csv")):
            latest[lf] = r
    picked = {}
    for lf, r in latest.items():
        tech = lf.split(f"_path{args.path}_", 1)[1].rsplit("_seed", 1)[0]
        picked[tech] = r
    techs = [t for t in ORDER if t in picked] + sorted(t for t in picked if t not in ORDER)
    if "baseline" not in picked:
        sys.exit("No baseline run found for this area / path / seed.")

    rows = []
    for t in techs:
        r = picked[t]
        wh = float(r["total_wh"])
        ts = float(r["flight_time_s"])
        route = float(r["ref_length_m"])
        p_avg = wh * 3600.0 / ts
        i_avg = p_avg / BATT_V
        c = cov.get(r["log_file"])
        cov_m2 = (float(c["coverage_flown_pct"]) / 100.0 * area_m2
                  if c and area_m2 else None)
        for k in PEUKERT_K:
            for w in WINDOWS:
                u = usable_wh(w, k, i_avg)
                n = u / wh
                rows.append({
                    "technique": t, "peukert_k": k, "window": w,
                    "mission_wh": round(wh, 4), "avg_power_w": round(p_avg, 1),
                    "avg_current_a": round(i_avg, 2), "usable_wh": round(u, 2),
                    "pct_of_usable_battery": round(100.0 * wh / u, 2),
                    "missions_per_battery": round(n, 3),
                    "minutes_per_battery": round(u / p_avg * 60.0, 2),
                    "route_m_per_battery": round(route * n, 0),
                    "covered_m2_per_battery": "" if cov_m2 is None else round(cov_m2 * n, 0),
                })

    def get(t, k, w):
        return next(x for x in rows if x["technique"] == t and x["peukert_k"] == k
                    and x["window"] == w)

    def gain(x, b, key):
        if x[key] == "" or b[key] == "":
            return ""
        return f"{100.0 * (x[key] / b[key] - 1.0):+.1f}%"

    print(f"TB47D {BATT_WH:g} Wh, {BATT_V:g} V, {BATT_AH:g} Ah; "
          f"{args.area} path {args.path} seed {args.seed}")
    if area_m2:
        print(f"Field area to cover (minus no-fly zones): {area_m2:,.0f} m^2")
    print(f"I_ref = {I_REF_A:g} A (1C, our choice). Current from average power / {BATT_V:g} V.\n")

    print(f"HEADLINE: usable window {WINDOW_HEADLINE:.0%}, Peukert k = 1.00")
    print(f"{'run':<10} {'Wh':>7} {'% batt':>7} {'missions':>9} {'min':>6} "
          f"{'route m':>8} {'m^2 cov':>8}  {'min vs base':>11} {'m^2 vs base':>11}")
    base = get("baseline", 1.00, WINDOW_HEADLINE)
    for t in techs:
        x = get(t, 1.00, WINDOW_HEADLINE)
        print(f"{t:<10} {x['mission_wh']:>7.3f} {x['pct_of_usable_battery']:>6.1f}% "
              f"{x['missions_per_battery']:>9.2f} {x['minutes_per_battery']:>6.1f} "
              f"{x['route_m_per_battery']:>8.0f} "
              f"{'' if x['covered_m2_per_battery'] == '' else format(x['covered_m2_per_battery'], '8.0f'):>8}  "
              f"{gain(x, base, 'minutes_per_battery'):>11} {gain(x, base, 'covered_m2_per_battery'):>11}")

    print(f"\nUSABLE WINDOW sweep (k = 1.00): minutes per battery")
    print(f"{'run':<10} " + " ".join(f"{w:>6.0%}" for w in WINDOWS))
    for t in techs:
        print(f"{t:<10} " + " ".join(f"{get(t, 1.00, w)['minutes_per_battery']:>6.1f}"
                                     for w in WINDOWS))

    print(f"\nPEUKERT sweep (window {WINDOW_HEADLINE:.0%}): usable Wh / minutes per battery "
          f"(1.28 = worst case)")
    print(f"{'run':<10} {'I avg A':>8} " + " ".join(f"{'k=' + format(k, '.2f'):>14}" for k in PEUKERT_K))
    for t in techs:
        cells = []
        for k in PEUKERT_K:
            x = get(t, k, WINDOW_HEADLINE)
            cells.append(f"{x['usable_wh']:>6.1f}/{x['minutes_per_battery']:>5.1f}")
        print(f"{t:<10} {get(t, 1.0, WINDOW_HEADLINE)['avg_current_a']:>8.1f} "
              + " ".join(f"{c:>14}" for c in cells))

    print("\nSavings vs baseline in minutes per battery, by Peukert k (window 80%):")
    for t in techs:
        if t == "baseline":
            continue
        print(f"  {t:<10} " + "  ".join(
            f"k={k:.2f}: {gain(get(t, k, WINDOW_HEADLINE), get('baseline', k, WINDOW_HEADLINE), 'minutes_per_battery')}"
            for k in PEUKERT_K))

    out = os.path.join(args.results_dir, "battery.csv")
    with open(out, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print(f"\nSaved {out}")


if __name__ == "__main__":
    main()
