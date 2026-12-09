# Drone part: game-engine techniques for energy saving on a DJI Matrice 100

Course project, CSCI 4490 Autonomous Robotics (Fall 2026).

**Question:** can game-engine optimizations (racing line, level of detail, sleeping idle objects) make a drone's battery last longer without hurting the mission, and how much do they save, per subsystem?

**Method in one line:** CoppeliaSim simulates the mission (motion only). Published, validated power models turn each 0.05 s step into watts, and energy = power x time. **This is not a watt measurement.** It is a simulated mission converted to energy through measured power models.

## Status

| Build step | What | Status |
| --- | --- | --- |
| 1 | Energy model `energy_m100.py` | Done, self-check 17/17 |
| 2 | Validation vs real M100 flights `validate_m100.py` | Done, cruise -2.1% mean error (n = 66) |
| 3 | Waypoints from MRCPP planner `export_paths.py` | Done (Rect, wetland) |
| 4 | CoppeliaSim scenes `build_scene.py` | Done |
| 5 | Flight script `fly_m100.py` | Done |
| 6 | Quality metrics `metrics_m100.py` | Done |
| 7 | Techniques, one at a time | Done. Final drone set (decision 7.11): racing line, LOD, sleeping, plus all three in one flight. All flown and scored |
| 8 | Run matrix + results table | Not run. The final talk uses Rect path 1 only (racing also on seeds 1-5) |
| 9 | Battery layer | Done: `battery_m100.py` turns each run's Wh into missions and area per TB47D battery (80% window, Peukert k swept) |
| 10 | Presentation clips `replay_m100.py` | Done: replays each logged run in CoppeliaSim (see "Replay clips") |

## Final results (Rect path 1, seed 1, all from flown runs; as in the final talk)

Headline: racing line -6.3%, LOD -1.4%, sleeping -0.1%, all three -7.7%. All pass the three quality checks.

| Run | Total Wh | vs baseline | Flight s | Tilt-limit hits | Coverage (flown / planned) | Position p95 | Quality |
| --- | --- | --- | --- | --- | --- | --- | --- |
| Baseline (2 m/s^2) | 26.143 | reference | 187.9 | 0 | 26.56% / 27.08% | 1.49 m | reference |
| Racing line, 3 m/s^2 | 24.941 | -4.6% | 178.0 | 0 | not yet scored | | |
| **Racing line, 4 m/s^2** | **24.500** | **-6.3%** | 174.2 | 0 | 26.25% / 27.08% (-0.31 pt) | 1.48 m (-0.01 m) | PASS all 3 |
| Racing line, 5 m/s^2 | 24.742 | -5.4% | 175.7 | 6 (fails our 0-hit rule) | not yet scored | | |
| **LOD, 12.5 m + 2.5 m GPS margin** | **25.771** | **-1.4%** | 187.9 | 0 | 26.56% / 27.08% (+0.00 pt) | 1.49 m (+0.00 m) | PASS all 3 |
| LOD, no GPS margin (`lod-m0`) | 25.709 | -1.7% | 187.9 | 0 | same route | | fails early-wake check (11.41 m) |
| **All on (racing 4 + LOD + sleeping)** | **24.119** | **-7.7%** | 174.2 | 0 | 25.85% / 27.08% (-0.72 pt) | 1.48 m (-0.01 m) | PASS all 3 |
| **Sleeping (camera off the lanes)** | **26.118** | **-0.1%** | 187.9 | 0 | 25.76% / 27.08% (-0.81 pt) | 1.49 m (+0.00 m) | PASS all 3 (coverage close to the 1 pt limit) |

- Racing line at 4 m/s^2 saves 6.3% with no quality cost. Flight 187.9 s -> 174.2 s. Checked on GPS seeds 1-5: 0 tilt hits, saving 6.2-6.3% on every seed.
- Main finding: changing how the drone flies saves far more than switching electronics off, because the motors use about 93% of the power (456 W of 488 W in straight flight).
- Harder is not better: at 5 m/s^2 the longer speed ramps (same jerk limit) cost more time than the harder corners save, and the drone touches its 35 deg tilt limit.
- Path propulsion of the baseline is 23.00 Wh = 1.01 x Prof. Newaz's Rect fleet average per path (68.21 Wh / 3 = 22.74 Wh). This compares motors only; see the corner-term note under "Models".
- LOD: sensors low for 66.8% of the path; all of the saving is Guidance + Manifold, propulsion unchanged, quality identical to baseline (same route). Sensors go low only when GPS says >= 15 m from every edge (12.5 m + DJI's 2.5 m GPS bound); closest true distance while low 13.42 m. Without the margin the drone was really 11.41 m from an edge with sensors low, so the margin costs 0.3 points of saving. The no-margin run's row in runs.csv still names the old log file (renamed to `rect_path1_lod-m0_seed1.csv`).
- Sleeping: camera and image processing sleep in the turns (off the mapping lanes); a gap shorter than 2 s stays awake (minimum sleep time). Camera asleep 30.2 s of 187.9 s (21.4 s on the path, rest takeoff/landing), saving only 0.025 Wh: the X3 drops just 2 W (11 -> 9 W, the only published figure) plus 1 W of image processing. It costs 0.81 pt of coverage because ground near the lane ends that only the turns fly over is no longer imaged. Finding: on an M100 the camera is too small a share of power for sleeping to matter.
- All on: -7.7% vs -7.8% if the three single savings are added. Almost additive, because each technique touches a different part of the budget (flight time, sensors/computer, camera); racing shortens the flight, so LOD and sleeping have slightly less time to save in. Coverage loss (-0.72 pt) is less than racing + sleeping alone (-0.31 + -0.81), so their losses overlap at the lane ends.
- Coverage is low by design: the Rect field is split between 3 drones, so path 1 covers about a third.

### Per battery (TB47D 99.9 Wh, 80% usable window, Peukert k = 1.00)

| Run | Battery used per mission | Missions per battery | Area per battery vs baseline | Flight minutes per battery vs baseline |
| --- | --- | --- | --- | --- |
| Baseline | 32.7% | 3.06 | 23,571 m^2 (reference) | 9.6 min (reference) |
| Racing line, 4 m/s^2 | 30.7% | 3.26 (+6.7%) | +6.6% | -1.0% |
| LOD | 32.2% | 3.10 (+1.4%) | +2.5% | +1.5% |
| Sleeping | 32.7% | 3.06 (+0.1%) | -1.9% | +0.1% |
| All on | 30.2% | 3.31 (+8.4%) | +6.6% | +0.5% |

- Missions % now match the report (baseline Wh / run Wh, unrounded; the old +6.5 / +1.3 / +8.2 came from the rounded mission counts).
- Area per battery: the report still marks it pending a check of the baseline coverage value the battery script uses. Treat that column as unconfirmed.
- Missions and area per battery are the planning numbers. Flight minutes per battery is misleading for racing: it draws more power, so the battery lasts fewer minutes, but each minute covers more route.
- Sleeping loses area per battery because its coverage loss outweighs its tiny Wh saving.
- Window sweep (70/80/90%) scales every run equally. Peukert k = 1.28 (worst room-temperature Li-ion value in Omar et al. 2013) cuts usable energy by about 36%, but the relative gains move by under 0.5 points. Battery chemistry changes how far one battery goes, not which technique wins.

## Files

| File | Build step | What it does |
| --- | --- | --- |
| `energy_m100.py` | 1 | M100 energy model: propulsion (Rodrigues 2022 Eq. 3 + thrust factor), turns (kinetic energy on speed-up), Manifold computer, Guidance sensors, X3 camera. Run it alone for a self-check. |
| `validate_m100.py` | 2 | Compares the model with real M100 flights (Rodrigues 2021 dataset). |
| `export_paths.py` | 3 | Converts the MRCPP planner's GPS waypoints to local metres, counts turns, checks clearance. |
| `build_scene.py` | 4 | Builds the CoppeliaSim scene (ground, boundary, no-fly zones, planned paths, quad). |
| `fly_m100.py` | 5, 7 | Flies one mission (takeoff, path, landing) step by step and logs energy. Techniques: `baseline`, `racing` (`--accel`), `lod` (`--lod-dist`, `--lod-margin`), `sleep` (`--min-sleep`), `allon` (all three together). |
| `metrics_m100.py` | 6 | Scores a flight log: coverage (camera-awake steps only), clearance, position error; pass/fail vs the same-seed baseline. |
| `battery_m100.py` | 9 | Battery layer: missions, minutes, route and area per TB47D battery for each run; usable-window and Peukert sweeps; writes `results/battery.csv`. |
| `replay_m100.py` | 10 | Plays a flown run back in CoppeliaSim from its log for presentation clips: ghost baseline, mode colours, trail, labels, live Wh / power / % saved panel. Nothing re-flown. |
| `Dockerfile` | 3 | Environment for running the MRCPP planner on an Apple Silicon Mac (linux/amd64 via Docker Desktop). |

Folders created when you run things: `paths/` (step 3 output), `scenes/` (step 4), `results/` (flight logs, `runs.csv`, `metrics.csv`).

## Setup

Tested on macOS (Apple Silicon M1), Python 3.15, CoppeliaSim Edu 4.10.0.

```
python3 -m venv .venv
source .venv/bin/activate
pip install coppeliasim-zmqremoteapi-client==2.0.4 pyzmq==27.3.0
```

`energy_m100.py`, `validate_m100.py`, `export_paths.py`, `metrics_m100.py` and `fly_m100.py --no-sim` need only the Python standard library.

External inputs (not in this repo):
- MRCPP planner by Raxit et al. 2026: https://github.com/AiRLab-UNO/mrcpp_public (run in Docker, see `Dockerfile`).
- Rodrigues et al. 2021 M100 flight dataset: https://doi.org/10.1184/R1/12683453 (for `validate_m100.py`).

## How to run

```
python energy_m100.py                                   # self-check
python export_paths.py --area-dir <mrcpp results>/rect  # step 3
python build_scene.py --area rect                       # step 4, CoppeliaSim open
python fly_m100.py --area rect --path 1                 # baseline flight (add --no-sim to skip CoppeliaSim)
python fly_m100.py --area rect --path 1 --technique racing            # racing line, 4 m/s^2
python fly_m100.py --area rect --path 1 --technique racing --accel 3  # spare run
python fly_m100.py --area rect --path 1 --technique lod               # LOD: sensors down when far from edges
python fly_m100.py --area rect --path 1 --technique sleep             # sleeping: camera asleep off the mapping lanes
python fly_m100.py --area rect --path 1 --technique allon             # racing + LOD + sleeping in one flight
python metrics_m100.py --log results/rect_path1_baseline_seed1.csv
python battery_m100.py                                  # step 9, after flights and metrics
```

The same seed gives the same GPS error, so the same flight. The CoppeliaSim run and the `--no-sim` run give identical numbers. CoppeliaSim only displays the quad.

Log names: `results/<area>_path<n>_<tag>_seed<seed>.csv`. Tags used in the talk:

| Tag | Run |
| --- | --- |
| `baseline` | Normal flight, 2 m/s^2 |
| `racing-a4` | Racing line, 4 m/s^2 (`racing-a3`, `racing-a5` are the spare runs) |
| `lod` | LOD with the 2.5 m GPS margin |
| `sleep` | Sleeping |
| `allon` | All three |
| `lod-m0` | Old LOD run without the GPS margin (not in the talk) |

## Replay clips (presentation)

CoppeliaSim open with the Rect scene. Nothing is re-flown; the clip plays the logged run with the same-seed baseline as a ghost. `--speed 4` = 4x real time, `--follow` = top-down chase camera.

```
python replay_m100.py --log results/rect_path1_baseline_seed1.csv --follow --speed 4
python replay_m100.py --log results/rect_path1_racing-a4_seed1.csv --follow --speed 4
python replay_m100.py --log results/rect_path1_lod_seed1.csv --follow --speed 4
python replay_m100.py --log results/rect_path1_sleep_seed1.csv --follow --speed 4
python replay_m100.py --log results/rect_path1_allon_seed1.csv --follow --speed 4
```

Ctrl+C stops a replay; the script undoes its scene changes either way.

## Three quality checks

A technique counts only if the drone still does its job. Each run is compared with the baseline flown on the same GPS seed.

| Check | What is measured | Pass limit |
| --- | --- | --- |
| 1. Stay safe | Closest true distance to the field edge or any no-fly zone, whole flight | Never below 0 m (absolute) |
| 2. Photograph the field | Field cut into 0.5 m squares; a square counts if the drone passed within 4 m (half the 8 m lane spacing) with the camera on | At most 1 point less than baseline |
| 3. Stay on course | Sideways distance from the planned line every step, 95th percentile (p95) | Grows at most 1 m vs baseline |

The 1-point and 1 m limits are Cosme's choice, not from a paper. Baseline: 26.56% covered (plan reaches 27.08%), p95 1.49 m.

| Technique | 1. Safe | 2. Area photographed | 3. p95 position error |
| --- | --- | --- | --- |
| Racing line | PASS | -0.31 pt | -0.01 m |
| LOD | PASS | +0.00 pt | +0.00 m |
| Sleeping | PASS | -0.81 pt (near the limit) | +0.00 m |
| All three | PASS | -0.72 pt | -0.01 m |

## Models and key assumptions

- **Propulsion:** Rodrigues et al. 2022, Eq. 3, P = b1 m^1.5 / sqrt(rho) + b0 per flight phase (takeoff, cruise, landing), with M100 mass 3.68 kg and rho 1.225. Cruise 456.26 W. Hover x1.044 (fitted to Rodrigues hover flights).
- **Thrust factor:** while accelerating horizontally at a, the b1 term is scaled by n^1.5 with n = sqrt(1 + (a/g)^2). Source: Bauersfeld & Scaramuzza 2022, Eq. 5 is the momentum-theory hover power, which grows with thrust^1.5. Applying that exponent to the extra thrust during acceleration is our extension, not something the paper does. Straight cruise unchanged. Applies to baseline and techniques. Example: 456 W -> 510 W at 4 m/s^2. k = 1.5 is the theory value, not fitted; a k fitted to the Rodrigues data may replace it.
- **Turns:** kinetic energy 1/2 m (v^2 - v_prev^2) charged when speeding up after a corner, nothing on braking. This is our variant of the Datsko et al. 2024 turn cost (assumes 100% conversion; real rotors are 60-70%, Bangura 2016). Prof. Newaz's 68.21 Wh comparison uses motors only; a total that includes our corner term is an upper bound against it.
- **Avionics:** Manifold 5-15 W (9 W working, Bessa 2017; idle 5 W + 1 W per task x4, our split), Guidance 2.4 W per sensor x5, X3 camera 11 W moving / 9 W static / 9 W asleep. Total about 32 W vs 456 W motors.
- **Motion:** tracking controller with M100 tilt dynamics identified by Sa et al. 2017 (Table II: about 0.5 s to a new tilt), capped at DJI limits (35 deg tilt, 150 deg/s yaw, 5 / 4 m/s climb / descent, 17 m/s). Outer-loop gains are our assumption.
- **GPS:** slowly wandering error (Virágh et al. 2014 model), 1.02 m per axis (DJI +/-2.5 m read as a 95% bound), fixed seed. The drone steers on GPS only, never on its true position.
- **Mission:** takeoff 2.5 m/s, cruise 8.39 m/s, landing 1.5 m/s (Rodrigues 2021 speeds). Corners cut 2 m (our reading of the MRCPP energy estimator's settings).
- **Speed plan:** braking and cornering share one acceleration budget ("friction circle"). Acceleration ramps in and out (S-curve) with a jerk limit of 8 m/s^3, which gives the baseline a 0.5 s ramp, matching the M100's measured tilt response (Sa 2017); harder settings ramp longer. Corners tighter than 1 m radius (hairpins) become stop, turn, go; the drone also turns to face the next leg before leaving the start (DJI waypoint style). The 1 m, 10 deg alignment and 8 m/s^3 values are our choices.
- **Tilt limit:** the drone's actual tilt is held at 35 deg (as the M100 attitude controller does). "Tilt-limit hits" counts steps where it touched 35 deg; our rule is 0.
- **Battery:** DJI TB47D, 99.9 Wh, 22.2 V, 4.5 Ah. Usable window 80% (70/90 swept; our choice). Peukert: usable Wh = 99.9 x window x (4.5 A / I)^(k-1), I = average power / 22.2 V, reference current 1C (our choice). k = 1.00 headline, 1.05 / 1.10 / 1.28 swept (Omar et al. 2013 range for Li-ion). No voltage curve.
- **Quality pass rules:** see "Three quality checks".

## Assumptions (flagged in the talk)

- **Guidance per sensor:** 2.4 W each = DJI's 12 W for 5 sensors split evenly. DJI does not document switching single sensors off; LOD assumes it can (2 of 5 on, computer idle: 20.8 W instead of 32 W).
- **Camera asleep:** 9 W, the published static figure. No asleep figure is published; 9 W is the cautious choice, so the sleeping saving is not overstated.
- **Thrust exponent:** k = 1.5 from Bauersfeld 2022 Eq. 5 (hover theory), applied to acceleration as our extension.
- **Corner term:** our variant of Datsko 2024; totals with it are an upper bound vs Newaz's 68.21 Wh.
- **Pass limits:** 1 point coverage, 1 m p95 (Cosme's choice).
- **Battery:** 80% window and 1C reference current (our choice).
- **Simulator steers perfectly** (kinematic, no drift in hard turns), so the racing-line saving is a best case. No wind, one route, mostly one GPS seed.
- **Simulated, not measured.** Energy comes from models fitted to real flights, not a wattmeter.

Full decision log: `../plan/drone-plan.md`. Sources: `../plan/citations.md`.

## Main sources

Full entries, with what we use from each and its limits: `../plan/citations.md`.

- Rodrigues, T. A., et al. (2021). In-flight positional and energy use data set of a DJI Matrice 100 quadcopter for small package delivery. *Scientific Data* 8, 155. https://doi.org/10.1038/s41597-021-00930-x
- Rodrigues, T. A., et al. (2022). Drone flight data reveal energy and greenhouse gas emissions savings for very small package delivery. *Patterns* 3(8), 100569.
- Bauersfeld, L., & Scaramuzza, D. (2022). Range, Endurance, and Optimal Speed Estimates for Multicopters. *IEEE RA-L*. arXiv:2109.04741. (Eq. 5, hover power.)
- Datsko, D., Nekovar, F., Penicka, R., & Saska, M. (2024). Energy-Aware Multi-UAV Coverage Mission Planning With Optimal Speed of Flight. *IEEE RA-L* 9(3), 2893-2900.
- Bangura, M., Melega, M., Naldi, R., & Mahony, R. (2016). Aerodynamics of Rotor Blades for Quadrotors. arXiv:1601.00733.
- Sa, I., Kamel, M., Khanna, R., Popovic, M., Nieto, J., & Siegwart, R. (2017). Dynamic System Identification, and Control for a cost effective open-source VTOL MAV. arXiv:1701.08623. (Table II, M100 attitude dynamics.)
- Bessa, T., et al. (2017). JetsonLEAP: a framework to measure power on a heterogeneous system-on-a-chip device. arXiv:1706.03042.
- Virágh, C., Vásárhelyi, G., Tarcai, N., Szörényi, T., Somorjai, G., Nepusz, T., & Vicsek, T. (2014). Flocking algorithm for autonomous flying robots. *Bioinspiration & Biomimetics* 9(2), 025012. arXiv:1310.3601.
- Raxit, S., Fuentes, J., Padrao, P., Newaz, A. A. R., Hoque, M. T., Kulp, M., & Bobadilla, L. (2026). Energy-Efficient Multi-Robot Coverage Path Planning of Non-Convex Regions of Interests. arXiv:2604.22189. Code: https://github.com/AiRLab-UNO/mrcpp_public
- DJI Matrice 100 specifications: https://www.dji.com/support/product/matrice100 ; DJI E800 specifications: https://www-v1.dji.com/e800/spec.html
