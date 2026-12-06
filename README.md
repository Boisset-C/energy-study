# Drone part: game-engine techniques for energy saving on a DJI Matrice 100

Course project, CSCI 4490 Autonomous Robotics (Fall 2026).

**Question:** which game-engine optimization techniques (LOD, culling, sleeping idle objects, dead reckoning, path smoothing, throttled replanning, racing line) save energy on a battery-limited robot, and how much, per subsystem? This folder is the drone half. A Pioneer 3-DX ground robot half follows the same method.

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
| 7 | Techniques, one at a time | Racing line done; next: LOD |
| 8 | Run matrix + results table | Not started |
| 9 | Battery layer | Not started |
| 10 | Live demo script | Not started |

## Results so far (Rect path 1, seed 1, all from flown runs)

| Run | Total Wh | vs baseline | Flight s | Tilt-limit hits | Coverage (flown / planned) | Position p95 | Quality |
| --- | --- | --- | --- | --- | --- | --- | --- |
| Baseline (2 m/s^2) | 26.143 | reference | 187.9 | 0 | see racing row | (baseline) | reference |
| Racing line, 3 m/s^2 | 24.941 | -4.6% | 178.0 | 0 | not yet scored | | |
| **Racing line, 4 m/s^2** | **24.500** | **-6.3%** | 174.2 | 0 | 26.25% / 27.08% (-0.31 pt) | 1.48 m (-0.01 m) | PASS all 3 |
| Racing line, 5 m/s^2 | 24.742 | -5.4% | 175.7 | 6 (fails our 0-hit rule) | not yet scored | | |

- Racing line at 4 m/s^2 saves 6.3% with no quality cost. Checked on GPS seeds 1-5: 0 tilt hits, saving 6.2-6.3% on every seed.
- Harder is not better: at 5 m/s^2 the longer speed ramps (same jerk limit) cost more time than the harder corners save, and the drone touches its 35 deg tilt limit.
- Path propulsion of the baseline is 23.00 Wh = 1.01 x Prof. Newaz's Rect fleet average per path (68.21 Wh / 3).
- Coverage is low by design: the Rect field is split between 3 drones, so path 1 covers about a third.

## Files

| File | Build step | What it does |
| --- | --- | --- |
| `energy_m100.py` | 1 | M100 energy model: propulsion (Rodrigues 2022 Eq. 3 + thrust factor), turns (kinetic energy on speed-up), Manifold computer, Guidance sensors, X3 camera. Run it alone for a self-check. |
| `validate_m100.py` | 2 | Compares the model with real M100 flights (Rodrigues 2021 dataset). |
| `export_paths.py` | 3 | Converts the MRCPP planner's GPS waypoints to local metres, counts turns, checks clearance. |
| `build_scene.py` | 4 | Builds the CoppeliaSim scene (ground, boundary, no-fly zones, planned paths, quad). |
| `fly_m100.py` | 5, 7 | Flies one mission (takeoff, path, landing) step by step and logs energy. Techniques: `baseline`, `racing` (`--accel`). |
| `metrics_m100.py` | 6 | Scores a flight log: coverage, clearance, position error; pass/fail vs the same-seed baseline. |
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
python metrics_m100.py --log results/rect_path1_baseline_seed1.csv
```

The same seed gives the same GPS error, so the same flight. The CoppeliaSim run and the `--no-sim` run give identical numbers. CoppeliaSim only displays the quad.

## Models and key assumptions

- **Propulsion:** Rodrigues et al. 2022, Eq. 3, P = b1 m^1.5 / sqrt(rho) + b0 per flight phase (takeoff, cruise, landing), with M100 mass 3.68 kg and rho 1.225. Cruise 456.26 W. Hover x1.044 (fitted to Rodrigues hover flights).
- **Thrust factor:** while accelerating horizontally at a, the b1 term is scaled by n^1.5 with n = sqrt(1 + (a/g)^2) (momentum theory, as in Bauersfeld & Scaramuzza 2022, Eq. 5). Straight cruise unchanged. Applies to baseline and techniques. k = 1.5 is the theory value; a k fitted to the Rodrigues data may replace it.
- **Turns:** kinetic energy 1/2 m (v^2 - v_prev^2) charged when speeding up (Datsko et al. 2024).
- **Avionics:** Manifold 5-15 W (9 W baseline, linear per-task load), Guidance 2.4 W per sensor x5, X3 camera 11 W moving / 9 W static.
- **Motion:** tracking controller with M100-identified tilt dynamics (Sa et al. 2017), capped at DJI limits (35 deg tilt, 150 deg/s yaw, 5 / 4 m/s climb / descent, 17 m/s). Outer-loop gains are our assumption.
- **GPS:** slowly wandering error (Virágh et al. 2014 model), 1.02 m per axis (DJI +/-2.5 m read as a 95% bound), fixed seed. The drone steers on GPS only, never on its true position.
- **Mission:** takeoff 2.5 m/s, cruise 8.39 m/s, landing 1.5 m/s (Rodrigues 2021 speeds). Corners cut 2 m (our reading of the MRCPP energy estimator's settings).
- **Speed plan:** braking and cornering share one acceleration budget ("friction circle"). Acceleration ramps in and out (S-curve) with a jerk limit of 8 m/s^3, which gives the baseline a 0.5 s ramp, matching the M100's measured tilt response (Sa 2017); harder settings ramp longer. Corners tighter than 1 m radius (hairpins) become stop, turn, go; the drone also turns to face the next leg before leaving the start (DJI waypoint style). The 1 m, 10 deg alignment and 8 m/s^3 values are our choices.
- **Tilt limit:** the drone's actual tilt is held at 35 deg (as the M100 attitude controller does). "Tilt-limit hits" counts steps where it touched 35 deg; our rule is 0.
- **Quality pass rules:** never crossing the field edge or a no-fly zone (absolute). Coverage may drop at most 1 point and position error p95 may rise at most 1 m vs the same-seed baseline (our choice).

Full decision log: `../plan/drone-plan.md`. Sources: `../plan/citations.md`.

## Main sources

- Rodrigues, T. A., et al. (2021). In-flight positional and energy use data set of a DJI Matrice 100 quadcopter for small package delivery. *Scientific Data* 8, 155.
- Rodrigues, T. A., et al. (2022). Drone flight data reveal energy and greenhouse gas emissions savings for very small package delivery. *Patterns* 3(8), 100569.
- Bauersfeld, L., & Scaramuzza, D. (2022). Range, endurance, and optimal speed estimates for multicopters. *IEEE RA-L*. arXiv 2109.04741.
- Datsko, M., et al. (2024). Energy-aware multi-UAV coverage mission planning with optimal speed of flight. *IEEE RA-L* 9(3). arXiv 2402.10529.
- Sa, I., et al. (2017). Dynamic system identification, and control for a cost-effective and open-source multi-rotor MAV. arXiv 1701.08623.
- Virágh, C., et al. (2014). Flocking algorithm for autonomous flying robots. *Bioinspiration & Biomimetics* 9, 025012. arXiv 1310.3601.
- Raxit, S., et al. (2026). MRCPP multi-robot coverage path planner. arXiv 2604.22189. Code: AiRLab-UNO/mrcpp_public.
- DJI Matrice 100 specifications: https://www.dji.com/support/product/matrice100
