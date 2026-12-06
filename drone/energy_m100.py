"""
energy_m100.py  -  DJI Matrice 100 energy model (build step 1 of 10)

CSCI 4490 game-engine-techniques energy study, drone part.

WHAT THIS FILE IS
    A plain-Python module (standard library only, Python 3.8+) that converts
    the drone's simulated state into power (W) and energy (J, Wh), split per
    subsystem. It does not move the drone. CoppeliaSim's stock quadcopter
    flies the path (D27); this module only does the energy bookkeeping.

    Used two ways with identical code (D17):
      1. Live: the bridge script (step 5) calls EnergyModel.step() every
         0.05 s of simulated time and shows the running Wh counter.
      2. Offline: the same step() is replayed over a logged CSV.

THREE LAYERS (kept separate, as in the study's method)
    Simulated : CoppeliaSim gives speed, flight phase, elapsed sim time,
                and which devices / tasks are switched on. Nothing else.
    Empirical : power values come from published measurements or specs
                (sources next to every number in the M100 dict below).
    Derived   : energy = power x dt, summed every step on SIMULATED time
                (D14). Faster-than-real-time runs give identical energy.

    This is NOT a watt measurement. It is a simulated mission converted to
    energy through measured / published power models.

UNITS (everywhere)
    SI only inside the model: W, J, s, m/s, kg, kg/m^3, m/s^2, Hz.
    Variable names carry the unit as a suffix: _w, _j, _s, _mps, _kg, _hz.
    Wh appears only in summary() output: 1 Wh = 3600 J.

WHERE EACH TECHNIQUE TOUCHES THIS MODULE (Jaiem et al. 2021 levels)
    Component level : the parameter dicts (M100, future MAVIC_AIR). Choosing
                      hardware / power values, no behavior change.
    System level    : techniques that switch devices or change compute rates
                      during the run. They reach this module through the
                      per-step State flags:
                        - LOD (D19)                 -> lod_far, guidance_on
                        - Culling (D20, on hold)    -> guidance_on / tasks
                        - Sleeping (D21)            -> camera_awake,
                                                       image_processing load
                        - Dead reckoning (D22)      -> position_update load
                        - Throttled replanning (D24)-> replanning load
    Mission level   : techniques that change the trajectory itself. They
                      reach this module only through speed and time:
                        - Path smoothing (D23)      -> fewer speed-ups
                                                       (turns line) + time
                        - Altitude LOD (D25)        -> climb phase + time

BUILD STATUS
    Battery layer (D29) is a later step (step 9). Only a hook exists here.
"""

import math
from dataclasses import dataclass, field
from typing import Dict, Optional


# ---------------------------------------------------------------------------
# 1. PARAMETERS  (component level, Jaiem 2021)
# ---------------------------------------------------------------------------
# One dict per airframe. Every number has its unit and source. Nothing below
# this block hard-codes a power value: all derived numbers (e.g. ~456 W
# cruise) are computed from these inputs at run time.
#
# To refit another airframe (e.g. Prof. Newaz's Mavic Air logs, Raxit et al.
# 2026), copy this dict as MAVIC_AIR and replace the values. The code below
# does not change.
#
# To change a value for one run without editing this file:
#     model = EnergyModel(M100, mass_kg=3.2)
# Unknown keys raise an error, so a typo cannot silently do nothing.

M100 = {
    "name": "DJI Matrice 100",

    # --- Airframe and environment -----------------------------------------
    # Takeoff mass with no payload, incl. Rodrigues' ~1.2 kg sensor/computer
    # box, which stands in for our Manifold + Guidance + X3.
    # Inside the fitted range (3.68 to 4.18 kg). Decision: step 1 #1 (A).
    # Source: Rodrigues et al. 2021, Sci Data 8:155.
    "mass_kg": 3.68,

    # Air density, sea-level ISA. Rodrigues used local airport readings
    # (KAGC); we use the standard value. Unit: kg/m^3.
    "rho_kg_m3": 1.225,

    # Gravity, m/s^2. Not used by Eq. 3 directly (Rodrigues folds g and the
    # rotor disk area into b1) but kept for later layers.
    "g_mps2": 9.81,

    # --- Propulsion: Rodrigues et al. 2022, Patterns 3(8):100569 -----------
    # Eq. 3:  E = (b1 * m^1.5 / sqrt(rho) + b0) * t
    # so the average power of a phase is  P = b1 * m^1.5 / sqrt(rho) + b0.
    # Table 1 coefficients (bootstrap std. error in comments).
    # UNITS: the paper does not state them. We read P in W with m in kg and
    # rho in kg/m^3. Check: m = 3.68 kg gives cruise ~456 W; the paper's
    # ~0.08 MJ/km at 6 m/s is ~480 W. Consistent. (Fairly confident, not
    # confirmed by the authors.)
    # b1 unit under this reading: W * (kg/m^3)^0.5 / kg^1.5.  b0 unit: W.
    "phase_coef": {
        #            b1      b0
        "takeoff": (80.4,  13.8),    # +/-2.6, +/-18.9   R^2 0.84
        "cruise":  (68.9,  16.8),    # +/-2.0, +/-15.0   R^2 0.85
        "landing": (71.5, -24.3),    # +/-1.7, +/-12.5   R^2 0.90
    },
    # Rodrigues has no separate hover phase and found that speed (4-12 m/s)
    # and wind barely change average power, so hover uses cruise.
    "hover_uses_phase": "cruise",
    # Hover correction (step 2 wrap-up decision 3 = B). Measured hover in
    # Rodrigues 2021 route H (n = 4 flights, 0 g, 3 m): 476.4 W vs 456.3 W
    # from cruise coefficients -> 476.4 / 456.3 = 1.044. Fitted on 4 flights
    # at one altitude: stated as a limit. Applies only to phase "hover".
    "hover_factor": 1.044,

    # --- Thrust factor (decision 7.3 C, Dec 6) -------------------------------
    # Rodrigues' phase averages come from gentle flights. When the drone
    # brakes, speeds up or corners with horizontal acceleration a, it must
    # make more thrust than its weight:
    #     n = T / (m g) = sqrt(1 + (a / g)^2)          (load factor)
    # Rotor induced power grows ~ thrust^1.5 (momentum theory; used in
    # Bauersfeld & Scaramuzza 2022, RA-L, Eq. 5, arXiv 2109.04741). So only
    # the thrust-driven b1 term of Rodrigues Eq. 3 is scaled:
    #     P = b1 * m^1.5 * n^k / sqrt(rho) + b0
    # Straight cruise: a = 0 -> n = 1 -> unchanged (step 2 validation holds).
    # Applied to baseline and techniques alike. k = 1.5 is the theory value;
    # a k fitted to Rodrigues flights.csv may replace it (then results are
    # reported as a range between the two). Hand check: a = 2 m/s^2 ->
    # 469.89 W, a = 4 m/s^2 -> 509.99 W (cruise 456.26 W).
    "thrust_factor_on": True,
    "thrust_factor_k": 1.5,

    # --- Turns: Datsko et al. 2024, IEEE RA-L 9(3), arXiv 2402.10529 -------
    # Decision: step 1 #2 (B) = time + kinetic energy on speed-up only.
    #   - Time: slower corners mean more steps at propulsion power. This
    #     happens by itself because energy is integrated on sim time.
    #   - Kinetic: 1/2 * m * (v_now^2 - v_prev^2) added when speed rises;
    #     braking adds nothing. Matches Datsko's TOPPRA variant ("sum of
    #     kinetic energy differences") and D2 (brake in, accelerate out).
    #     Supported by Di Franco & Buttazzo 2015 (higher measured power
    #     while accelerating; cited from memory, medium confidence).
    # Comparison note: option A (time only) is Datsko's main method and what
    # Prof. Newaz's MRCPP energy_estimator uses. So "total minus the turns
    # line" is what we compare to his 68.21 Wh (D11). Total with the turns
    # line is our upper bound. Small double-count risk: Rodrigues' phase
    # averages already include some acceleration.
    "count_kinetic_on_speedup": True,

    # --- Manifold onboard computer (NVIDIA Tegra K1) ------------------------
    # Idle: 5 W = low end of DJI's stated 5-15 W.
    # Source: DJI Manifold User Manual v1.2. Decision: step 1 #3 (A).
    "manifold_idle_w": 5.0,
    # Max: 15 W (DJI spec; Bessa et al. 2017 arXiv 1706.03042: TK1 peaks
    # at ~15 W, ~9 W under single-core load).
    "manifold_max_w": 15.0,
    # Baseline working draw is 9 W (Bessa 2017), so 9 - 5 = 4 W of work.
    # Decision: step 1 #5 (A) = linear utilization model, per task:
    #     P = idle + sum_i( share_i * u_i ),  capped at max
    #     u_i = task load relative to baseline (1.0 = baseline rate).
    # The linear form P = idle + (max - idle) * u is the standard server
    # power model (survey: arXiv 2004.12335, 1-26% error).
    # ASSUMPTION (flagged): the 4 W is split EQUALLY, 1 W per task.
    # No source gives per-task watts for the TK1. A sourced split later is
    # a change to these four numbers only.
    "manifold_task_share_w": {
        "replanning":       1.0,   # path-ahead check (D24)
        "position_update":  1.0,   # full position estimate (D22)
        "image_processing": 1.0,   # photo processing (D21)
        "sensor_fusion":    1.0,   # Guidance stream processing (D19)
    },
    # Baseline rate of each task, used by load_from_rate() to turn a rate
    # in Hz into a load u. Tasks with None are on/off (u = 0 or 1).
    "manifold_task_baseline_hz": {
        "replanning":      20.0,   # D24 baseline path check, 20 Hz
        "position_update": 20.0,   # ASSUMPTION: full update every 0.05 s
                                   # sim step in the baseline
        "image_processing": None,  # on/off
        "sensor_fusion":    None,  # on/off
    },

    # --- Guidance obstacle-sensing system -----------------------------------
    # DJI spec: 12 W for the 5-sensor system. 2.4 W per sensor assumes an
    # even split (D4). Switching single sensors off (LOD, D19) is a FLAGGED
    # assumption: DJI does not document per-sensor power-off.
    "guidance_sensor_w": 2.4,
    "guidance_sensor_count": 5,

    # --- Zenmuse X3 camera + gimbal -----------------------------------------
    # Gimbal output power with camera: 9 W static, 11 W in motion.
    # Source: X3 spec as listed by DSLRPros and Drone-World (not yet found
    # on DJI's own page; medium-strength source). Decision: step 1 #4 (A).
    "x3_moving_w": 11.0,
    "x3_static_w": 9.0,
    # Asleep between photos (D21 sleeping). No published value. Uses the
    # static figure as a stand-in: gimbal keeps stabilizing, camera idle.
    # Conservative. Decision: step 1 #6 (A).
    "x3_sleep_w": 9.0,
    # Below this ground speed the drone counts as "static" for the camera.
    # Trivial threshold, our choice.
    "moving_threshold_mps": 0.1,
}


# ---------------------------------------------------------------------------
# 2. PER-STEP STATE  (what the simulator hands over each 0.05 s)
# ---------------------------------------------------------------------------
# Only information a real M100 would have (Cosme's no-cheating rule).
# Defaults = full-fidelity baseline (every device on, every task at its
# baseline rate).

@dataclass
class State:
    # Flight phase: "ground" (motors off), "takeoff", "cruise", "hover",
    # "landing". Set by the bridge script from the mission stage.
    phase: str = "cruise"

    # Horizontal ground speed, m/s. Used for the kinetic (turns) term and
    # for camera moving/static.
    speed_mps: float = 0.0

    # Horizontal acceleration magnitude, m/s^2 (braking, speeding up and
    # cornering together). Drives the thrust factor. 0 = steady flight.
    accel_mps2: float = 0.0

    # Number of Guidance sensors powered (0-5). LOD far = 2 (D19).
    guidance_on: int = 5

    # Camera awake (True) or asleep between photos (False). D21.
    camera_awake: bool = True

    # Manifold task loads u (1.0 = baseline rate, 0.0 = off).
    # Use load_from_rate() to convert a rate in Hz.
    manifold_load: Dict[str, float] = field(default_factory=lambda: {
        "replanning": 1.0,
        "position_update": 1.0,
        "image_processing": 1.0,
        "sensor_fusion": 1.0,
    })

    # LOD far zone (D19): Manifold drops to idle (all tasks u = 0).
    lod_far: bool = False


def load_from_rate(params: dict, task: str, rate_hz: float) -> float:
    """Turn a task rate in Hz into a load u relative to baseline.

    Example: replanning at 2 Hz with baseline 20 Hz -> u = 0.1.
    Throttled replanning (D24) and dead reckoning (D22) use this.
    """
    base_hz = params["manifold_task_baseline_hz"][task]
    if base_hz is None:
        raise ValueError(f"task '{task}' is on/off; set its load to 0 or 1")
    return rate_hz / base_hz


# ---------------------------------------------------------------------------
# 3. POWER FUNCTIONS  (each returns watts for one subsystem)
# ---------------------------------------------------------------------------

def propulsion_power_w(params: dict, phase: str, accel_mps2: float = 0.0) -> float:
    """Rodrigues 2022 Eq. 3 with thrust factor, in W:
        P = b1 * m^1.5 * n^k / sqrt(rho) + b0,  n = sqrt(1 + (a/g)^2).

    Phase-average power, not instantaneous. "ground" = motors off = 0 W.
    accel_mps2 = 0 (default) gives plain Rodrigues Eq. 3.
    """
    if phase == "ground":
        return 0.0
    factor = 1.0
    if phase == "hover":
        phase = params["hover_uses_phase"]
        factor = params["hover_factor"]
    b1, b0 = params["phase_coef"][phase]
    m_kg = params["mass_kg"]
    rho = params["rho_kg_m3"]
    n_k = 1.0
    if params["thrust_factor_on"] and accel_mps2 != 0.0:
        n = math.sqrt(1.0 + (accel_mps2 / params["g_mps2"]) ** 2)
        n_k = n ** params["thrust_factor_k"]
    return (b1 * m_kg ** 1.5 * n_k / math.sqrt(rho) + b0) * factor


def turn_energy_j(params: dict, v_prev_mps: float, v_now_mps: float) -> float:
    """Kinetic energy to speed back up, J (Datsko 2024, decision B).

    1/2 * m * (v_now^2 - v_prev^2) when speed rises, 0 when it falls.
    This is energy for the step, not power. It covers every horizontal
    speed-up, including the first one after takeoff (usually small vs the
    turns over a full coverage path).
    """
    if not params["count_kinetic_on_speedup"]:
        return 0.0
    d_v2 = v_now_mps ** 2 - v_prev_mps ** 2
    if d_v2 <= 0.0:
        return 0.0
    return 0.5 * params["mass_kg"] * d_v2


def manifold_power_w(params: dict, state: State) -> float:
    """Manifold power, W: idle + sum(share_i * u_i), capped at max.

    LOD far (D19) forces every task to 0, so the Manifold sits at idle.
    """
    idle_w = params["manifold_idle_w"]
    if state.lod_far:
        return idle_w
    work_w = 0.0
    for task, share_w in params["manifold_task_share_w"].items():
        u = state.manifold_load.get(task, 0.0)
        if u < 0.0:
            raise ValueError(f"negative load for task '{task}'")
        work_w += share_w * u
    return min(idle_w + work_w, params["manifold_max_w"])


def guidance_power_w(params: dict, state: State) -> float:
    """Guidance power, W: 2.4 W per powered sensor (D4, D19)."""
    n = state.guidance_on
    if not 0 <= n <= params["guidance_sensor_count"]:
        raise ValueError(f"guidance_on must be 0-5, got {n}")
    return params["guidance_sensor_w"] * n


def camera_power_w(params: dict, state: State) -> float:
    """X3 camera + gimbal power, W: moving 11, static 9, asleep 9."""
    if not state.camera_awake:
        return params["x3_sleep_w"]
    if state.speed_mps > params["moving_threshold_mps"]:
        return params["x3_moving_w"]
    return params["x3_static_w"]


# ---------------------------------------------------------------------------
# 4. ENERGY ACCUMULATOR  (the part the sim and the offline script call)
# ---------------------------------------------------------------------------

SUBSYSTEMS = ("propulsion", "turns", "manifold", "guidance", "camera")


class EnergyModel:
    """Running energy totals per subsystem, on simulated time.

    Usage (live, every 0.05 s of sim time):
        model = EnergyModel(M100)
        model.reset(initial_speed_mps=0.0)
        powers = model.step(0.05, State(phase="cruise", speed_mps=8.39))
        print(model.summary())

    Usage (offline): loop over logged rows, build a State per row, call
    step() with the logged dt. Same code, same numbers.
    """

    def __init__(self, params: dict, battery=None, **overrides):
        # Copy so overrides never change the shared M100 dict.
        self.params = dict(params)
        for key, value in overrides.items():
            if key not in self.params:
                raise KeyError(f"unknown parameter '{key}'")
            self.params[key] = value

        # Battery hook (D29, build step 9). Any object with a method
        # draw(power_w, dt_s). None = no battery layer yet.
        self.battery = battery

        self.reset()

    def reset(self, initial_speed_mps: float = 0.0) -> None:
        """Zero all totals. Call before each run."""
        self.energy_j = {name: 0.0 for name in SUBSYSTEMS}
        self.sim_time_s = 0.0
        self.steps = 0
        self._v_prev_mps = initial_speed_mps

    def step(self, dt_s: float, state: State) -> Dict[str, float]:
        """Add one time step. Returns this step's power per subsystem, W.

        The "turns" entry is the step's kinetic energy divided by dt, so
        every entry is in W and can go straight into the CSV log.
        """
        if dt_s <= 0.0:
            raise ValueError("dt_s must be positive")

        p = self.params
        turn_j = turn_energy_j(p, self._v_prev_mps, state.speed_mps)

        powers_w = {
            "propulsion": propulsion_power_w(p, state.phase, state.accel_mps2),
            "turns": turn_j / dt_s,
            "manifold": manifold_power_w(p, state),
            "guidance": guidance_power_w(p, state),
            "camera": camera_power_w(p, state),
        }

        # Energy = power x dt, per subsystem (turns added as energy directly
        # to avoid a divide-then-multiply rounding step).
        for name in SUBSYSTEMS:
            if name == "turns":
                self.energy_j[name] += turn_j
            else:
                self.energy_j[name] += powers_w[name] * dt_s

        total_w = sum(powers_w.values())
        if self.battery is not None:
            self.battery.draw(total_w, dt_s)   # hook only, step 9

        self._v_prev_mps = state.speed_mps
        self.sim_time_s += dt_s
        self.steps += 1
        return powers_w

    def summary(self) -> Dict[str, Dict[str, float]]:
        """Totals per subsystem and overall, in J and Wh.

        "total_excl_turns" = the figure comparable to Prof. Newaz's
        estimator (time-only turn cost, option A).
        """
        out = {}
        for name in SUBSYSTEMS:
            j = self.energy_j[name]
            out[name] = {"J": j, "Wh": j / 3600.0}
        total_j = sum(self.energy_j.values())
        excl_j = total_j - self.energy_j["turns"]
        out["total"] = {"J": total_j, "Wh": total_j / 3600.0}
        out["total_excl_turns"] = {"J": excl_j, "Wh": excl_j / 3600.0}
        out["sim_time_s"] = {"s": self.sim_time_s}
        return out


# ---------------------------------------------------------------------------
# 5. SELF-CHECK  (run: python3 energy_m100.py)
# ---------------------------------------------------------------------------
# Compares the module against numbers worked out by hand. Nothing here is
# used by the sim.
#
# Hand calculation (M100 defaults):
#   m^1.5 / sqrt(rho) = 3.68^1.5 / sqrt(1.225) = 7.05946 / 1.10680 = 6.37828
#   Cruise propulsion = 68.9 * 6.37828 + 16.8 = 456.26 W
#   Baseline avionics = Manifold 9 + Guidance 12 + camera 11 = 32 W
#   LOD far avionics  = Manifold 5 + Guidance 2*2.4 + camera 11 = 20.8 W
#   Replanning at 2 Hz: Manifold = 5 + 0.1 + 1 + 1 + 1 = 8.1 W
#   Hover propulsion  = 456.26 * 1.044 = 476.34 W
#
# Test flight: 60 s straight at 8.39 m/s, then one turn: 2 s braking to
# 4.0 m/s and 2 s speeding back up to 8.39 m/s. 64 s total, all baseline.
#   propulsion = 456.26 W * 64 s          = 29200.9 J
#   turns      = 0.5*3.68*(8.39^2 - 4.0^2) = 100.1 J
#   manifold   = 9 W * 64 s               =   576.0 J
#   guidance   = 12 W * 64 s              =   768.0 J
#   camera     = 11 W * 64 s              =   704.0 J
#   total                                 = 31349.0 J = 8.708 Wh

def _self_check() -> bool:
    ok = True

    def check(label, got, expected, tol):
        nonlocal ok
        good = abs(got - expected) <= tol
        ok = ok and good
        print(f"  {'PASS' if good else 'FAIL'}  {label:<34} "
              f"got {got:10.2f}   expected {expected:10.2f}")

    p = M100
    print("Instant power, W")
    check("cruise propulsion", propulsion_power_w(p, "cruise"), 456.26, 0.01)
    check("hover propulsion (x1.044)", propulsion_power_w(p, "hover"), 476.34, 0.01)
    check("cruise, a = 2 m/s^2 (thrust factor)",
          propulsion_power_w(p, "cruise", 2.0), 469.89, 0.01)
    check("cruise, a = 4 m/s^2 (thrust factor)",
          propulsion_power_w(p, "cruise", 4.0), 509.99, 0.01)
    base = State(phase="cruise", speed_mps=8.39)
    avionics = (manifold_power_w(p, base) + guidance_power_w(p, base)
                + camera_power_w(p, base))
    check("baseline avionics", avionics, 32.0, 1e-9)
    far = State(phase="cruise", speed_mps=8.39, guidance_on=2, lod_far=True)
    avionics_far = (manifold_power_w(p, far) + guidance_power_w(p, far)
                    + camera_power_w(p, far))
    check("LOD far avionics", avionics_far, 20.8, 1e-9)
    throttled = State(phase="cruise", speed_mps=8.39)
    throttled.manifold_load["replanning"] = load_from_rate(p, "replanning", 2.0)
    check("Manifold, replanning 2 Hz", manifold_power_w(p, throttled), 8.1, 1e-9)

    print("Test flight, 64 s, J")
    dt_s = 0.05
    model = EnergyModel(M100)
    model.reset(initial_speed_mps=8.39)
    v_cruise, v_turn = 8.39, 4.0
    for _ in range(1200):                         # 60 s straight
        model.step(dt_s, State(speed_mps=v_cruise))
    for k in range(1, 41):                        # 2 s braking
        v = v_cruise - (v_cruise - v_turn) * k / 40
        model.step(dt_s, State(speed_mps=v))
    for k in range(1, 41):                        # 2 s speeding up
        v = v_turn + (v_cruise - v_turn) * k / 40
        model.step(dt_s, State(speed_mps=v))

    s = model.summary()
    check("sim time (s)", s["sim_time_s"]["s"], 64.0, 1e-6)
    check("propulsion", s["propulsion"]["J"], 29200.88, 0.5)
    check("turns", s["turns"]["J"], 100.08, 0.01)
    check("manifold", s["manifold"]["J"], 576.0, 1e-6)
    check("guidance", s["guidance"]["J"], 768.0, 1e-6)
    check("camera", s["camera"]["J"], 704.0, 1e-6)
    check("total", s["total"]["J"], 31348.96, 0.5)
    check("total (Wh)", s["total"]["Wh"], 8.708, 0.001)

    print("Override check")
    light = EnergyModel(M100, mass_kg=3.2)
    check("cruise propulsion at 3.2 kg",
          propulsion_power_w(light.params, "cruise"), 373.15, 0.05)
    check("shared M100 dict unchanged", M100["mass_kg"], 3.68, 0.0)

    print("ALL PASS" if ok else "SOME CHECKS FAILED")
    return ok


if __name__ == "__main__":
    import sys
    sys.exit(0 if _self_check() else 1)
