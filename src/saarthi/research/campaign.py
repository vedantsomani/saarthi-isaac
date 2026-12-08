"""Batch mission runs for research studies: seeds x profiles x plant perturbations, in parallel.

One run = one scenario with a given seed, physics-fidelity profile and optional plant perturbation.
Perturbations change the *true* aircraft (a temporary copy of the aircraft YAML) while the firmware
keeps the NOMINAL parameters, i.e. the controller is tuned on a model that is wrong in the way the
provisional values may be wrong. Runs are independent processes (the firmware DLL holds global
state per load), deterministic for a given spec, and return a flat dict of metrics.
"""
from __future__ import annotations

import copy
from dataclasses import dataclass, field
import math
import os
from pathlib import Path
import tempfile
import time

import yaml

ROOT = Path(__file__).resolve().parents[3]

# Plant factors a study may perturb: name -> (YAML path, mode). "scale" multiplies the nominal value
# (lists element-wise), "set" replaces it. Paths address the aircraft YAML; {value: ...} wrappers are kept.
PLANT_FACTORS = {
    "mass_kg": (("mass", "total_kg"), "set"),
    "inertia_scale": (("mass", "inertia_kg_m2"), "scale"),
    "thrust_coeff_scale": (("rotors", "thrust_coefficient"), "scale"),
    "torque_coeff_scale": (("rotors", "torque_coefficient"), "scale"),
    "motor_tau_scale": (("motor_esc", "time_constant_up_s"), "scale"),   # applied to up and down together
    "parasite_drag_scale": (("aero", "quadratic_drag_body"), "scale"),
    "rotor_drag_coeff": (("rotor_aero", "rotor_drag_coefficient"), "set"),
    "blade_solidity": (("rotor_aero", "blade_solidity"), "set"),
    "battery_r0_scale": (("battery", "r0_ohm"), "scale"),
    "vrs_mean_loss": (("rotor_aero", "vortex_ring", "mean_thrust_loss"), "set"),
    "motor_efficiency": (("motor_esc", "efficiency"), "set"),
    # Rotor figure of merit FM = C_T^1.5 / (sqrt(2) C_Q): sets k_Q from the (possibly perturbed) k_T, so
    # thrust and torque cannot be combined into a physically impossible rotor (FM above the ideal 1/kappa).
    "figure_of_merit": (("rotors", "torque_coefficient"), "derived"),
}
RHO0 = 1.225


def _value(item):
    return item["value"] if isinstance(item, dict) and "value" in item else item


def _get(d: dict, path):
    for key in path[:-1]:
        d = d.setdefault(key, {})
    return d, path[-1]


def _apply(value, mode: str, x: float):
    if isinstance(value, dict) and "value" in value:
        return {**value, "value": _apply(value["value"], mode, x)}
    if mode == "set":
        return x
    if isinstance(value, list):
        return [v * x for v in value]
    return value * x


def perturbed_aircraft(base: dict, overrides: dict[str, float]) -> dict:
    d = copy.deepcopy(base)
    unknown = set(overrides) - set(PLANT_FACTORS)
    if unknown:
        raise ValueError(f"unknown plant factor {sorted(unknown)!r}")
    # The derived figure of merit is applied last, after any thrust-coefficient change.
    for name, x in sorted(overrides.items(), key=lambda kv: kv[0] == "figure_of_merit"):
        x = float(x)            # numpy scalars from a design matrix are not YAML-serialisable
        path, mode = PLANT_FACTORS[name]
        if mode == "derived":
            rotors = d["rotors"]
            radius = float(_value(rotors["prop_diameter_m"])) / 2.0
            ct0 = float(_value(rotors["thrust_coefficient"])) / (RHO0 * math.pi * radius ** 4)
            cq0 = ct0 ** 1.5 / (math.sqrt(2.0) * x)
            rotors["torque_coefficient"] = _apply(rotors["torque_coefficient"], "set", cq0 * RHO0 * math.pi * radius ** 5)
            continue
        parent, key = _get(d, path)
        if name == "motor_tau_scale":
            for k in ("time_constant_up_s", "time_constant_down_s"):
                parent[k] = _apply(parent[k], "scale", x)
            continue
        parent[key] = _apply(parent.get(key, x if mode == "set" else 1.0), mode, x)
    d["status"] = "PERTURBED"
    return d


@dataclass
class RunSpec:
    scenario: str                     # path to the scenario YAML
    seed: int
    fidelity: str | dict = "baseline"
    plant: dict = field(default_factory=dict)   # PLANT_FACTORS overrides
    duration_s: float | None = None
    tag: str = ""


def _segments(mission: list[dict], mode: str, end_t: float) -> list[tuple[float, float]]:
    """Time intervals during which the mission script commands `mode`."""
    out, start = [], None
    for step in sorted(mission, key=lambda s: s["at"]):
        if "mode" not in step:
            continue
        if step["mode"] == mode and start is None:
            start = step["at"]
        elif step["mode"] != mode and start is not None:
            out.append((start, step["at"]))
            start = None
    if start is not None:
        out.append((start, end_t))
    return out


def _setpoints(mission: list[dict]) -> list[tuple[float, tuple]]:
    return [(s["at"], tuple(float(v) for v in s["sp"])) for s in sorted(mission, key=lambda s: s["at"]) if "sp" in s]


def _dist_to_segment_sq(p, a, b) -> float:
    ab = [b[i] - a[i] for i in range(3)]
    ap = [p[i] - a[i] for i in range(3)]
    den = sum(x * x for x in ab)
    s = 0.0 if den == 0.0 else min(1.0, max(0.0, sum(x * y for x, y in zip(ap, ab)) / den))
    return sum((ap[i] - s * ab[i]) ** 2 for i in range(3))


def mission_metrics(scenario, summary: dict, header: list[str], rows: list[list], *, transient_s: float = 2.0) -> dict:
    """Flat, scenario-independent metrics from a run summary and its in-memory trace."""
    c = {n: i for i, n in enumerate(header)}

    def col(name, sel=None):
        out = []
        for r in rows if sel is None else sel:
            v = r[c[name]]
            if isinstance(v, (int, float)) and math.isfinite(v):
                out.append(float(v))
        return out

    t = col("t")
    home = summary["home_ned"]
    events = [e["event"] for e in summary["vehicle_events"]]
    roll, pitch = col("truth_roll"), col("truth_pitch")
    temp = col("batt_temp_c")
    volts = col("batt_v")
    m = {
        "landed_disarmed": float(summary["final_mode"] == "LAND" and summary["final_armed"] is False),
        "final_distance_from_home_m": summary["truth_horizontal_distance_from_home_final_m"],
        "est_horizontal_error_max_m": summary["est_horizontal_error_max_m"],
        "est_vertical_error_max_m": summary["est_vertical_error_max_m"],
        "energy_ah": summary["battery_consumed_ah"],
        "min_battery_v": min(volts) if volts else math.nan,
        "battery_temp_rise_c": (max(temp) - temp[0]) if temp else math.nan,
        "max_tilt_deg": math.degrees(max(max(map(abs, roll)), max(map(abs, pitch)))) if roll else math.nan,
        "max_descent_rate_mps": max(col("truth_vd")) if t else math.nan,
        "vrs_severity_max": max(col("vrs_severity")) if t else 0.0,
        "vrs_entries": float(events.count("vortex_ring_state")),
        "damage_events": float(sum(e in ("hard_landing", "prop_strike", "collision") for e in events)),
    }
    # OFFBOARD path deviation: distance of the true position (relative to home) from the straight leg
    # between the previous and the active setpoint (a point for the first setpoint), skipping the first
    # `transient_s` after each change. Measures wind drift, overshoot and hold accuracy, not transit time.
    sps = _setpoints(scenario.mission)
    errs = []
    if sps:
        for a, b in _segments(scenario.mission, "OFFBOARD", t[-1] if t else 0.0):
            for k, (t0, sp) in enumerate(sps):
                t1 = sps[k + 1][0] if k + 1 < len(sps) else b
                lo, hi = max(a, t0) + transient_s, min(b, t1)
                if k > 0 and sps[k - 1][0] >= a:
                    start = sps[k - 1][1]
                else:   # first leg of an OFFBOARD segment: from where the aircraft actually was
                    first = next((r for r in rows if r[c["t"]] >= max(a, t0)), None)
                    start = sp if first is None else [first[c[f"truth_{ax}"]] - home[i] for i, ax in enumerate("ned")]
                for r in rows:
                    if lo <= r[c["t"]] < hi:
                        pos = [r[c[f"truth_{ax}"]] - home[i] for i, ax in enumerate("ned")]
                        errs.append(_dist_to_segment_sq(pos, start, sp))
    m["offboard_path_deviation_rms_m"] = math.sqrt(sum(errs) / len(errs)) if errs else math.nan
    # Manual (STABILIZE) segments: body-rate roughness and peak sink.
    manual = [r for a, b in _segments(scenario.mission, "STABILIZE", t[-1] if t else 0.0)
              for r in rows if a <= r[c["t"]] < b + 2.0]
    if manual:
        p, q = col("truth_p", manual), col("truth_q", manual)
        m["manual_body_rate_rms_radps"] = math.sqrt(sum(x * x for x in p + q) / (len(p) + len(q)))
        m["manual_peak_sink_mps"] = max(col("truth_vd", manual))
    else:
        m["manual_body_rate_rms_radps"] = m["manual_peak_sink_mps"] = math.nan
    return {k: (float(v) if v is not None else math.nan) for k, v in m.items()}


def run_one(spec: RunSpec) -> dict:
    """Execute one run (in the calling process) and return its metrics plus identification fields."""
    from saarthi.simcore.recorder import COLUMNS, Recorder
    from saarthi.simcore.scenario import Scenario, run
    from saarthi.simcore.vehicle import DEFAULT_AIRCRAFT, AircraftParams
    sc = Scenario.load(spec.scenario)
    sc.seed = spec.seed
    sc.fidelity = spec.fidelity
    if spec.duration_s is not None:
        sc.duration_s = spec.duration_s
    overrides = {}
    tmp = None
    if spec.plant:
        base = yaml.safe_load(Path(DEFAULT_AIRCRAFT).read_text(encoding="utf-8"))
        fd, tmp = tempfile.mkstemp(prefix="saarthi_aircraft_", suffix=".yaml")
        os.close(fd)
        Path(tmp).write_text(yaml.safe_dump(perturbed_aircraft(base, spec.plant), sort_keys=False), encoding="utf-8")
        overrides = {"aircraft": Path(tmp), "firmware_params": AircraftParams.load().firmware_parameters()}
    recorder = Recorder(sc.record_rate_hz, spill_rows=10 ** 9)
    wall = time.perf_counter()
    try:
        summary = run(sc, None, recorder=recorder, sim_overrides=overrides)
    finally:
        if tmp:
            Path(tmp).unlink(missing_ok=True)
    metrics = mission_metrics(sc, summary, COLUMNS, recorder.rows)
    return {"scenario": sc.name, "seed": spec.seed, "fidelity": summary["fidelity"]["profile"], "tag": spec.tag,
            "plant": dict(spec.plant), "wall_s": round(time.perf_counter() - wall, 2), **metrics}


def run_many(specs: list[RunSpec], *, workers: int | None = None, progress=None) -> list[dict]:
    """Run specs in a process pool; results are returned in spec order."""
    import concurrent.futures as cf
    workers = workers or max(1, min(len(specs), (os.cpu_count() or 2) - 2))
    if workers == 1:
        out = []
        for i, s in enumerate(specs):
            out.append(run_one(s))
            if progress:
                progress(i + 1, len(specs))
        return out
    results: list[dict | None] = [None] * len(specs)
    with cf.ProcessPoolExecutor(max_workers=workers) as pool:
        futures = {pool.submit(run_one, s): i for i, s in enumerate(specs)}
        for done, fut in enumerate(cf.as_completed(futures), 1):
            results[futures[fut]] = fut.result()
            if progress:
                progress(done, len(specs))
    return results  # type: ignore[return-value]
