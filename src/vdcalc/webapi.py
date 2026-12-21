"""Bridge between the web page and the core.

Every function takes JSON text (or plain text for files) and returns JSON text, so that the page only has to move
strings between JavaScript and Python. Nothing here does physics: it validates, calls the core and packs the results.

Shape of the data exchanged
  vehicle   the dictionary of the vehicle file (the form edits it)
  env       {"gravity": ..., "air_density": ...}
  circuit   {"x": [...], "y": [...], "z": [...] or null, "bank_deg": [...] or null, "reverse": bool, "start": int,
             "smooth_m": curvature smoothing in metres, or null (or absent) for the default}
Every answer has "ok" and "issues" ([{"level": "error" | "warning", "key": ..., "message": ...}]).
"""
import json

import numpy as np

from . import compare, results
from .circuit import (CircuitDataError, build_track, check_circuit, parse_circuit_text, smoothing_choices,
                      smoothing_points, table_step)
from .environment import EnvironmentDataError, environment_from_dict, validate_environment_dict
from .lap import solve_lap
from .registry import GROUP_LABELS, REGISTRY, Issue, validate_torque_curve, validate_vehicle_dict
from .vehicle import VehicleDataError, parse_torque_curve_text, parse_vehicle_text, vehicle_from_dict
from . import whatif as whatif_module

LAP_DS = 2.0                  # [m] point spacing of the lap, the 'what if' study and the circuit preview (all agree)


def _dump(obj) -> str:
    return json.dumps(results.to_jsonable(obj), allow_nan=False)


def _issue_list(issues) -> list:
    return [{"level": i.level, "key": i.key, "message": i.message} for i in issues]


def _failure(message, key="") -> dict:
    return {"ok": False, "issues": [{"level": "error", "key": key, "message": str(message)}]}


def _issues_of(exc) -> list:
    issues = getattr(exc, "issues", None)
    return _issue_list(issues) if issues else [{"level": "error", "key": "", "message": str(exc)}]


# ---------------------------------------------------------------------------------------------
# description of the data, files
# ---------------------------------------------------------------------------------------------


def registry() -> str:
    """Everything the page needs to draw the input forms: groups, parameters, units, limits and help texts."""
    groups = []
    for group, label in GROUP_LABELS.items():
        params = []
        for p in REGISTRY:
            if p.key.split(".")[0] != group:
                continue
            params.append({"key": p.key, "label": p.label, "unit": p.unit, "kind": p.kind, "help": p.help,
                           "default": p.default, "min": p.min, "max": p.max, "typical": p.typical,
                           "choices": list(p.choices), "optional": p.optional, "notes": dict(p.notes),
                           "visible_if": None if p.visible_if is None else [p.visible_if[0], list(p.visible_if[1])]})
        groups.append({"group": group, "label": label, "params": params})
    return _dump({"groups": groups})


def parse_vehicle(text: str) -> str:
    try:
        data = parse_vehicle_text(text)
    except VehicleDataError as e:
        return _dump({"ok": False, "issues": _issues_of(e)})
    return _dump({"ok": True, "data": data, "issues": []})


def parse_torque_curve(text: str) -> str:
    try:
        curve = parse_torque_curve_text(text)
    except VehicleDataError as e:
        return _dump({"ok": False, "issues": _issues_of(e)})
    issues = validate_torque_curve(curve)
    return _dump({"ok": not any(i.level == "error" for i in issues), "curve": curve, "issues": _issue_list(issues)})


def parse_circuit(text: str) -> str:
    try:
        circuit = parse_circuit_text(text)
    except CircuitDataError as e:
        return _dump({"ok": False, "issues": _issues_of(e)})
    issues = check_circuit(circuit["x"], circuit["y"], circuit["z"], circuit["bank_deg"])
    return _dump({"ok": not any(i.level == "error" for i in issues), "circuit": circuit, "issues": _issue_list(issues)})


# ---------------------------------------------------------------------------------------------
# validation and preview
# ---------------------------------------------------------------------------------------------


def validate(vehicle_json: str, env_json: str) -> str:
    """Errors and warnings of the vehicle and the environment, for the form."""
    issues = validate_vehicle_dict(json.loads(vehicle_json)) + validate_environment_dict(json.loads(env_json))
    return _dump({"ok": not any(i.level == "error" for i in issues), "issues": _issue_list(issues)})


def _smoothing(circuit: dict):
    """The smoothing chosen by the user [m], or None for the default."""
    value = circuit.get("smooth_m")
    if value is None:
        return None
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not 0.0 <= value <= 100.0:
        raise CircuitDataError([Issue("error", "smooth_m", "The curvature smoothing must be between 0 and 100 m.")])
    return float(value)


def _track(circuit: dict, ds=LAP_DS):
    return build_track(circuit["x"], circuit["y"], circuit.get("z"), circuit.get("bank_deg"), ds=ds,
                       reverse=bool(circuit.get("reverse", False)), start=int(circuit.get("start", 0)),
                       smooth_m=_smoothing(circuit))


def _rounded(values, decimals: int) -> list:
    """Fewer digits for the page: the preview has a value every 2 m, and only draws them."""
    return np.round(np.asarray(values, dtype=float), decimals).tolist()


def circuit_preview(circuit_json: str) -> str:
    """The circuit as it will be driven (direction and finish line applied), at the lap spacing: the line, and along
    the distance its curvature (smoothed as for the lap, and straight from the points), height, slope and bank; a few
    figures; and the curvature smoothing: the windows offered, the default and the one used."""
    circuit = json.loads(circuit_json)
    try:
        track = _track(circuit)
        raw = build_track(circuit["x"], circuit["y"], ds=LAP_DS, reverse=bool(circuit.get("reverse", False)),
                          start=int(circuit.get("start", 0)), smooth_m=0.0)
    except (CircuitDataError, ValueError) as e:
        return _dump({"ok": False, "issues": _issues_of(e)})
    issues = check_circuit(circuit["x"], circuit["y"], circuit.get("z"), circuit.get("bank_deg"))
    step, chosen = table_step(track.length, LAP_DS), _smoothing(circuit)
    smoothing = smoothing_choices(circuit["x"], circuit["y"], track.length, LAP_DS)
    smoothing["used_m"] = smoothing["default_m"] if chosen is None else smoothing_points(chosen, step) * step
    x, y = np.asarray(circuit["x"], dtype=float), np.asarray(circuit["y"], dtype=float)
    gaps = np.hypot(np.diff(np.append(x, x[0])), np.diff(np.append(y, y[0])))
    slope_pct = 100.0 * np.tan(track.slope)
    rise = np.diff(np.append(track.z, track.z[0]))
    k_max = float(np.abs(track.curvature).max())
    figures = {"points": len(x), "spacing_m": float(np.median(gaps)),
               "height_min_m": float(track.z.min()), "height_max_m": float(track.z.max()),
               "climb_m": float(rise[rise > 0].sum()),
               "slope_max_pct": float(slope_pct.max()), "slope_min_pct": float(slope_pct.min()),
               "bank_max_deg": float(np.degrees(np.abs(track.bank)).max()),
               "radius_min_m": 1.0 / k_max if k_max > 0 else None}           # with the smoothing used
    return _dump({"ok": True, "issues": _issue_list(issues), "length_m": track.length,
                  "position_m": _rounded(track.s, 2), "x_m": _rounded(track.x, 2), "y_m": _rounded(track.y, 2),
                  "z_m": _rounded(track.z, 3), "slope_pct": _rounded(slope_pct, 2),
                  "bank_deg": _rounded(np.degrees(track.bank), 2),
                  "curvature": _rounded(track.curvature, 6), "curvature_points": _rounded(raw.curvature, 6),
                  "has_height": circuit.get("z") is not None, "has_bank": circuit.get("bank_deg") is not None,
                  "figures": figures, "smoothing": smoothing})


# ---------------------------------------------------------------------------------------------
# calculation
# ---------------------------------------------------------------------------------------------


def calculate_all(vehicle_json: str, env_json: str, circuit_json: str) -> str:
    """All the results of the three pages. A section that cannot be computed carries its own error."""
    vehicle_data, env_data, circuit = json.loads(vehicle_json), json.loads(env_json), json.loads(circuit_json)
    issues = validate_vehicle_dict(vehicle_data) + validate_environment_dict(env_data)
    out = {"ok": False, "issues": _issue_list(issues)}
    if any(i.level == "error" for i in issues):
        return _dump(out)
    try:
        vehicle, env = vehicle_from_dict(vehicle_data), environment_from_dict(env_data)
    except (VehicleDataError, EnvironmentDataError) as e:
        out["issues"] = _issues_of(e)
        return _dump(out)

    out["ok"] = True
    out["vehicle"], out["performance"], out["circuit"], out["circuit_error"], out["key_figures"] = None, None, None, None, None
    try:
        out["vehicle"] = results.vehicle_page(vehicle, env)
        out["performance"] = results.performance_page(vehicle, env)
    except Exception as e:                                           # the car cannot be analysed: report it, do not crash
        out["ok"] = False
        out["issues"] += _failure(f"The vehicle results could not be computed: {e}")["issues"]
        return _dump(out)
    lap = None
    try:
        track = _track(circuit)
        lap = solve_lap(vehicle, env, track)
        out["circuit"] = results.circuit_page(vehicle, env, track, lap)
    except (CircuitDataError, ValueError) as e:
        out["circuit_error"] = _issues_of(e)
    except Exception as e:
        out["circuit_error"] = _failure(f"The lap could not be computed: {e}")["issues"]
    out["key_figures"] = compare.key_figures(vehicle, env, lap)
    return _dump(out)


def whatif(vehicle_json: str, env_json: str, circuit_json: str, relative=None, progress=None, study_ds=LAP_DS) -> str:
    """The 'what if' study on the circuit. `progress(done, total)` is called after each lap. study_ds: point spacing
    (by default the one of the lap, so the baseline of the study is the lap time shown)."""
    vehicle_data, env_data, circuit = json.loads(vehicle_json), json.loads(env_json), json.loads(circuit_json)
    try:
        vehicle, env = vehicle_from_dict(vehicle_data), environment_from_dict(env_data)
        track = _track(circuit, study_ds)
    except (VehicleDataError, EnvironmentDataError, CircuitDataError, ValueError) as e:
        return _dump({"ok": False, "issues": _issues_of(e)})
    study = whatif_module.run_study(vehicle, env, track, relative=relative, progress=progress)
    return _dump({"ok": True, "issues": [], **study})
