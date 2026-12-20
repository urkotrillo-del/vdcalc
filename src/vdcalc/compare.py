"""The key figures of a car (and of its lap): the flat list of numbers the page compares against a fixed reference.

The page keeps a copy of these figures (and of the lap) when the user fixes the reference, and shows every figure
with its difference; the differences and the time delta along the circuit are worked out in the page itself.
"""
import numpy as np

from .lap import LapResult
from .straightline import performance_summary


def key_figures(vehicle, env, lap: LapResult = None) -> dict:
    """The scalar results of the car (and of the lap) as a flat dictionary. Missing results are None."""
    s = performance_summary(vehicle, env)
    f = {"top_speed_kmh": s["top_speed_ms"] * 3.6, "peak_power_kw": s["peak_power_kw"], "peak_torque_nm": s["peak_torque_nm"]}
    f["run_top_speed_kmh"] = s["run_top_speed_ms"] * 3.6
    for key in ("0_60_mph", "0_100_kmh", "0_200_kmh", "0_top", "0_100_0", "0_200_0", "0_top_0"):
        f["time_" + key] = None if s[key] is None else s[key]["time_s"]
    for key in ("100_0_kmh", "200_0_kmh", "top_0", "0_100_0", "0_200_0", "0_top_0"):
        f["distance_" + key] = None if s[key] is None else s[key]["distance_m"]
    if lap is not None:
        f["lap_time_s"] = lap.lap_time
        f["lap_speed_min_kmh"] = float(lap.speed.min() * 3.6)
        f["lap_speed_max_kmh"] = float(lap.speed.max() * 3.6)
        f["lap_speed_avg_kmh"] = float(lap.track.length / lap.lap_time * 3.6)
        f["lap_max_lateral_g"] = float(np.abs(lap.lat_accel).max() / 9.81)
        f["lap_max_braking_g"] = float(-lap.long_accel.min() / 9.81)
    return f

