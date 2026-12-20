import pytest

from conftest import build
from test_lap import stadium_points
from vdcalc.circuit import build_track
from vdcalc.compare import key_figures
from vdcalc.lap import solve_lap


@pytest.fixture(scope="module")
def track():
    return build_track(*stadium_points(500.0, 60.0), ds=3.0)


def test_key_figures_without_and_with_a_lap(car, env, track):
    f = key_figures(car, env)
    assert f["time_0_100_kmh"] > 0 and f["distance_100_0_kmh"] > 0 and f["top_speed_kmh"] > 150 and "lap_time_s" not in f
    lap = solve_lap(car, env, track)
    g = key_figures(car, env, lap)
    assert g["lap_time_s"] == lap.lap_time and g["lap_speed_min_kmh"] < g["lap_speed_avg_kmh"] < g["lap_speed_max_kmh"]
    assert 0.5 < g["lap_max_lateral_g"] < 1.2 and 0.5 < g["lap_max_braking_g"] < 1.3


def test_key_figures_mark_what_cannot_be_computed(car, env):
    weak = build({"powertrain.torque_curve": {"rpm": list(car.powertrain.torque_curve.rpm),
                                              "torque_nm": [0.3 * t for t in car.powertrain.torque_curve.torque_nm]}})
    f = key_figures(weak, env)
    assert f["time_0_200_kmh"] is None and f["time_0_100_kmh"] is not None

