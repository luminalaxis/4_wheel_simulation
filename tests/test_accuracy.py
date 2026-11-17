"""Model accuracy: wing ground stall below the peak height, wing angle following the body pitch, the lowest
point of the car (floor or wing), the stall-margin constraint and the auto-aero screening / fine polish."""

import math
from pathlib import Path

import numpy as np
import pytest

from aerolap.aero.devices import Geometry, Wing, device_from_config
from aerolap.aero.elements import GROUND_PEAK_HC, Element, ElementSection
from aerolap.analysis.auto_aero import Screened, auto_aero, select_screened
from aerolap.analysis.design_space import DesignVar
from aerolap.analysis.objectives import Objective
from aerolap.config import load_vehicle_config, with_overrides
from aerolap.solvers.ggv import SolverOptions
from aerolap.solvers.qss import QSSSolver
from aerolap.track import Track
from aerolap.vehicle import VehicleModel

ROOT = Path(__file__).resolve().parents[1]
CAR = ROOT / "data" / "vehicles" / "fsk2026.yaml"
TRACK = ROOT / "data" / "tracks" / "fsk2026_endurance_smoothed.csv"
GEO = Geometry(35.0, 45.0, 1550.0)
ELEMENTS = {"main": {"chord_mm": 200, "airfoil": "4412"},
            "flap1": {"chord_mm": 80, "deflection_deg": 15, "gap_mm": 6, "overlap_mm": 4, "airfoil": "4412"}}


def _front(height=40.0, x=-650.0):
    return device_from_config("front", {"type": "wing", "span_m": 1.2, "aoa_deg": 2.0, "x_mm": x,
                                        "height_mm": height, "elements": ELEMENTS})


def _cla(dev, rh_f=35.0, rh_r=45.0, roll=0.0):
    return float(np.asarray(dev.coefficients(GEO, rh_f, rh_r, roll, 0.0)[0]))


# ---------------------------------------------------------------- ground effect
def test_element_ground_effect_peaks_at_tenth_of_the_chord_then_stalls():
    sec = ElementSection((Element("main", 200.0), Element("flap1", 80.0, 15.0, 6.0, 4.0)))
    hc = np.geomspace(0.01, 2.0, 400)
    cl = np.asarray(sec.coefficients(np.full(hc.shape, 2.0), hc * 200.0)[0])
    k = int(np.argmax(cl))
    assert hc[k] == pytest.approx(GROUND_PEAK_HC, rel=0.05)  # the maximum downforce height
    assert np.all(np.diff(cl[k:]) < 0)  # above it: less ground effect the higher the wing
    assert np.all(np.diff(cl[:k + 1]) >= -1e-12)  # below it: force reduction towards the ground ...
    assert cl[0] < 0.3 * cl[k]  # ... down to the floor value when touching
    peak = cl[k]
    at = float(np.interp(0.7 * GROUND_PEAK_HC, hc, cl))
    assert 0.80 < at / peak < 0.92  # ~13 % lower at 0.7 x the peak height (Zerihan & Zhang)
    assert float(np.interp(0.02, hc, cl)) < 0.5 * peak  # nearly touching: most of the downforce is gone


def test_front_wing_reads_the_ground_stall_far_below_its_static_height():
    w = _front(height=40.0)
    static = _cla(w)
    # peak at 0.1 x 200 mm = 20 mm; heavy braking puts the wing centre at ~2 mm: deep in ground stall
    assert _cla(w, rh_f=35 - 28, rh_r=45 - 5) < 0.6 * static
    assert _cla(w, rh_f=35 - 14, rh_r=45) > static  # ~20 mm: the maximum
    # the 3-D table resolves the curve near the ground (geometric grid): smooth, no 20 mm steps
    cla = np.array([_cla(w, rh_f=35 - d, rh_r=45) for d in np.arange(0.0, 20.0, 0.5)])
    assert np.all(np.abs(np.diff(cla)) < 0.08 * static)


# ---------------------------------------------------------------- pitch -> wing angle
@pytest.mark.parametrize("dev", [
    Wing("rear", 1.0, 0.3, 2, 8.0, 1800.0, 950.0, 1.8),  # simple wing
    device_from_config("rear", {"type": "wing", "span_m": 1.0, "aoa_deg": 6.0, "x_mm": 1800, "height_mm": 950,
                                "elements": ELEMENTS}),  # element wing, free stream
])
def test_wing_angle_follows_the_body_pitch(dev):
    assert not dev.ground_effect
    static = _cla(dev)
    nose_down = _cla(dev, rh_f=35 - 10, rh_r=45 + 10)  # braking: front down, rear up -> larger wing angle
    nose_up = _cla(dev, rh_f=35 + 10, rh_r=45 - 10)
    assert nose_up < static < nose_down
    assert _cla(dev, rh_f=25, rh_r=35) == pytest.approx(static, rel=1e-6)  # pure heave: same angle
    assert GEO.pitch_change_deg(25, 55) == pytest.approx(math.degrees(math.atan(20 / 1550)))


# ---------------------------------------------------------------- lowest point of the car
def test_lowest_point_is_the_front_wing_under_braking():
    cfg = load_vehicle_config(CAR)
    car = VehicleModel(cfg)
    st = car.solve_state(np.array([25.0]), np.array([-15.0]), np.array([0.0]))
    floor = float(np.minimum(st.rh_f, st.rh_r)[0])
    wing = float(st.wing_clearance[0])
    assert float(st.clearance[0]) == pytest.approx(min(floor, wing))
    front = next(c.dev for c in car.aero.components if c.name == "front")
    assert wing == pytest.approx(float(front.lowest_point_mm(car.aero.geometry, st.rh_f * 1e3, st.rh_r * 1e3,
                                                              np.degrees(st.roll))[0]) / 1000.0, rel=1e-6)
    assert wing < front.height / 1000.0  # the wing ahead of the axle drops under braking
    lap = QSSSolver(SolverOptions.coarse()).solve(car, Track.from_file(TRACK))
    sm = lap.summary()
    assert sm["min_wing_clearance_mm"] >= sm["min_clearance_mm"] - 1e-9
    assert "wing_clearance_mm" in lap.channels


def test_stall_margin_constraint():
    cfg = load_vehicle_config(CAR)
    obj = Objective({"type": "ay_max", "speeds_kmh": [60]}, ".", {"max_stall_ratio": 1.0},
                    SolverOptions.coarse())
    ok = obj(cfg)
    assert 0.0 < ok.metrics["max_stall_ratio"] < 1.0 and ok.violations["stall"] < 0
    stalled = obj(with_overrides(cfg, {"aero.components.rear.elements.flap2.deflection_deg": 70.0}))
    assert stalled.metrics["max_stall_ratio"] > 1.0 and not stalled.feasible


# ---------------------------------------------------------------- auto-aero
def _var(name):
    return DesignVar(name, 0.0, 1.0, 0.5, "deg", "angle")


def test_screening_keeps_variables_that_only_move_the_objective():
    # start car violates a constraint: one variable moves the penalty a lot, the others only the lap time
    scr = [Screened(_var("a"), 0.1, delta=4.0, delta_obj=0.01),
           Screened(_var("b"), 0.1, delta=-0.02, delta_obj=-0.02),
           Screened(_var("c"), 0.1, delta=0.01, delta_obj=0.01),
           Screened(_var("d"), 0.1, delta=0.0001, delta_obj=0.0001)]
    used = [s.var.name for s in select_screened(scr, 10, 0.02)]
    assert used[0] == "a" and set(used) == {"a", "b", "c"}  # d is negligible on both
    assert [s.var.name for s in select_screened(scr, 2, 0.02)] == ["a", "b"]


def test_auto_aero_polishes_with_the_fine_envelope():
    cfg = load_vehicle_config(CAR)
    fixed = ["rear", "side", "sidepod", "@position", "@chord", "@slot", "*.span_m", "@option"]
    res = auto_aero(cfg, {"type": "lap_time", "track": str(TRACK)}, ".", {"understeer_index": [1.0, 1.3]},
                    fixed, options=False, max_evals=30, polish_evals=6)
    stages = {h[1] for h in res.history}
    assert "polish" in stages and res.evals <= 30 + 6 + 5
    assert res.best_eval.value <= res.initial_eval.value + 1e-9
    assert all(math.isfinite(s.delta_obj) for s in res.screen)
