"""Checks of the equations and of the stored values. Run with: python -m pytest"""
from pathlib import Path

import numpy as np
import pytest
from scipy.special import lambertw

from hsbolt import calibrated as cal
from hsbolt import calibration as cb
from hsbolt import fracture as fr
from hsbolt import material as mt
from hsbolt.imperfection import imperfect_radius, imperfection_triaxiality
from hsbolt.testdata import process_coupon, read_curve, read_test

GRADES = ["10.9", "S355", "S460"]
SIZES = ["M16", "M20", "M24", "M27", "M30"]
DATA = Path(__file__).resolve().parent.parent / "data"


# --- material -----------------------------------------------------------------------------
def test_curve_passes_through_both_points():
    y = mt.saturating_curve([0.1, 0.5], 0.1, 0.5, 10.0, 20.0, b=7.0, n=0.8)
    assert np.allclose(y, [10.0, 20.0])


def test_slope_is_the_derivative_of_the_curve():
    args = (0.1, 0.5, 10.0, 20.0, 7.0, 0.8)
    x, h = 0.3, 1e-7
    numeric = (mt.saturating_curve(x + h, *args) - mt.saturating_curve(x - h, *args)) / (2 * h)
    assert np.isclose(mt.curve_slope(x, *args), numeric, rtol=1e-5)


@pytest.mark.parametrize("grade", GRADES)
def test_stress_strain_curve_is_continuous(grade):
    mat = cal.material(grade, 1.0)
    for e in (mt.yield_strain(mat), mat["eps_yp"], mat["eps_u"]):
        below, above = mt.equivalent_stress(np.array([e - 1e-9, e + 1e-9]), mat)
        assert abs(above - below) < 1e-2


@pytest.mark.parametrize("grade", GRADES)
def test_slope_after_necking_follows_considere(grade):
    mat, h = cal.material(grade, 1.0), 1e-8
    s = mt.equivalent_stress(np.array([mat["eps_u"] + 1e-12, mat["eps_u"] + h]), mat)
    assert np.isclose((s[1] - s[0]) / h, mat["su"], rtol=1e-3)


def test_b2_gives_the_considere_slope():
    su, sy, eps_u, eps_yp, n2 = 555.5, 378.3, 0.149, 0.0213, 0.75
    b2 = mt.considere_b2(su, sy, eps_u, eps_yp, n2)
    assert np.isclose(mt.curve_slope(eps_u, eps_yp, eps_u, sy, su, b2, n2), su)
    assert np.isclose(b2, cal.MATERIALS["S355"]["b2"], rtol=0.01)


@pytest.mark.parametrize("grade", GRADES)
def test_b3_equals_the_closed_form(grade):
    m = cal.material(grade, 1.0)
    kappa = m["su"] * (m["eps_c"] - m["eps_u"]) / (m["sc"] - m["su"])
    closed = (kappa + lambertw(-kappa * np.exp(-kappa), 0).real) / (m["eps_c"] - m["eps_u"])
    assert np.isclose(mt.considere_b(m["su"], m["eps_u"], m["sc"], m["eps_c"]), closed)


def test_stored_b3_belongs_to_the_stored_control_stress():
    m = cal.MATERIALS["10.9"]
    for _, sc, b3, _ in cal.CALIBRATION_BM:
        assert np.isclose(mt.considere_b(m["su"], m["eps_u"], sc, m["eps_c"]), b3, rtol=2e-3)


def test_control_point_can_move_along_the_curve():
    m = cal.MATERIALS["10.9"]
    eps_c, sc = 0.89953, 1217.58
    old = dict(m, sc=sc, eps_c=eps_c)
    new = dict(m, sc=mt.equivalent_control_stress(m["su"], m["eps_u"], sc, eps_c, m["eps_c"]))
    strain = np.linspace(m["eps_u"], 2.0, 500)
    assert np.allclose(mt.equivalent_stress(strain, old), mt.equivalent_stress(strain, new))


@pytest.mark.parametrize("grade", GRADES)
def test_plastic_table(grade):
    mat = cal.material(grade, 1.0)
    table = np.array(mt.plastic_table(mat))
    assert table[0, 1] == 0.0
    assert np.isclose(table[0, 0], mat["sy_max"])
    assert np.all(np.diff(table[:, 1]) > 0.0)


# --- threads ------------------------------------------------------------------------------
@pytest.mark.parametrize("size", SIZES)
def test_thread_law(size):
    t = cal.thread_link(size, "HV")
    mt.check_thread(t)
    d = np.array([t["Fy"] / t["K"], t["Delta_u"], t["Delta_f"]])
    assert np.allclose(mt.thread_force(d, t), [t["Fy"], t["Fu"], t["Ff"]])
    assert mt.thread_force(1.011 * t["Delta_f"], t, include_damage=True) == 0.0


def test_thread_calibration_recovers_the_curve():
    t = cal.thread_link("M24", "HV")
    d = np.linspace(0.0, t["Delta_f"], 400)
    F = mt.thread_force(d, t)
    fit, _ = cb.calibrate_thread(d, F)
    assert np.max(np.abs(mt.thread_force(d[:-1], fit) - F[:-1])) < 0.02 * t["Fu"]


# --- fracture -----------------------------------------------------------------------------
@pytest.mark.parametrize("k", [fr.K_ROUND, fr.K_FLAT])
def test_approximate_reference_strain_equals_numerical_integration(k):
    su, E, eps_u, eps_f = 1158.91, 191434.34, 0.04204, 0.9
    strain = np.linspace(eps_u, eps_f, 200001)
    peeq = np.concatenate(([0.0], strain - su / E))
    triax = np.concatenate(([1 / 3], fr.triaxiality_after_necking(strain, eps_u, k)))
    numeric = fr.reference_strain_from_history(peeq, triax)
    assert np.isclose(fr.reference_strain_approx(su, E, eps_u, eps_f, k), numeric, rtol=1e-6)


def test_rounded_coefficients_of_eq_18():
    a = 1 + 1.5 * np.sqrt(2)
    assert np.isclose(np.sqrt(np.e), 1.65, atol=5e-3)
    assert np.isclose(2 * np.sqrt(np.e) / a, 1.06, atol=5e-3)
    assert np.isclose(a, 3.12, atol=5e-3)


def test_damage_is_one_at_the_reference_strain():
    peeq, triax = np.linspace(0, 1, 50), np.linspace(0.33, 0.9, 50)
    eps_ref = fr.reference_strain_from_history(peeq, triax)
    assert np.isclose(fr.damage_index(peeq, triax, eps_ref)[-1], 1.0)


# --- imperfection -------------------------------------------------------------------------
def test_imperfect_radius():
    d_g, delta, L = 8.0, 1e-3, 8.0
    assert np.isclose(imperfect_radius(0.0, d_g, delta, L), d_g / 2)
    assert np.isclose(imperfect_radius(L / 2, d_g, delta, L), (d_g + delta) / 2)
    assert np.isclose(imperfect_radius(10.0, d_g, delta, L), (d_g + delta) / 2)
    assert imperfection_triaxiality(d_g, delta, L) - 1 / 3 < 1e-3


# --- calibrated values --------------------------------------------------------------------
def test_mesh_laws_fit_the_calibrated_values():
    l_c, sc, _, eps_ref = cal.CALIBRATION_BM.T
    assert np.max(np.abs(cal.control_stress(l_c) - sc)) < 1.5
    assert np.max(np.abs(cal.reference_strain(l_c) / eps_ref - 1.0)) < 0.025


def test_lever_arms():
    arms = cal.lever_arms("M20", "HV")
    assert np.isclose(arms["Mode 2"], 1.2 * 22.0)
    assert np.isclose(cal.lever_arms("M30", "HV")["Mode 2"], 1.2 * 33.0)
    assert arms["Severe"] < arms["Mode 1"] < arms["Mode 2"]


# --- calibration --------------------------------------------------------------------------
def test_coupon_BM_gives_the_values_of_table_3():
    coupon = process_coupon(*read_curve(DATA / "coupon_BM.csv"), elastic_range=(200.0, 300.0))
    m = cal.MATERIALS["10.9"]
    for key in ("E", "sy_max", "su", "eps_u"):
        assert np.isclose(coupon[key], m[key], rtol=1e-3)
    assert coupon["s_L"] is None          # no yield plateau


def test_pre_necking_calibration_with_a_plateau():
    m = cal.MATERIALS["S355"]
    strain = np.linspace(0.0, m["eps_u"], 1500)
    coupon = dict(m, s_L=m["sy_min"], strain_true=strain, stress_true=mt.equivalent_stress(strain, m))
    fit, _ = cb.calibrate_pre_necking(coupon, yield_plateau=True)
    assert np.isclose(fit["eps_yp"], m["eps_yp"], atol=1e-3)
    assert np.isclose(fit["n2"], m["n2"], atol=0.02)


def test_post_necking_search_finds_the_minimum():
    # a stand-in for the coupon model: the stress grows with the control stress
    x = np.linspace(0.0, 0.13, 300)
    y = np.where(x < 0.04, 1000.0 + 2000.0 * x, 1080.0 - 2000.0 * (x - 0.04))
    target = 1190.3
    start = dict(cal.MATERIALS["10.9"], sc=1196.9)
    mat, history = cb.calibrate_post_necking(
        start, x, y, lambda m: (x, y * (1.0 + (m["sc"] - target) / 400.0)), verbose=False)
    assert abs(mat["sc"] - target) < 0.5 and len(history) <= 12


# --- test data ----------------------------------------------------------------------------
# The link Fu equals the test peak, except M16, whose link was calibrated on the Zonal model.
@pytest.mark.parametrize("size, test, peak", [("M16", "50", 156.5e3), ("M20", "122", None), ("M24", "1", None),
                                              ("M27", "B1", None), ("M30", "0.3_1t", None)])
def test_peak_of_the_bolt_tests_is_the_thread_strength(size, test, peak):
    disp, force = read_test("%s HV" % size, test)
    assert disp[0] == 0.0
    assert np.isclose(force.max(), peak or cal.THREADS[size]["Fu"], rtol=1e-3)


def test_workbook_and_csv_hold_the_same_coupon():
    disp, force = read_test("10.9-BM", "10.9-BM-1")
    _, stress = read_curve(DATA / "coupon_BM.csv")
    assert np.isclose(force.max() / (np.pi * 8.0**2 / 4), stress.max(), rtol=1e-4)


def test_unknown_test_name():
    with pytest.raises(ValueError):
        read_test("M16 HV", "99")
