"""
Calibration procedures (Section 5.1).

    calibrate_pre_necking()      stress-strain law up to necking, from the test alone
    calibrate_post_necking()     control stress after necking, with the coupon model
    isolate_thread_response()    thread deformation from a bolt test
    calibrate_thread()           force-deformation law of the threads (HV bolts)
    thread_stiffness()           stiffness of the threads (HR bolts)
"""
from concurrent.futures import ThreadPoolExecutor

import numpy as np
from scipy.stats import linregress
from pymoo.algorithms.soo.nonconvex.de import DE
from pymoo.core.problem import Problem
from pymoo.optimize import minimize as pymoo_minimize

from .material import (B_MIN, equivalent_stress, considere_b, considere_b2, control_stress_bounds,
                       initial_slope, thread_force)

# Control strain of the post-necking branch as a multiple of eps_u. If it is too close to
# eps_u the control stress hardly distinguishes one curve from another; three works well for
# both structural and high-strength steel.
CONTROL_STRAIN_RATIO = 3.0


# ----------------------------------------------------------------------------
# Tools
# ----------------------------------------------------------------------------
def curve_error(x, y_test, y_sim):
    """Eq. 21: relative error, the integral of the squared difference of two curves divided by the
    integral of the squared test curve (dimensionless). The denominator is a constant of the test, so
    the calibrated parameters are the same as with any other normalisation."""
    x = np.asarray(x, dtype=float)
    dx = np.diff(x, prepend=x[0])
    y_test = np.asarray(y_test, dtype=float)
    return float(np.sum(dx * (np.asarray(y_sim) - y_test)**2) / np.sum(dx * y_test**2))


def differential_evolution(objective, bounds, pop_size=40, n_gen=100, F=0.8, CR=0.9, seed=1, verbose=False):
    """
    Differential evolution with the settings of the paper.

    bounds is a list of (low, high); a variable with low = high is kept fixed.
    Returns the best variables and the best objective.
    """
    bounds = np.asarray(bounds, dtype=float)
    free = bounds[:, 0] < bounds[:, 1]

    def full_x(x_free):
        x = bounds[:, 0].copy()
        x[free] = x_free
        return x

    class _Problem(Problem):
        def __init__(self):
            super().__init__(n_var=int(free.sum()), n_obj=1,
                             xl=bounds[free, 0], xu=bounds[free, 1])

        def _evaluate(self, X, out, *args, **kwargs):
            out["F"] = np.array([[objective(full_x(x))] for x in X])

    algorithm = DE(pop_size=pop_size, variant="DE/rand/1/bin", F=F, CR=CR)
    result = pymoo_minimize(_Problem(), algorithm, ("n_gen", n_gen), seed=seed, verbose=verbose)
    return full_x(result.X), float(result.F[0])


# ----------------------------------------------------------------------------
# Material, first phase: up to necking
# ----------------------------------------------------------------------------
def calibrate_pre_necking(coupon, yield_plateau=False, bounds=None, **de_options):
    """
    Fit Eq. 8 to the true stress-strain curve of a coupon up to necking.

    coupon        : output of testdata.process_coupon()
    yield_plateau : False for steels without a plateau, such as bolt steel. Only n2 is
                    fitted then.
                    True for mild steel. The stress of the plateau is the median of the
                    test; its end eps_yp, b1 and n2 are fitted.
    bounds        : dictionary to change the limits of 'eps_yp', 'b1' or 'n2'

    b2 is never fitted. It follows from Eq. 9, so that the curve has the right slope at
    necking and joins the post-necking branch smoothly.

    Returns the material dictionary and the error of Eq. 21.
    """
    eps_y = coupon["sy_max"] / coupon["E"]
    base = {k: coupon[k] for k in ("E", "sy_max", "sy_min", "su", "eps_u")}
    if yield_plateau:
        if coupon.get("s_L") is not None:
            base["sy_min"] = coupon["s_L"]
        limits = {"eps_yp": (eps_y, coupon["eps_u"]), "b1": (0.0, 200.0), "n2": (0.3, 3.0)}
    else:
        limits = {"eps_yp": (eps_y, eps_y), "b1": (1.0, 1.0), "n2": (0.8, 1.0)}
    limits.update(bounds or {})
    names = list(limits)
    strain, stress = coupon["strain_true"], coupon["stress_true"]

    def build(x):
        mat = dict(base)
        mat.update(zip(names, (float(v) for v in x)))
        mat["b2"] = considere_b2(mat["su"], mat["sy_min"], mat["eps_u"], max(mat["eps_yp"], eps_y), mat["n2"])
        return mat

    def objective(x):
        mat = build(x)
        if mat["b2"] is None:             # no curve with the required slope for this n2
            return 1e3
        return curve_error(strain, stress, equivalent_stress(strain, mat))

    x, error = differential_evolution(objective, [limits[k] for k in names], **de_options)
    return build(x), error


# ----------------------------------------------------------------------------
# Material, second phase: after necking
# ----------------------------------------------------------------------------
class _BudgetReached(Exception):
    """The number of analyses has reached max_runs."""


def bracket_search(run_one, x0, steps, lo, hi, max_runs=20, parallel=3, decimals=3, describe=None, verbose=True):
    """
    Find the minimum of a function of one variable that is expensive and slightly noisy,
    such as the error of a finite element model.

    run_one(x) runs one analysis and returns a dictionary with at least 'error'. For each
    step h the points x - h, x and x + h are analyzed at the same time. The three points
    move sideways until the best one is in the middle. Then x moves to the minimum of the
    parabola through them, and the next, smaller step follows. No point is run twice.

    Returns the list of all runs, each with its 'x'.
    """
    history, cache = [], {}

    def errors(points):
        points = [round(float(np.clip(x, lo, hi)), decimals) for x in points]
        todo = [x for x in dict.fromkeys(points) if x not in cache]
        if len(history) + len(todo) > max_runs:
            raise _BudgetReached()
        with ThreadPoolExecutor(max_workers=max(1, parallel)) as pool:
            for x, run in zip(todo, pool.map(run_one, todo)):
                run["x"] = x
                cache[x] = run["error"]
                history.append(run)
                if verbose:
                    print("  run %2d: %s -> error = %.5f"
                          % (len(history), describe(run) if describe else "x = %g" % x, run["error"]), flush=True)
        return points, [cache[x] for x in points]

    x = float(np.clip(x0, lo, hi))
    try:
        for h in steps:
            xs, e = errors([x - h, x, x + h])
            while int(np.argmin(e)) != 1 and xs[int(np.argmin(e))] not in (lo, hi) and len(set(xs)) == 3:
                x = xs[int(np.argmin(e))]
                xs, e = errors([x - h, x, x + h])
            x = xs[int(np.argmin(e))]
            if len(set(xs)) == 3:
                a, b, _ = np.polyfit(xs, e, 2)
                if a > 0.0:
                    x = float(np.clip(-b / (2.0 * a), xs[0], xs[2]))
    except _BudgetReached:
        if verbose:
            print("  max_runs = %d reached." % max_runs)
    return history


def calibrate_post_necking(material, test_strain, test_stress, run_model,
                           x0=None, steps=(5.0, 1.5, 0.4), max_runs=20, parallel=3, verbose=True):
    """
    Find the control stress for which the coupon model follows the test after necking.

    material    : result of calibrate_pre_necking(); a value 'sc' is used as first guess
    test_strain, test_stress : engineering curve of the test up to fracture
    run_model   : function(material) -> engineering strain, engineering stress of the model,
                  see abaqus.coupon_model_runner()
    steps       : step sizes of the search [MPa]. Below about 0.5 MPa the numerical noise
                  of the model is larger than the improvement.

    Only the part after the peak is compared, because the part before is already fixed. If
    an analysis stops early, the missing part counts as zero stress and gives a large error.

    Returns the material with 'sc', 'eps_c' and 'b3', and the list of all runs.
    """
    su, eps_u = material["su"], material["eps_u"]
    eps_c = CONTROL_STRAIN_RATIO * eps_u
    material = dict(material, eps_c=eps_c)
    sc_min, sc_max = control_stress_bounds(su, eps_u, eps_c)
    lo, hi = sc_min + 0.01 * (sc_max - sc_min), sc_max - 0.01 * (sc_max - sc_min)
    if x0 is None:
        x0 = material.get("sc", 0.5 * (sc_min + sc_max))

    def build(sc):
        mat = dict(material)
        mat["sc"] = sc
        mat["b3"] = considere_b(su, eps_u, sc, eps_c)
        return mat

    test_strain = np.asarray(test_strain, dtype=float)
    test_stress = np.asarray(test_stress, dtype=float)
    post = test_strain >= test_strain[np.argmax(test_stress)]
    test_strain, test_stress = test_strain[post], test_stress[post]

    def run_one(sc):
        mat = build(sc)
        sim_strain, sim_stress = run_model(mat)
        sim = np.interp(test_strain, sim_strain, sim_stress, right=0.0)
        return {"sc": sc, "eps_c": eps_c, "b3": mat["b3"],
                "error": curve_error(test_strain, test_stress, sim),
                "sim_strain": sim_strain, "sim_stress": sim_stress}

    history = bracket_search(run_one, x0, steps, lo, hi, max_runs, parallel, verbose=verbose,
                             describe=lambda r: "sc = %.2f MPa (b3 = %.3f)" % (r["sc"], r["b3"]))
    best = min(history, key=lambda h: h["error"])
    return build(best["sc"]), history


# ----------------------------------------------------------------------------
# Threads
# ----------------------------------------------------------------------------
def _initial_stiffness(disp, force, fraction=(0.2, 0.5)):
    i_peak = int(np.argmax(force))
    F_max = force[i_peak]
    idx = [i for i in range(i_peak) if fraction[0] * F_max < force[i] < fraction[1] * F_max]
    return linregress(disp[idx], force[idx]).slope


def isolate_thread_response(disp_test, force_test, disp_body, force_body):
    r"""
    Deformation of the threads: test deformation minus the deformation of head, shank and nut.

    The second part comes from a bolt model with a rigid thread link (Fig. 14b):

        F            Head+Shank+Nut          test
        |               /  (rigid link)  __----__
        |              /           __----        --_
        |             /       __---                 \
        |            /<------>       thread deformation at
        |           /  _--           the same force
        |          / _-
        |         /_-
        +------------------------------------------- Delta

    After the peak the rest of the bolt unloads elastically.
    Returns the thread deformation at every point of the test.
    """
    disp_test = np.asarray(disp_test, dtype=float)
    force_test = np.asarray(force_test, dtype=float)
    disp_body = np.asarray(disp_body, dtype=float)
    force_body = np.asarray(force_body, dtype=float)

    # np.interp needs an increasing force, so repeated values are removed
    i_b = int(np.argmax(force_body))
    F_b = np.maximum.accumulate(force_body[:i_b + 1])
    F_b, keep = np.unique(F_b, return_index=True)
    D_b = disp_body[:i_b + 1][keep]

    i_t = int(np.argmax(force_test))
    if force_test[i_t] > F_b[-1]:
        raise ValueError("The model with the rigid link does not reach the peak force of the test. "
                         "Run it to a larger deformation.")

    K_body = _initial_stiffness(disp_body, force_body)
    d_body = np.interp(force_test, F_b, D_b)
    d_body_peak = d_body[i_t]
    d_body[i_t + 1:] = d_body_peak - (force_test[i_t] - force_test[i_t + 1:]) / K_body
    return disp_test - d_body


def thread_stiffness(disp, force):
    """Slope of the first part of the thread curve. This is all that HR bolts need."""
    return _initial_stiffness(np.asarray(disp, float), np.asarray(force, float))


def calibrate_thread(disp, force, bounds=None, **de_options):
    """
    Fit Eq. 20 to the isolated thread curve of an HV bolt.

    The stiffness, the peak and the last point are read from the curve. Fy, b1, b2 and n2
    are fitted. Returns the thread dictionary and the error of Eq. 21.
    """
    disp = np.asarray(disp, dtype=float)
    force = np.asarray(force, dtype=float)

    K = thread_stiffness(disp, force)
    i_u = int(np.argmax(force))
    thread = {"K": K, "Fu": force[i_u], "Delta_u": disp[i_u], "Ff": force[-1], "Delta_f": disp[-1]}

    limits = {
        "Fy": (0.5 * thread["Fu"], min(0.98 * thread["Fu"], 0.99 * K * thread["Delta_u"])),
        "b1": (B_MIN, 100.0),
        "b2": (B_MIN, 100.0),
        "n2": (0.2, 5.0),
    }
    limits.update(bounds or {})
    names = list(limits)

    def build(x):
        t = dict(thread)
        t.update(zip(names, (float(v) for v in x)))
        return t

    def objective(x):
        t = build(x)
        # The hardening branch must not start steeper than the elastic one, otherwise the
        # plastic deformation in the Abaqus table would decrease. 1 % is tolerated.
        excess = initial_slope(t["Fy"] / t["K"], t["Delta_u"], t["Fy"], t["Fu"], t["b1"]) / t["K"] - 1.01
        return curve_error(disp, force, thread_force(disp, t)) * (1.0 + 100.0 * max(0.0, excess))

    x, error = differential_evolution(objective, [limits[k] for k in names], **de_options)
    return build(x), error
