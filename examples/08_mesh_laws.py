"""
Example 8 - Control stress and reference strain for several mesh sizes, and the fit of
Eq. 22 and 23 (Fig. 15c and 16a). Needs Abaqus.

This repeats example 3 for every mesh size. Results are stored in 08_mesh_laws.csv after
each one, and finished mesh sizes are skipped when the script is started again.
"""
import csv
import os
from pathlib import Path

import numpy as np
from scipy.optimize import curve_fit

from hsbolt import calibrated as cal
from hsbolt.abaqus import coupon_model_runner, run_coupon
from hsbolt.calibration import calibrate_post_necking
from hsbolt.fracture import exact_reference_strain, fracture_strain_round, reference_strain_approx
from hsbolt.plotting import plot_curves
from hsbolt.testdata import process_coupon, read_curve

MESH_SIZES = [2.0, 1.5, 1.25, 1.0, 0.75, 0.5, 0.25]     # the coarse ones are fast, so they go first
RESULTS = "08_mesh_laws.csv"
FIELDS = ["l_c", "sc", "b3", "error", "eps_ref_exact", "eps_ref_approx"]

DATA = Path(__file__).resolve().parent.parent / "data"
coupon = process_coupon(*read_curve(DATA / "coupon_BM.csv"), elastic_range=(200.0, 300.0))
fracture_strain = coupon["fracture_strain_eng"]
geometry = dict(cal.COUPONS["BM"], type="reduced")
d_g = geometry["d_g"]

done = set()
if os.path.exists(RESULTS):
    with open(RESULTS) as f:
        done = {float(row["l_c"]) for row in csv.DictReader(f)}
else:
    with open(RESULTS, "w", newline="") as f:
        csv.DictWriter(f, FIELDS).writeheader()

for l_c in MESH_SIZES:
    if l_c in done:
        continue
    tag = "ex08_%.2fmm" % l_c
    settings = dict(imperfection=cal.IMPERFECTION_BM, n_cpus=1 if l_c >= 0.5 else 4, fe_area=True)
    run_model = coupon_model_runner(geometry, l_c, 1.05 * fracture_strain, job_prefix=tag, **settings)
    mat, history = calibrate_post_necking(cal.material("10.9", l_c), coupon["strain_eng"], coupon["stress_eng"],
                                          run_model)
    res = run_coupon(geometry, mat, l_c, 1.05 * fracture_strain, job_name=tag + "_final", **settings)
    exact = exact_reference_strain(res["gauge_elongation"], res["peeq"], res["triax"],
                                   target_disp=fracture_strain * geometry["L_g"])
    eps_f = fracture_strain_round(d_g, 2.0 * res["neck_radius"][exact["frame"]])
    row = {"l_c": l_c, "sc": mat["sc"], "b3": mat["b3"], "error": min(h["error"] for h in history),
           "eps_ref_exact": exact["eps_ref"],
           "eps_ref_approx": reference_strain_approx(mat["su"], mat["E"], mat["eps_u"], eps_f)}
    with open(RESULTS, "a", newline="") as f:
        csv.DictWriter(f, FIELDS).writerow(row)
    print("l_c = %.2f mm: sc = %.1f MPa, eps_ref = %.3f (approximate %.3f)"
          % (l_c, row["sc"], row["eps_ref_exact"], row["eps_ref_approx"]), flush=True)


# Fit of the two mesh laws
def control_law(r, sc0, dsc, beta):
    return sc0 - dsc * (1.0 - np.exp(-(r / beta)**2))


def reference_law(r, eps0, deps, gamma):
    return eps0 - deps * (1.0 - np.exp(-(r / gamma)**1.5))


table = np.sort(np.atleast_1d(np.genfromtxt(RESULTS, delimiter=",", names=True)), order="l_c")
if len(table) >= 4:
    ratio = table["l_c"] / d_g
    p, _ = curve_fit(control_law, ratio, table["sc"], p0=[1201.0, 60.0, 0.28], maxfev=20000)
    q, _ = curve_fit(reference_law, ratio, table["eps_ref_exact"], p0=[2.6, 1.6, 0.146], maxfev=20000)
    print("Eq. 22: sc0 = %.1f MPa, dsc = %.1f MPa, beta = %.3f" % tuple(p))
    print("Eq. 23: eps0 = %.3f, deps = %.3f, gamma = %.3f" % tuple(q))

    x = np.linspace(0.0, ratio.max(), 200)
    points = {"color": "black", "marker": "o", "linestyle": "none"}
    plot_curves([(ratio, table["sc"], "Calibrated", points),
                 (x, control_law(x, *p), "Eq. 22", {"color": "gray"})],
                r"Mesh size ratio, $l_c/d_g$", r"Control stress, $\sigma_c$ (MPa)",
                filename="08_control_stress.pdf", show=False, from_origin=False, legend="lower left")
    plot_curves([(ratio, table["eps_ref_exact"], "Exact", points),
                 (ratio, table["eps_ref_approx"], "Approximate", dict(points, color="gray", marker="s")),
                 (x, reference_law(x, *q), "Eq. 23", {"color": "gray"})],
                r"Mesh size ratio, $l_c/d_g$", r"Reference strain, $\varepsilon_{ref}$",
                filename="08_reference_strain.pdf", show=False, legend="lower left")
