"""
Example 9 - Imperfection needed by a reduced coupon model (Section 5.3, Fig. 17a).
Needs Abaqus.

The complete specimen necks by itself. For the reduced model the imperfection is changed
until both give the same engineering curve. This is done for round bars of 10.9 steel with
different parallel lengths and compared with Eq. 24. The paper calibrated Eq. 24 with flat
specimens, which can be studied in the same way with the types 'flat' and 'flat_complete'.

Results are stored in 09_imperfection.csv after each case; finished cases are skipped.
"""
import csv
import os
from pathlib import Path

import numpy as np

from hsbolt import calibrated as cal
from hsbolt.abaqus import run_coupon
from hsbolt.calibration import bracket_search, curve_error
from hsbolt.testdata import process_coupon, read_curve

MESH_SIZES = [2.0, 1.5, 1.0, 0.5]
LENGTH_RATIOS = [3.0, 4.0, 5.0, 6.0, 8.0]      # L_p / d_g
RESULTS = "09_imperfection.csv"
FIELDS = ["l_c", "length_ratio", "delta_mm", "delta_eq24_mm", "error"]

DATA = Path(__file__).resolve().parent.parent / "data"
coupon = process_coupon(*read_curve(DATA / "coupon_BM.csv"), elastic_range=(200.0, 300.0))
fracture_strain = coupon["fracture_strain_eng"]

done = set()
if os.path.exists(RESULTS):
    with open(RESULTS) as f:
        done = {(float(r["l_c"]), float(r["length_ratio"])) for r in csv.DictReader(f)}
else:
    with open(RESULTS, "w", newline="") as f:
        csv.DictWriter(f, FIELDS).writeheader()


def study(l_c, ratio):
    mat = cal.material("10.9", l_c)
    settings = dict(n_cpus=1 if l_c >= 1.0 else 2, fe_area=True)
    tag = "ex09_%.2fmm_%.0f" % (l_c, ratio)

    # same ratio of gauge length to parallel length as coupon BM
    BM = cal.COUPONS["BM"]
    L_p = ratio * BM["d_g"]
    complete = dict(BM, type="complete", L_p=L_p, L_g=BM["L_g"] / BM["L_p"] * L_p)
    reduced = dict(complete, type="reduced")

    ref = run_coupon(complete, mat, l_c, 1.2 * fracture_strain, job_name=tag + "_complete", **settings)
    strain = np.linspace(0.0, fracture_strain, 400)
    target = np.interp(strain, ref["eng_strain"], ref["eng_stress"])

    def run_one(log_delta):
        res = run_coupon(reduced, mat, l_c, 1.05 * fracture_strain, job_name="%s_%.3f" % (tag, log_delta),
                         imperfection={"delta": 10.0**log_delta, "L_neck": reduced["d_g"]}, **settings)
        stress = np.interp(strain, res["eng_strain"], res["eng_stress"], right=0.0)
        return {"error": curve_error(strain, target, stress)}

    # The imperfection covers several orders of magnitude, so its logarithm is searched.
    delta_24 = cal.coupon_imperfection(reduced)["delta"]
    history = bracket_search(run_one, np.log10(delta_24), steps=(0.3, 0.1, 0.03), lo=-5.0, hi=-1.0)
    best = min(history, key=lambda r: r["error"])
    return {"l_c": l_c, "length_ratio": ratio, "delta_mm": 10.0**best["x"], "delta_eq24_mm": delta_24,
            "error": best["error"]}


for l_c in MESH_SIZES:
    for ratio in LENGTH_RATIOS:
        if (l_c, ratio) in done:
            continue
        row = study(l_c, ratio)
        with open(RESULTS, "a", newline="") as f:
            csv.DictWriter(f, FIELDS).writerow(row)
        print("l_c = %.2f mm, L_p/d_g = %.0f: delta = %.2e mm (Eq. 24: %.2e mm)"
              % (l_c, ratio, row["delta_mm"], row["delta_eq24_mm"]), flush=True)
