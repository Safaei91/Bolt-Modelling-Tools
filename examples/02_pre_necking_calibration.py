"""
Example 2 - Calibration of the stress-strain law up to necking (Section 5.1, first phase).
No Abaqus needed.

Coupon BM is bolt steel without a yield plateau. For mild steel use yield_plateau=True,
which also fits the end of the plateau and b1.
"""
from pathlib import Path

from hsbolt.calibration import calibrate_pre_necking
from hsbolt.material import equivalent_stress
from hsbolt.plotting import plot_curves
from hsbolt.testdata import process_coupon, read_curve

DATA = Path(__file__).resolve().parent.parent / "data"

coupon = process_coupon(*read_curve(DATA / "coupon_BM.csv"), elastic_range=(200.0, 300.0))
mat, error = calibrate_pre_necking(coupon, yield_plateau=False)

for key in ("E", "sy_max", "eps_yp", "su", "eps_u", "b2", "n2"):
    print("%-7s = %.5g" % (key, mat[key]))
print("error   = %.5f" % error)
print("engineering strain at fracture = %.4f" % coupon["fracture_strain_eng"])

strain = coupon["strain_true"]
plot_curves([
    (coupon["strain_eng"], coupon["stress_eng"], "Exp. (eng.)", {"color": "gray"}),
    (strain, coupon["stress_true"], "Exp. (true)", {"color": "black"}),
    (strain, equivalent_stress(strain, mat), "Eq. 8", {"color": "black", "linestyle": "--"}),
], r"Strain, $\varepsilon$", r"Stress, $\sigma$ (MPa)", filename="02_pre_necking.pdf")
