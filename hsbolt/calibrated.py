"""
Geometry and calibrated values of the paper.

    Table 1       COUPONS, FLAT_COUPONS
    Table 2       BOLTS
    Table 3       MATERIALS
    Table 4       THREADS
    Eq. 22        control_stress()       control stress for a mesh size
    Eq. 23        reference_strain()     reference strain for a mesh size
    Eq. 24        imperfection_value()   imperfection of a reduced coupon model
    Section 6.1   lever_arms()           lever arms of the loading protocol

The values of Eq. 22 and 23 were found with C3D8R elements. They have to be
calibrated again for other element types.

Units are N, mm and MPa.
"""
import numpy as np

# ----------------------------------------------------------------------------
# Table 1: coupons
# ----------------------------------------------------------------------------
#        plain bar (BM)                 notched bar (BMN1, BMN2)
#
#          |<-W->|                            |<-W->|
#          +-----+  ---                       +-----+
#          |head |   | L_h                    |     |
#          +-+ +-+  ---                       +-+ +-+
#             )(       <- radius R_f             )(
#            |  |    ---      ---               |  |
#            |  |     |        |                |  |       ---
#   d_g ->   |  |     | L_g    | L_p            >  <  d_c   | L_c   (root radius R_n)
#            |  |     |        |                |  |       ---
#            |  |    ---      ---               |  |
#             )(                                 )(
#          +-+ +-+                            +-+ +-+
#          |head |                            |     |
#          +-----+                            +-----+
#
# The reduced models contain only the gauge length L_g.
COUPONS = {
    "BM":   {"d_g": 8.0, "L_g": 40.0, "L_p": 48.0, "L_h": 15.0, "W": 12.0, "R_f": 6.0},
    "BMN1": {"d_g": 8.0, "L_g": 40.0, "L_p": 48.0, "L_h": 15.0, "W": 12.0, "R_f": 6.0,
             "L_c": 4.0, "d_c": 6.0, "R_n": 1.0},
    "BMN2": {"d_g": 8.0, "L_g": 40.0, "L_p": 48.0, "L_h": 15.0, "W": 12.0, "R_f": 6.0,
             "L_c": 8.0, "d_c": 4.0, "R_n": 2.0},
}

# Flat coupons used for the S355 and S460 calibration, with the measured section of
# the calibrated specimen: a0 thickness, b0 width, W grip width, R_f transition radius.
FLAT_COUPONS = {
    "S355-106x10x30": {"a0": 29.80, "b0": 10.50, "L_g": 100.0, "L_p": 106.0,
                       "L_h": 25.1, "W": 35.2, "R_f": 12.0},
    "S460-80x20x12":  {"a0": 12.23, "b0": 19.67, "L_g": 80.0, "L_p": 80.0,
                       "L_h": 18.1, "W": 44.7, "R_f": 12.0},
}

# ----------------------------------------------------------------------------
# Table 2: bolts
# ----------------------------------------------------------------------------
#            |<--d_h-->|
#            +---------+   ---
#            |  head   |    |  t_h
#            +---+ +---+   ---
#                | |         |
#                | |  d_s    |  L_s   shank
#                | |         |
#                +-+        ---
#                |:|         |  L_t   free threaded length, diameter d_t
#            +---+:+---+    ---
#            |   nut   |     |  t_n   outer diameter d_n
#            +---+:+---+    ---
#                |:|         |  L_r   thread beyond the nut
#                +-+        ---
#
# The thread is modeled as a plain cylinder of diameter d_t.
BOLTS = {
    ("M16", "HR"): {"t_h": 11.2, "L_s": 56.3, "L_t": 23.7, "t_n": 14.4, "L_r": 4.8,
                    "d_h": 27.1, "d_s": 16.0, "d_t": 14.14, "d_n": 26.5},
    ("M16", "HV"): {"t_h": 10.1, "L_s": 69.9, "L_t": 10.1, "t_n": 13.0, "L_r": 6.9,
                    "d_h": 26.9, "d_s": 16.0, "d_t": 14.14, "d_n": 26.8},
    ("M20", "HR"): {"t_h": 13.2, "L_s": 61.0, "L_t": 19.0, "t_n": 17.5, "L_r": 11.2,
                    "d_h": 31.8, "d_s": 20.0, "d_t": 17.66, "d_n": 31.5},
    ("M20", "HV"): {"t_h": 13.4, "L_s": 70.7, "L_t": 9.3, "t_n": 16.2, "L_r": 13.1,
                    "d_h": 31.8, "d_s": 20.0, "d_t": 17.66, "d_n": 31.8},
    ("M24", "HR"): {"t_h": 16.2, "L_s": 57.3, "L_t": 22.7, "t_n": 21.0, "L_r": 18.9,
                    "d_h": 40.4, "d_s": 24.0, "d_t": 21.2, "d_n": 40.7},
    ("M24", "HV"): {"t_h": 16.2, "L_s": 73.0, "L_t": 7.1, "t_n": 19.9, "L_r": 19.6,
                    "d_h": 40.6, "d_s": 24.0, "d_t": 21.2, "d_n": 40.7},
    # d_s of the M27 bolt is the measured value (nominal: 27.0 mm)
    ("M27", "HV"): {"t_h": 16.96, "L_s": 46.25, "L_t": 13.85, "t_n": 22.0, "L_r": 7.42,
                    "d_h": 45.41, "d_s": 26.77, "d_t": 24.17, "d_n": 46.0},
    ("M30", "HV"): {"t_h": 19.43, "L_s": 52.26, "L_t": 11.0, "t_n": 23.58, "L_r": 7.74,
                    "d_h": 50.1, "d_s": 30.0, "d_t": 26.74, "d_n": 49.81},
}

# The thread does not end abruptly at the shank. The run-out is modeled as a short cone
# from d_t to d_s with these lengths [mm] (about 1.25 times the pitch, ISO 3508).
# It takes the place of the first part of the shank, so the total length does not change.
# Set L_taper to zero for a sharp step.
RUN_OUT = {"M16": 2.5, "M20": 3.2, "M24": 3.8, "M27": 3.8, "M30": 4.5}
for (_size, _type), _g in BOLTS.items():
    _g["L_taper"] = RUN_OUT[_size]

# Bolts of the tests in data/test_data.xlsx. They are those of Table 2, except for M30: the
# tested bolts were 105 mm long, the one of Table 2 is 95 mm long. Use this geometry to
# calibrate the threads or to compare with a test.
TESTED_BOLTS = dict(BOLTS)
TESTED_BOLTS[("M30", "HV")] = dict(BOLTS[("M30", "HV")], L_s=62.68, L_t=9.0, L_r=9.74)

# ----------------------------------------------------------------------------
# Table 3: materials
# ----------------------------------------------------------------------------
#   stress
#      |                                    control point (eps_c, sc)
#   sc |- - - - - - - - - - - - - - - - - - - - o
#   su |- - - - - - - - - - - -o---------------       post-necking: b3 (Considere)
#      |              _____---  necking (eps_u, su)
#      |         __---    hardening: b2, n2
# sy_max --o--_ --o                                   plateau: b1, ends at (eps_yp, sy_min)
#      |  /
#      | /  E
#      +--------------------------------------------- strain
#
# The control strain is fixed at eps_c = 3 eps_u and can lie beyond fracture. Only the
# control stress sc has to be calibrated after necking, and it depends on the mesh.
MATERIALS = {
    # 10.9 bolt steel, coupon BM. It has no yield plateau: eps_yp = sy_max / E.
    # b2 = 30.176 comes from the fit without the Considere condition and was used in the
    # simulations. Eq. 9 gives the 33.95 of Table 3; the two curves differ by less than
    # 1.4 MPa.
    "10.9": {"E": 191434.34, "sy_max": 1075.47, "sy_min": 1075.47, "eps_yp": 0.00562,
             "su": 1158.91, "eps_u": 0.04204, "eps_c": 3.0 * 0.04204,
             "b1": 1.0, "b2": 30.176, "n2": 1.0},
    # S355 and S460 plate steel, flat coupons. b1 = 200 is the upper limit of the fit.
    "S355": {"E": 199.7e3, "sy_max": 393.2, "sy_min": 378.3, "eps_yp": 0.02130,
             "su": 555.5, "eps_u": 0.14900, "eps_c": 0.4470,
             "b1": 200.0, "b2": 5.37, "n2": 0.75},
    "S460": {"E": 196.6e3, "sy_max": 492.9, "sy_min": 473.4, "eps_yp": 0.02323,
             "su": 708.7, "eps_u": 0.14382, "eps_c": 0.4315,
             "b1": 200.0, "b2": 7.45, "n2": 0.79},
}

# Parameters of Eq. 22 and 23. d is the smallest dimension of the coupon section, l_c the
# range of mesh sizes used in the calibration.
MESH_LAWS = {
    "10.9": {"d": 8.0,   "l_c": (0.1, 2.0),
             "sc0": 1201.1, "dsc": 62.0, "beta": 2.27 / 8.0,
             "eps0": 2.614, "deps": 1.656, "gamma": 1.168 / 8.0},
    "S355": {"d": 10.50, "l_c": (0.5, 2.0),
             "sc0": 702.0, "dsc": 8.8, "beta": 0.207,
             "eps0": 2.653, "deps": 0.902, "gamma": 0.107},
    "S460": {"d": 12.23, "l_c": (0.5, 2.0),
             "sc0": 870.4, "dsc": 22.9, "beta": 0.193,
             "eps0": 3.013, "deps": 1.244, "gamma": 0.095},
}

# Calibrated values of coupon BM behind Eq. 22 and 23 for grade 10.9. For the two finest
# meshes sc was taken from Eq. 22. The reduced model had the imperfection IMPERFECTION_BM.
CALIBRATION_BM = np.array([
    # l_c    sc       b3       eps_ref
    [0.10, 1200.95, 23.858, 2.5686],
    [0.15, 1200.72, 24.049, 2.5422],
    [0.20, 1200.50, 24.233, 2.5075],
    [0.25, 1200.55, 24.191, 2.4592],
    [0.50, 1197.86, 26.566, 2.2056],
    [0.75, 1194.91, 29.496, 1.9303],
    [1.00, 1190.30, 34.968, 1.7081],
    [1.25, 1185.47, 42.399, 1.5240],
    [1.50, 1179.28, 56.397, 1.3558],
    [1.75, 1172.03, 88.279, 1.1963],
    [2.00, 1168.33, 123.023, 1.1414],
])


# Imperfection of the reduced model of coupon BM. The parallel length of this coupon is six
# times its diameter, which is outside the range of Eq. 24. Such long bars need less than the
# equation gives. Use this value to repeat the calibration of the table above.
IMPERFECTION_BM = {"delta": 6.56e-4, "L_neck": 8.0}


def _mesh_ratio(l_c, grade, d):
    """l_c / d, with a warning outside the calibrated range."""
    law = MESH_LAWS[grade]
    ratio = np.asarray(l_c, dtype=float) / (law["d"] if d is None else d)
    low, high = (v / law["d"] for v in law["l_c"])
    if np.any(ratio < low - 1e-9) or np.any(ratio > high + 1e-9):
        print("Warning: mesh size ratio outside the calibrated range %.3f-%.3f of grade %s." % (low, high, grade))
    return ratio


def control_stress(l_c, grade="10.9", d=None):
    """
    Eq. 22: control stress [MPa] for a characteristic mesh size l_c [mm].

    The law depends on l_c / d. By default d is the section of the calibrated coupon,
    so l_c is the only input. This is how the bolts of the paper were analyzed.
    """
    law = MESH_LAWS[grade]
    return law["sc0"] - law["dsc"] * (1.0 - np.exp(-(_mesh_ratio(l_c, grade, d) / law["beta"])**2))


def reference_strain(l_c, grade="10.9", d=None):
    """Eq. 23: reference strain for a characteristic mesh size l_c [mm], see control_stress() for d."""
    law = MESH_LAWS[grade]
    return law["eps0"] - law["deps"] * (1.0 - np.exp(-(_mesh_ratio(l_c, grade, d) / law["gamma"])**1.5))


def material(grade, l_c, d=None):
    """Complete material (Eq. 8 and fracture) of grade '10.9', 'S355' or 'S460' for a mesh size l_c [mm]."""
    mat = dict(MATERIALS[grade])
    mat["sc"] = control_stress(l_c, grade, d)
    mat["eps_ref"] = reference_strain(l_c, grade, d)
    return mat


def imperfection_value(length_ratio, gauge_ratio):
    """
    Eq. 24: imperfection delta_imp [mm] of a reduced coupon model.

    length_ratio : parallel length / largest section dimension, L_p / d_max
    gauge_ratio  : gauge length / parallel length, L_g / L_p

    Calibrated for length ratios of 3.1 to 5.6. Longer specimens need a smaller value, see
    IMPERFECTION_BM and example 09.
    """
    return 0.290 * np.exp(-0.436 * length_ratio) * gauge_ratio**3.09


def coupon_imperfection(geometry):
    """Imperfection block for abaqus.run_coupon(), necking length = largest section dimension."""
    d = geometry["d_g"] if "d_g" in geometry else max(geometry["a0"], geometry["b0"])
    delta = imperfection_value(geometry["L_p"] / d, geometry["L_g"] / geometry["L_p"])
    return {"delta": float(delta), "L_neck": d}


# ----------------------------------------------------------------------------
# Table 4: threads
# ----------------------------------------------------------------------------
#     F
#     |               (Delta_u, Fu)
#  Fu |- - - - - - - - - -o--_
#  Ff |- - - - - - - - _--     -o (Delta_f, Ff)    the threads fail, then the
#     |          __--   b1   b2, n2 |              force drops to zero
#  Fy |- - - -o--                   |
#     |      /                      |
#     |     / K                     |
#     +------------------------------------------ Delta
#
# K_HR is the stiffness for HR bolts, where the threads do not strip and the link stays
# linear. There are no HR tests for M27 and M30.
THREADS = {
    # M16 HV was recalibrated on the Zonal bolt model (Table 4 of the paper): in that model about 2 % of
    # the force bypasses the link, so the link peaks below the test (152.0 vs 156.5 kN). The procedure of
    # examples/05 on the uniform model gives K 450.8, Fy 125.6, Fu 156.5, Delta_u 0.561, Ff 134.1,
    # Delta_f 0.929, b1 14.45, b2 13.10, n2 1.19.
    "M16": {"K_HR": 487.3e3, "K": 444.5e3, "Fy": 124.4e3, "Fu": 152.0e3, "Delta_u": 0.5424,
            "Ff": 136.8e3, "Delta_f": 0.8864, "b1": 15.88, "b2": 13.6, "n2": 1.227},
    "M20": {"K_HR": 471.8e3, "K": 507.5e3, "Fy": 215.4e3, "Fu": 265.3e3, "Delta_u": 0.8829,
            "Ff": 251.5e3, "Delta_f": 1.233, "b1": 10.1, "b2": 15.42, "n2": 1.225},
    "M24": {"K_HR": 617.3e3, "K": 529.0e3, "Fy": 284.8e3, "Fu": 385.5e3, "Delta_u": 1.415,
            "Ff": 329.1e3, "Delta_f": 2.096, "b1": 5.22, "b2": 6.89, "n2": 1.28},
    "M27": {"K_HR": None, "K": 527.2e3, "Fy": 406.8e3, "Fu": 523.0e3, "Delta_u": 1.407,
            "Ff": 491.3e3, "Delta_f": 1.678, "b1": 4.221, "b2": 2.211, "n2": 0.456},
    "M30": {"K_HR": None, "K": 565.0e3, "Fy": 436.4e3, "Fu": 632.8e3, "Delta_u": 2.418,
            "Ff": 320.9e3, "Delta_f": 3.315, "b1": 2.827, "b2": 9.001, "n2": 0.6302},
}


def thread_link(size, bolt_type):
    """Thread link of a bolt for abaqus.run_bolt(), bolt_type 'HV' or 'HR'."""
    t = THREADS[size]
    if bolt_type == "HR":
        if t["K_HR"] is None:
            raise ValueError("No HR stiffness available for %s." % size)
        return {"type": "HR", "K": t["K_HR"]}
    link = {k: v for k, v in t.items() if k != "K_HR"}
    link["type"] = "HV"
    return link


# ----------------------------------------------------------------------------
# Section 6.1: loading protocol
# ----------------------------------------------------------------------------
def lever_arms(size, bolt_type):
    """
    Lever arms a [mm] of the loading protocol, named after the T-stub failure modes.

                                       _/    flange, rotated by theta
                                   _/  |
                               _/      |  Delta, elongation of the bolt
                           _/          |
        yield line   o_/  theta        |
                     ^-----------------+-----
                     |<------ a ------>|
                                      bolt

    Elongation and rotation are imposed together with theta = Delta / a. Mode 3 is pure
    tension (a = None). d_0 is the hole diameter: d_s + 2 mm up to M24, d_s + 3 mm above.
    """
    g = BOLTS[(size, bolt_type)]
    d_0 = g["d_s"] + (2.0 if float(size[1:]) <= 24 else 3.0)
    return {"Severe": 0.5 * g["d_s"],
            "Mode 1": 0.5 * g["d_h"],
            "Mode 2": 1.2 * d_0,
            "Mode 3": None}
