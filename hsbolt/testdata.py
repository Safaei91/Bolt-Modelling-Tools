"""Reading and cleaning of experimental curves."""
from pathlib import Path

import numpy as np
import pandas as pd
from scipy.stats import linregress

from .material import eng_to_true

TEST_DATA = Path(__file__).resolve().parent.parent / "data" / "test_data.xlsx"


def read_curve(path, x_col=0, y_col=1, x_scale=1.0, y_scale=1.0):
    """Read two columns of a .csv or Excel file. Rows that are not numbers (headers) are skipped."""
    if str(path).lower().endswith((".xlsx", ".xls")):
        df = pd.read_excel(path, header=None)
    else:
        df = pd.read_csv(path, header=None)
    data = df.iloc[:, [x_col, y_col]].apply(pd.to_numeric, errors="coerce").dropna()
    return data.iloc[:, 0].to_numpy() * x_scale, data.iloc[:, 1].to_numpy() * y_scale


def read_test(sheet, test, path=TEST_DATA):
    """
    Force-deformation curve of one test of the paper, from data/test_data.xlsx.

        read_test("M24 HV", "1")                bolts: sheet and test number
        read_test("10.9-BM", "10.9-BM-1")       coupons: label and test name

    Returns the deformation [mm] and the force [N]. The curves are already corrected. For the
    M27 and M30 bolts this is the adjusted deformation, see the sheet "Read me" of the workbook.
    """
    df = pd.read_excel(path, sheet_name=sheet, header=None)
    names = [str(v).replace("Test ", "") for v in df.iloc[4]]
    if str(test) not in names:
        raise ValueError("No test %s in sheet %s. Available: %s"
                         % (test, sheet, ", ".join(n for n in names if n != "nan")))
    col = names.index(str(test))
    data = df.iloc[6:, [col, col + 1]].dropna().astype(float)
    return data.iloc[:, 0].to_numpy(), data.iloc[:, 1].to_numpy() * 1e3


def smooth_deformation(x, window=15):
    """
    Moving average for a noisy deformation signal, e.g. from a video extensometer.
    The result is not allowed to decrease, because the test is displacement controlled.
    """
    x = np.asarray(x, dtype=float)
    if window > 1 and len(x) > window:
        pad = window // 2
        xp = np.concatenate((np.full(pad, x[0]), x, np.full(window - 1 - pad, x[-1])))
        x = np.convolve(xp, np.ones(window) / window, mode="valid")
    return np.maximum.accumulate(x)


def zero_curve(x, y, elastic_range=None, n_ramp=100):
    """
    Remove the initial slack of a test curve.

    A line is fitted to the elastic part, between the two values of elastic_range
    (20 to 50 % of the peak if not given). The curve is shifted so that the line
    passes through the origin, and the disturbed first part is replaced by the line.

    Returns x, y and the elastic slope.
    """
    x = np.asarray(x, dtype=float)
    y = np.asarray(y, dtype=float)
    if elastic_range is None:
        elastic_range = (0.2 * y.max(), 0.5 * y.max())

    i_peak = int(np.argmax(y))
    idx = [i for i in range(i_peak) if elastic_range[0] < y[i] < elastic_range[1]]
    slope = linregress(x[idx], y[idx]).slope

    i_mid = idx[len(idx) // 2]
    x = x - (x[i_mid] - y[i_mid] / slope)
    x_new = np.concatenate((np.linspace(0.0, x[i_mid], n_ramp), x[i_mid + 1:]))
    y_new = np.concatenate((np.linspace(0.0, y[i_mid], n_ramp), y[i_mid + 1:]))
    return x_new, y_new, slope


def plateau_end(strain, stress, i_ymax, i_u, rise=0.2, ws=0.002, low=0.5, min_len=0.002):
    """
    Index of the last point of the yield plateau, or None if there is no plateau.

    The slope of the engineering curve is computed over a small strain window ws,
    from the upper yield point (i_ymax) until the stress has clearly started to rise.
    Points with a slope well below the average hardening slope belong to the plateau.
    Taking the last of them also covers plateaus that come in several steps. A plateau
    shorter than min_len is ignored.
    """
    e = np.asarray(strain, dtype=float)
    s = np.asarray(stress, dtype=float)
    sy, su = s[i_ymax], s[i_u]
    end = i_ymax + int(np.argmax(s[i_ymax:i_u + 1] > sy + rise * (su - sy)))
    limit = low * (su - sy) / max(e[i_u] - e[i_ymax], 1e-9)

    slope = np.full(end + 1, np.inf)
    for i in range(i_ymax, end + 1):
        k = np.nonzero(np.abs(e - e[i]) <= ws / 2)[0]
        if len(k) >= 3:
            slope[i] = linregress(e[k], s[k]).slope
    flat = np.nonzero(slope[i_ymax:] < limit)[0]
    if len(flat) == 0:
        return None
    last = i_ymax + int(flat[-1])
    return last if e[last] - e[i_ymax] >= min_len else None


def process_coupon(strain_eng, stress_eng, elastic_range=(200.0, 300.0), offset=0.002):
    """
    Characteristic points of a coupon test (first phase of Section 5.1).

    E         slope between the two stresses of elastic_range [MPa]
    sy_max    largest stress before the curve crosses the 0.2 % offset line
    sy_min    lowest stress between sy_max and the peak
    s_L       median stress of the yield plateau (None if there is no plateau)
    su, eps_u peak of the engineering curve, where necking starts

    Stresses and strains are true values. The dictionary also holds the cleaned
    engineering curve, the true curve up to necking, and the engineering strain at
    fracture.
    """
    strain, stress, E = zero_curve(strain_eng, stress_eng, elastic_range)

    i_y = next(i for i, e in enumerate(strain) if e > stress[i] / E + offset)
    i_ymax = int(np.argmax(stress[:i_y]))
    i_u = int(np.argmax(stress))
    i_ymin = i_ymax + int(np.argmin(stress[i_ymax:i_u + 1]))

    stress_true, strain_true = eng_to_true(stress, strain)
    last = plateau_end(strain, stress, i_ymax, i_u)
    s_L = None
    if last is not None:
        stop = int(np.searchsorted(strain, strain[last], side="right"))
        s_L = float(np.median(stress_true[i_ymax:stop]))

    return {
        "E": E,
        "sy_max": stress_true[i_ymax],
        "sy_min": stress_true[i_ymin],
        "s_L": s_L,
        "su": stress_true[i_u],
        "eps_u": strain_true[i_u],
        "strain_eng": strain,
        "stress_eng": stress,
        "strain_true": strain_true[:i_u + 1],
        "stress_true": stress_true[:i_u + 1],
        "fracture_strain_eng": strain[-1],
    }
