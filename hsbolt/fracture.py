"""
Ductile fracture (Sections 3.4 to 3.6).

Fracture starts when the damage index of Eq. 16 reaches one. The only parameter is
the reference strain eps_ref of the fracture locus (Eq. 15). It can be found in two
ways:

    exact        from the stress and strain history of the critical element of a
                 finite element model, exact_reference_strain()
    approximate  by hand from the tensile test and the size of the fractured
                 section, reference_strain_approx()
"""
import numpy as np

SQRT2 = np.sqrt(2.0)

# Slope k of the relation r/R = k (eps - eps_u) after necking, Eq. 17
K_ROUND = 1.1          # round bars (Le Roy et al.)
K_FLAT = 0.6           # flat bars


# ----------------------------------------------------------------------------
# Triaxiality
# ----------------------------------------------------------------------------
def triaxiality_bridgman(r, R):
    """Eq. 12: triaxiality at the center of a neck of radius r and curvature radius R."""
    return 1.0 / 3.0 + SQRT2 * np.log(1.0 + r / (2.0 * R))


def triaxiality_after_necking(strain, eps_u, k=K_ROUND):
    """Eq. 17: triaxiality at the center of the neck for a given equivalent strain (1/3 up to necking)."""
    strain = np.asarray(strain, dtype=float)
    post = np.clip(strain - eps_u, 0.0, None)
    return 1.0 / 3.0 + SQRT2 * np.log(1.0 + 0.5 * k * post)


# ----------------------------------------------------------------------------
# Fracture locus and damage
# ----------------------------------------------------------------------------
def fracture_locus(triax, eps_ref):
    """Eq. 15: plastic strain at fracture under constant triaxiality."""
    return eps_ref * np.exp(-1.5 * np.asarray(triax, dtype=float))


def damage_index(peeq, triax, eps_ref):
    """Eq. 16: damage index along a history of plastic strain and triaxiality."""
    peeq = np.asarray(peeq, dtype=float)
    triax = np.asarray(triax, dtype=float)
    t_mid = 0.5 * (triax[:-1] + triax[1:])
    increments = np.diff(peeq) / np.exp(-1.5 * t_mid)
    return np.concatenate(([0.0], np.cumsum(increments))) / eps_ref


def reference_strain_from_history(peeq, triax):
    """Reference strain for which the damage index is exactly one at the end of the history."""
    return float(damage_index(peeq, triax, eps_ref=1.0)[-1])


# ----------------------------------------------------------------------------
# Exact approach (Section 3.5)
# ----------------------------------------------------------------------------
def exact_reference_strain(gauge_disp, peeq, triax, target_disp):
    """
    Reference strain from a coupon analysis without damage.

    gauge_disp  : (n_frames,) elongation of the gauge length
    peeq, triax : (n_frames, n_elements) histories of the candidate elements,
                  here the elements along the specimen axis
    target_disp : elongation of the gauge length at fracture in the test

    The critical element is the one with the largest plastic strain when the model
    reaches the elongation at which the test specimen broke. Its history up to that
    point must give a damage index of one.
    """
    gauge_disp = np.asarray(gauge_disp, dtype=float)
    peeq = np.asarray(peeq, dtype=float)
    triax = np.asarray(triax, dtype=float)

    reached = np.nonzero(gauge_disp >= target_disp)[0]
    if len(reached) == 0:
        raise ValueError("The analysis does not reach the fracture elongation of the test "
                         "(max %.4f < %.4f)." % (gauge_disp.max(), target_disp))
    frame = int(reached[0])
    element = int(np.nanargmax(peeq[frame]))

    peeq_hist = peeq[:frame + 1, element]
    triax_hist = triax[:frame + 1, element]
    return {
        "eps_ref": reference_strain_from_history(peeq_hist, triax_hist),
        "frame": frame,
        "element": element,
        "peeq": peeq_hist,
        "triax": triax_hist,
    }


# ----------------------------------------------------------------------------
# Approximate approach (Section 3.6)
# ----------------------------------------------------------------------------
def fracture_strain_round(d0, df):
    """Eq. 19 for round bars (alpha = 1): fracture strain from the initial and final diameter."""
    return 2.0 * np.log(d0 / df)


def fracture_strain_flat(area_ratio, d_min, d_max):
    """
    Eq. 19 for flat bars: eps_f = alpha ln(A0 / Af), alpha = 1.06 + 0.12 d_max / d_min.

    area_ratio is A0 / Af, with Af from the width and thickness of the broken
    section. The strain is not uniform over a flat section; alpha converts the
    average value into the one at the center, where fracture starts.
    """
    alpha = 1.06 + 0.12 * np.asarray(d_max, dtype=float) / d_min
    return alpha * np.log(area_ratio)


def reference_strain_approx(su, E, eps_u, eps_f, k=K_ROUND):
    """
    Eq. 18: reference strain without a finite element model.

    Up to necking the triaxiality is 1/3 and the plastic strain is eps_u - su/E.
    After necking the stress-strain curve is taken as flat, so that plastic and
    total strain grow together, and the triaxiality follows Eq. 17. The damage
    integral then has a closed form:

        eps_ref = 1.65 (eps_u - su/E) + 1.06/k [(1 + k/2 (eps_f - eps_u))^3.12 - 1]

    The function uses the unrounded coefficients. Take k = K_ROUND or K_FLAT.
    """
    c = 0.5 * k
    a = 1.0 + 1.5 * SQRT2
    pre_necking = eps_u - su / E
    post_necking = ((1.0 + c * (eps_f - eps_u))**a - 1.0) / (c * a)
    return float(np.sqrt(np.e) * (pre_necking + post_necking))
