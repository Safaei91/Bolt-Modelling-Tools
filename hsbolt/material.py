"""
Constitutive laws and the tables that Abaqus needs.

A steel is a plain dictionary with the symbols of the paper:

    E                Young's modulus
    sy_max           yield stress (sigma_y, upper yield point)
    sy_min           representative stress of the yield plateau (sigma_yp)
    eps_yp           strain at the end of the plateau
    su, eps_u        true stress and strain at the onset of necking
    sc, eps_c        control point of the post-necking branch
    b1, b2, n2       shape of the plateau and hardening branches
                     (b3 is not needed, it follows from the Considere criterion)

The thread link is also a dictionary (Eq. 20, Table 4):

    K                elastic stiffness
    Fy               force at the end of the elastic branch
    Fu, Delta_u      peak force and its deformation
    Ff, Delta_f      force and deformation at which the threads fail
    b1, b2, n2       shape of the hardening and softening branches

Units are N, mm and MPa.
"""
import numpy as np
from scipy.optimize import brentq
from scipy.special import lambertw

# Eq. 6 is not defined for b = 0, so this value is used for a straight line.
B_MIN = 1e-3

# After Delta_f the thread force drops to zero over this fraction of Delta_f (Section 4.2).
THREAD_FAILURE_RATIO = 0.01


# ----------------------------------------------------------------------------
# Basic relations
# ----------------------------------------------------------------------------
def eng_to_true(stress_eng, strain_eng):
    """Eq. 1 and 2: engineering to true stress and strain, valid up to necking only."""
    stress_eng = np.asarray(stress_eng, dtype=float)
    strain_eng = np.asarray(strain_eng, dtype=float)
    stress_true = stress_eng * (1.0 + strain_eng)
    strain_true = np.log(1.0 + strain_eng)
    return stress_true, strain_true


def saturating_curve(x, x_i, x_j, y_i, y_j, b, n=1.0):
    """
    Eq. 6: smooth curve from (x_i, y_i) to (x_j, y_j).

        y                                       b sets the curvature:
     y_j|- - - - - - - - - - - - - - o            small b: almost a straight line
        |                     __..--'             large b: steep start, then flat
        |              __..--'  /
        |        _..--'      /    small b       n shapes the start:
        |    _.-'         /                       n < 1: very steep
        |  .'          /                          n = 1: finite slope
     y_i|-o------------------------------- x      n > 1: starts flat
         x_i                         x_j

    The curve always passes through both points. It can also go down (y_j < y_i).
    """
    x = np.asarray(x, dtype=float)
    b = max(b, B_MIN)
    t = np.clip(x - x_i, 0.0, None)
    return y_i + (y_j - y_i) * np.expm1(-b * t**n) / np.expm1(-b * (x_j - x_i)**n)


def curve_slope(x, x_i, x_j, y_i, y_j, b, n=1.0):
    """Eq. 7: first derivative of Eq. 6."""
    b = max(b, B_MIN)
    t = np.clip(np.asarray(x, dtype=float) - x_i, 1e-12, None)
    return -b * n * (y_j - y_i) * t**(n - 1.0) * np.exp(-b * t**n) / np.expm1(-b * (x_j - x_i)**n)


def initial_slope(x_i, x_j, y_i, y_j, b):
    """Slope of Eq. 6 at its first point for n = 1."""
    return -b * (y_j - y_i) / np.expm1(-b * (x_j - x_i))


# ----------------------------------------------------------------------------
# Considere criterion: the slope at necking equals the true stress (Eq. 3)
# ----------------------------------------------------------------------------
def considere_b2(su, sy_min, eps_u, eps_yp, n2):
    """
    Eq. 9: b2 for which the hardening branch reaches necking with the slope su.

    Returns None when no such curve exists, i.e. when n2 is too small and the
    branch is always flatter than su at its end.
    """
    L, D = eps_u - eps_yp, su - sy_min
    if L <= 0.0 or D <= 0.0:
        return None
    kappa = su * L / (n2 * D)
    if not 0.0 < kappa < 1.0:
        return None
    z = float(np.real(-kappa - lambertw(-kappa * np.exp(-kappa), -1)))
    return max(z / L**n2, B_MIN)


def considere_b(su, eps_u, sc, eps_c):
    """
    Eq. 10: b3 for which the post-necking branch leaves the necking point with
    the slope su.

    The equation is solved numerically, which gives the same result as the closed
    form with the Lambert function but causes no trouble near the limits. The control
    stress must be larger than su (no hardening) and smaller than
    su + su (eps_c - eps_u) (linear hardening).
    """
    d_sigma = sc - su
    d_eps = eps_c - eps_u
    sc_linear = su + su * d_eps

    if d_eps <= 0.0:
        raise ValueError("The control strain eps_c must be larger than eps_u.")
    if d_sigma <= 0.0:
        raise ValueError("The control stress sc must be larger than su "
                         "(sc = %.2f, su = %.2f)." % (sc, su))
    if sc >= sc_linear * (1.0 - 1e-9):
        return B_MIN                      # linear hardening

    def slope_error(b):
        return initial_slope(eps_u, eps_c, su, sc, b) - su

    # The error grows with b and is negative for b close to zero.
    b_high = 1.0
    while slope_error(b_high) < 0.0:
        b_high *= 2.0
    return max(brentq(slope_error, 1e-12, b_high), B_MIN)


def control_stress_bounds(su, eps_u, eps_c):
    """Lowest and highest possible control stress for a given control strain (Section 5.1)."""
    return su, su + su * (eps_c - eps_u)


def equivalent_control_stress(su, eps_u, sc, eps_c, eps_c_new):
    """
    Move the control point along the same curve.

    Because of the Considere criterion the post-necking branch depends on b3 only,
    so any point of the curve can serve as control point. This returns the control
    stress that belongs to another control strain eps_c_new.
    """
    b3 = considere_b(su, eps_u, sc, eps_c)
    return su + su / b3 * (1.0 - np.exp(-b3 * (eps_c_new - eps_u)))


# ----------------------------------------------------------------------------
# Equivalent stress-strain law of the steel
# ----------------------------------------------------------------------------
def yield_strain(mat):
    return mat["sy_max"] / mat["E"]


def equivalent_stress(strain, mat):
    """
    Eq. 8: equivalent (von Mises) stress for a given equivalent strain.

        eps <= eps_y               elastic
        eps_y  < eps <= eps_yp     yield plateau
        eps_yp < eps <= eps_u      strain hardening
        eps_u  < eps               post-necking, towards the control point (eps_c, sc)

    A steel without a plateau has eps_yp = eps_y. If the material has no control
    point yet, the values beyond necking are NaN.
    """
    eps = np.atleast_1d(np.asarray(strain, dtype=float))
    stress = np.full_like(eps, np.nan)

    E = mat["E"]
    eps_y = yield_strain(mat)
    eps_yp = max(mat["eps_yp"], eps_y)
    eps_u = mat["eps_u"]

    m = eps <= eps_y
    stress[m] = E * eps[m]

    m = (eps > eps_y) & (eps <= eps_yp)
    if np.any(m):
        stress[m] = saturating_curve(eps[m], eps_y, eps_yp, mat["sy_max"], mat["sy_min"], mat.get("b1", 1.0))

    m = (eps > eps_yp) & (eps <= eps_u)
    stress[m] = saturating_curve(eps[m], eps_yp, eps_u, mat["sy_min"], mat["su"],
                                 mat["b2"], mat.get("n2", 1.0))

    m = eps > eps_u
    if np.any(m) and "sc" in mat and "eps_c" in mat:
        b3 = considere_b(mat["su"], eps_u, mat["sc"], mat["eps_c"])
        stress[m] = saturating_curve(eps[m], eps_u, mat["eps_c"], mat["su"], mat["sc"], b3)

    return stress if np.ndim(strain) else stress[0]


def plastic_table(mat, eps_max=3.0, n_pre=100, n_post=200):
    """
    Abaqus plasticity table [(yield stress, plastic strain), ...] from Eq. 8.

    eps_max must be larger than any strain expected in the model, because Abaqus
    keeps the stress constant after the last point.
    """
    eps_y = yield_strain(mat)
    strain_pre = np.linspace(eps_y, mat["eps_u"], n_pre)
    # more points right after necking, where the curve bends the most
    strain_post = mat["eps_u"] + (eps_max - mat["eps_u"]) * np.linspace(0.0, 1.0, n_post)[1:]**2
    strain = np.concatenate((strain_pre, strain_post))

    stress = equivalent_stress(strain, mat)
    plastic_strain = strain - stress / mat["E"]
    plastic_strain[0] = 0.0
    return [[float(s), float(p)] for s, p in zip(stress, plastic_strain)]


def ductile_damage_table(eps_ref, n_points=50, triax_range=(-1.0 / 3.0, 2.0)):
    """
    Abaqus table for ductile damage initiation from Eq. 15:
    [(plastic strain at fracture, triaxiality, strain rate), ...].
    """
    triax = np.linspace(triax_range[0], triax_range[1], n_points)
    eps_f = eps_ref * np.exp(-1.5 * triax)
    return [[float(e), float(t), 0.0] for e, t in zip(eps_f, triax)]


# ----------------------------------------------------------------------------
# Force-deformation law of the threads
# ----------------------------------------------------------------------------
def check_thread(thread):
    """Stop with a clear message if the thread parameters do not fit together."""
    Delta_y = thread["Fy"] / thread["K"]
    if not Delta_y < thread["Delta_u"] < thread["Delta_f"]:
        raise ValueError("Thread parameters must satisfy Fy/K < Delta_u < Delta_f "
                         "(%.3f, %.3f, %.3f)." % (Delta_y, thread["Delta_u"], thread["Delta_f"]))
    if not thread["Fy"] < thread["Fu"]:
        raise ValueError("Thread parameters must satisfy Fy < Fu.")


def thread_force(disp, thread, include_damage=False):
    """
    Eq. 20: force carried by the threads for a given deformation.

        Delta <= Delta_y              linear, Delta_y = Fy / K
        Delta_y < Delta <= Delta_u    hardening up to the peak (b1)
        Delta_u < Delta <= Delta_f    softening while the threads strip (b2, n2)

    include_damage=True adds the final drop to zero, as the Abaqus connector does.
    Otherwise the values beyond Delta_f are NaN.
    """
    d = np.atleast_1d(np.asarray(disp, dtype=float))
    F = np.zeros_like(d)
    K, Fy, Fu, Du, Ff, Df = (thread[k] for k in ("K", "Fy", "Fu", "Delta_u", "Ff", "Delta_f"))
    Dy = Fy / K

    m = d <= Dy
    F[m] = K * d[m]

    m = (d > Dy) & (d <= Du)
    F[m] = saturating_curve(d[m], Dy, Du, Fy, Fu, thread["b1"])

    # The softening branch is Eq. 6 written backwards, from the failure point to the peak.
    m = (d > Du) & (d <= Df)
    F[m] = saturating_curve(Df - d[m], 0.0, Df - Du, Ff, Fu, thread["b2"], thread.get("n2", 1.0))

    m = d > Df
    if include_damage:
        d_fail = THREAD_FAILURE_RATIO * Df
        F[m] = np.clip(Ff * (1.0 - (d[m] - Df) / d_fail), 0.0, None)
    else:
        F[m] = np.nan

    return F if np.ndim(disp) else F[0]


def connector_plastic_table(thread, n_points=100):
    """Abaqus connector plasticity table [(force, plastic deformation), ...] from Eq. 20."""
    check_thread(thread)
    Delta_y = thread["Fy"] / thread["K"]
    disp = np.linspace(Delta_y, thread["Delta_f"], n_points)
    force = thread_force(disp, thread)
    plastic = disp - force / thread["K"]
    plastic[0] = 0.0
    return [[float(f), float(p)] for f, p in zip(force, plastic)]


def connector_damage(thread):
    """Plastic deformation at which the connector starts to fail, and the length of the final drop."""
    plastic_at_initiation = thread["Delta_f"] - thread["Ff"] / thread["K"]
    return plastic_at_initiation, THREAD_FAILURE_RATIO * thread["Delta_f"]
