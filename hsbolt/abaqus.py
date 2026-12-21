"""
Runs the Abaqus models and reads their results.

Every analysis gets its own folder. The Abaqus script and a file input.json are written
there, then "abaqus cae noGUI=<script> -- input.json" is called. The script builds and runs
the model and leaves the results in output.json. All tables are computed on the Python
side, so the Abaqus scripts only build geometry, mesh, loads and output.

Two environment variables control where and how Abaqus runs:
    HSBOLT_ABAQUS    command to call (default: abaqus)
    HSBOLT_WORKDIR   folder for the analyses (default: ~/hsbolt_runs). Avoid spaces in the
                     path, older Abaqus versions do not accept them.
With HSBOLT_REUSE=1 a finished analysis with exactly the same input is not run again.
"""
import itertools
import json
import os
import shutil
import subprocess
import threading
import time
from pathlib import Path

import numpy as np

from . import material as mt

SCRIPT_DIR = Path(__file__).resolve().parent.parent / "abaqus_scripts"
ABAQUS_CMD = os.environ.get("HSBOLT_ABAQUS", "abaqus")


def default_work_root():
    return Path(os.environ.get("HSBOLT_WORKDIR", Path.home() / "hsbolt_runs"))


def abaqus_job_name(name):
    """Abaqus accepts only letters, digits, '_' and '-' in job names: '1.00mm' becomes '1p00mm'."""
    return "".join(c if c.isalnum() or c in "_-" else "_" for c in name.replace(".", "p"))


def section_area_ratio(inp_file, radius, tol=1e-3):
    """
    Area of the meshed round section divided by the area of the circle.

    Linear elements turn the circle into a polygon. With a coarse mesh the section is
    several percent too small, and so is the force. The number of sides is counted from
    the nodes on the surface; the model may be only a sector of the full section.
    """
    with open(inp_file) as f:
        txt = f.read()
    start = txt.index("*Node\n") + len("*Node\n")
    lines = txt[start:txt.index("*", start)].strip().splitlines()
    xyz = np.array([[float(v) for v in ln.split(",")[1:4]] for ln in lines])
    best = None
    for axis in range(3):                      # the bar axis is the one with most surface nodes
        a, b = [xyz[:, k] for k in range(3) if k != axis]
        r = np.hypot(a, b)
        on = np.abs(r - radius) < tol
        if on.sum() > 2 and (best is None or on.sum() > best[0]):
            best = (on.sum(), np.unique(np.round(np.arctan2(b[on], a[on]), 6)))
    angles = best[1]
    n_full = 2.0 * np.pi / (angles.max() - angles.min()) * (len(angles) - 1)
    return float(n_full / (2.0 * np.pi) * np.sin(2.0 * np.pi / n_full))


# ----------------------------------------------------------------------------
# Running a job
# ----------------------------------------------------------------------------
def stalled(sta_file, n_attempts=20, min_progress=2e-4):
    """
    True if the job hardly advanced in its last n_attempts increments.

    This is typical after fracture: the force drops at constant deformation and Abaqus
    keeps cutting the increment without producing anything new.
    """
    try:
        with open(sta_file) as f:
            rows = [ln.split() for ln in f]
    except OSError:
        return False
    times = [float(r[6]) for r in rows if len(r) >= 9 and r[0].isdigit() and r[1].isdigit()]
    return len(times) >= n_attempts and times[-1] - times[-n_attempts] < min_progress


def run_abaqus(script, model_input, work_root=None, abaqus_cmd=None, stop_stalled=True, stall_attempts=20,
               stop_check=None, check_every=300):
    """
    Run one of the scripts in abaqus_scripts/ and return its output.

    stop_stalled : end the job when it no longer advances, see stalled()
    stop_check   : optional function(work_dir, job), called every check_every seconds. The
                   job is ended when it returns True.

    Results up to the last converged increment are kept in both cases.
    """
    model_input = dict(model_input, job_name=abaqus_job_name(model_input["job_name"]))
    work_dir = Path(work_root or default_work_root()) / model_input["job_name"]

    if os.environ.get("HSBOLT_REUSE") == "1" and (work_dir / "output.json").exists():
        try:
            with open(work_dir / "input.json") as f:
                same = json.load(f) == json.loads(json.dumps(model_input))
        except (OSError, ValueError):
            same = False
        if same:
            print("%s: finished output reused" % model_input["job_name"], flush=True)
            with open(work_dir / "output.json") as f:
                out = json.load(f)
            out.pop("completed", None)
            return out

    # Files of an interrupted job would disturb the new one.
    if work_dir.exists():
        try:
            shutil.rmtree(work_dir)
        except OSError:
            raise RuntimeError("Cannot clean %s: is an Abaqus job still running there?" % work_dir)
    work_dir.mkdir(parents=True)
    if " " in str(work_dir):
        print("Warning: the work folder contains spaces, Abaqus may fail: %s" % work_dir)

    shutil.copy(SCRIPT_DIR / script, work_dir / script)
    with open(work_dir / "input.json", "w") as f:
        json.dump(model_input, f, indent=1)
    output = work_dir / "output.json"

    abaqus = abaqus_cmd or ABAQUS_CMD
    job = model_input["job_name"]
    log_file = work_dir / "cae_log.txt"
    with open(log_file, "w") as log:
        proc = subprocess.Popen("%s cae noGUI=%s -- input.json" % (abaqus, script), cwd=work_dir,
                                shell=True, stdout=log, stderr=subprocess.STDOUT)
        last_check = time.time()
        while proc.poll() is None:
            time.sleep(30)
            reason = None
            if stop_stalled and stalled(work_dir / (job + ".sta"), n_attempts=stall_attempts):
                reason = "no longer advances"
            elif stop_check and time.time() - last_check > check_every:
                last_check = time.time()
                if stop_check(work_dir, job):
                    reason = "has reached failure"
            if reason:
                print("Abaqus job %s %s and is ended." % (job, reason), flush=True)
                subprocess.run("%s terminate job=%s" % (abaqus, job), cwd=work_dir, shell=True,
                               capture_output=True)
                proc.wait()

    if not output.exists():
        with open(log_file) as f:
            log_text = f.read()
        raise RuntimeError("Abaqus did not produce results. Check the files in %s\n%s"
                           % (work_dir, log_text[-3000:]))
    with open(output) as f:
        out = json.load(f)
    if not out.pop("completed", True):
        print("Warning: Abaqus job %s did not complete (see %s): results up to the last converged increment."
              % (model_input["job_name"], work_dir))
    return out


def _as_array(rows):
    """Deleted elements arrive as None and become NaN."""
    return np.array([[np.nan if v is None else v for v in row] for row in rows], dtype=float)


def material_input(mat, damage=False, u_f=0.005, eps_max=3.0):
    """
    Material block of input.json.

    damage : add ductile damage with mat['eps_ref']
    u_f    : plastic displacement over which a damaged element loses its strength,
             0.001 to 0.01 mm (Section 5.2)

    To use another hardening law, put its table [(stress, plastic strain), ...] in
    mat['plastic_table'].
    """
    table = mat["plastic_table"] if "plastic_table" in mat else mt.plastic_table(mat, eps_max=eps_max)
    block = {"E": mat["E"], "nu": 0.3, "plastic_table": table}
    if damage:
        block["damage"] = {"table": mt.ductile_damage_table(mat["eps_ref"]), "u_f": u_f}
    return block


# ----------------------------------------------------------------------------
# Coupon model
# ----------------------------------------------------------------------------
def run_coupon(geometry, mat, mesh_size, max_gauge_strain, job_name, damage=False,
               imperfection=None, increment=0.005, n_cpus=1, u_f=0.005,
               keep_odb=False, save_cae=False, work_root=None, fe_area=False, pre_strain=None,
               strain_tensor=False, stabilize_uniform=None, damage_viscosity=None):
    r"""
    Tensile test on a coupon, 1/8 model (Sections 3.3 and 5.1).

        reduced model                    section at y = 0 (one quarter)
                                          round:  z|             flat:  z|
        y = L_g/2  +----+ <- pulled here          |'-.                    +-------+
                   |    |                         |    '.                 |       | a0/2
                   |    |                         |      \                +-------+--- x
        y = 0      +-)--+ <- weakest section      +-------+--- x            b0/2
                   ^                                d_g/2
                   specimen axis, where fracture starts

    geometry : entry of calibrated.COUPONS or FLAT_COUPONS plus a 'type':
                   'reduced'        round bar, gauge length only
                   'complete'       round bar with transitions and heads
                   'notched'        complete round bar with a V-notch
                   'flat'           flat bar, gauge length only
                   'flat_complete'  flat bar with transitions and grips
    mat      : material dictionary, with 'eps_ref' if damage=True
    max_gauge_strain : engineering strain at which the analysis ends
    imperfection : {'delta', 'L_neck'} for the two reduced types, see
                   calibrated.coupon_imperfection()
    fe_area  : divide the force by the meshed area of a round section instead of the area
               of the circle. Use it in calibrations, otherwise the error of a coarse mesh
               ends up in the control stress.
    pre_strain : strain at the end of the first step, which uses large increments. The
               default is 80 % of the necking strain. Use the yield strain for steels with a
               yield plateau, otherwise there are too few points on the plateau.
    stabilize_uniform : energy fraction for automatic stabilization in the first step only,
               e.g. 2e-4. It helps when a falling yield plateau stops the solver.
    damage_viscosity : small viscosity, e.g. 2e-5, that lets the solver follow the force
               drop after fracture starts
    strain_tensor : flat bars only, also return the plastic strain components ('pe') and the
               deformed section ('section'), see coupon_model.py

    Returns a dictionary of arrays:
        eng_strain, eng_stress    engineering curve of the gauge length
        force, gauge_elongation   force of the full section, elongation of the gauge length
        neck_radius               radius (half-width) of the section at mid-length
        peeq, triax               plastic strain and triaxiality, (frames, elements on the axis)
        axis_y                    position of these elements
    """
    # Notched bars localize much earlier than plain ones, so their first step is shorter.
    top_disp = 1.05 * max_gauge_strain * 0.5 * geometry["L_g"]
    if pre_strain is not None:
        pre_disp = pre_strain * 0.5 * geometry["L_g"]
    elif geometry["type"] == "notched":
        pre_disp = 0.25 * top_disp
    else:
        pre_disp = min(0.8 * np.expm1(mat["eps_u"]) * 0.5 * geometry["L_g"], 0.5 * top_disp)

    model_input = {
        "job_name": job_name,
        "geometry": geometry,
        "material": material_input(mat, damage=damage, u_f=u_f),
        "mesh_size": mesh_size,
        "imperfection": imperfection,
        "top_disp": top_disp,
        "pre_disp": pre_disp,
        "increment": increment,
        "n_cpus": n_cpus,
        "keep_odb": keep_odb,
        "save_cae": save_cae,
        "strain_tensor": strain_tensor,
        "stabilize_uniform": stabilize_uniform,
        "damage_viscosity": damage_viscosity,
    }
    out = run_abaqus("coupon_model.py", model_input, work_root)

    if geometry["type"] in ("flat", "flat_complete"):
        area = geometry["a0"] * geometry["b0"]
    else:
        area = np.pi * geometry["d_g"]**2 / 4.0
        if fe_area:
            work_dir = Path(work_root or default_work_root()) / abaqus_job_name(job_name)
            area *= section_area_ratio(next(work_dir.glob("*.inp")), 0.5 * geometry["d_g"])

    res = {k: np.asarray(out[k], dtype=float)
           for k in ("force", "gauge_elongation", "top_disp", "axis_y", "neck_radius")}
    res["eng_strain"] = res["gauge_elongation"] / geometry["L_g"]
    res["eng_stress"] = res["force"] / area
    res["peeq"] = _as_array(out["peeq"])
    res["triax"] = _as_array(out["triax"])
    if "pe" in out:
        res["pe"] = np.array([[c if c is not None else [np.nan] * 6 for c in frame] for frame in out["pe"]],
                             dtype=float)
        res["section"] = np.asarray(out["section"], dtype=float)
    return res


def coupon_model_runner(geometry, mesh_size, max_gauge_strain, imperfection=None,
                        job_prefix="post_necking", **kwargs):
    """
    Function material -> (engineering strain, engineering stress) for
    calibration.calibrate_post_necking(). Each call gets its own job, so several calls can
    run at the same time.
    """
    counter = itertools.count(1)
    lock = threading.Lock()

    def run(mat):
        with lock:
            n = next(counter)
        res = run_coupon(geometry, mat, mesh_size, max_gauge_strain,
                         job_name="%s_%02d" % (job_prefix, n),
                         imperfection=imperfection, **kwargs)
        return res["eng_strain"], res["eng_stress"]

    return run


# ----------------------------------------------------------------------------
# Bolt model
# ----------------------------------------------------------------------------
def link_input(link):
    """
    Thread link block of input.json (Section 4.2).

        'HV'     Eq. 20, the threads can strip
        'HR'     linear with stiffness link['K']
        'rigid'  practically rigid, to isolate the thread response (Section 5.1)
    """
    if link["type"] == "rigid":
        return {"type": "rigid", "K": 1e9}
    if link["type"] == "HR":
        return {"type": "HR", "K": link["K"]}
    plastic_init, u_fail = mt.connector_damage(link)
    return {"type": "HV", "K": link["K"], "plastic_table": mt.connector_plastic_table(link),
            "damage_initiation": plastic_init, "u_fail": u_fail}


def run_bolt(geometry, mat, link, mesh_size, delta, theta=0.0, load_at="head",
             job_name="bolt", increment=0.01, n_cpus=4, u_f=0.005,
             keep_odb=False, save_cae=False, work_root=None, damage_location=True,
             stabilize=False, stall_attempts=20, zones=None, stop_at_initiation=False, stop_at_drop=False,
             washers=None, damage_viscosity=None):
    """
    Bolt under tension, with or without bending (Sections 4.1 and 6.1).

                 RP head  o    reference point on the bearing face
              +-----------+-----------+
              |          head         |
              +--------+     +--------+
                       |     |   shank
                       |     |
                       |:::::|   threaded part
              +--------+:::::+--------+
              |   nut  |: o :|        |   thread link at mid-height of the nut, between the
              |        |: | :|        |   threaded surface and the bore of the nut
              +--------+:::::+--------+
                 RP nut   o    reference point on the bearing face

    One reference point is fixed. The other one gets the elongation delta [mm] and the
    rotation theta [rad] together, theta = delta / a.

    geometry : entry of calibrated.BOLTS
    mat      : material dictionary, e.g. calibrated.material("10.9", mesh_size)
    link     : calibrated.thread_link(), or {'type': 'rigid'}
    load_at  : 'head' or 'nut'
    zones    : None for the same mesh size everywhere, or a dictionary for the Zonal mesh:
                   coarse_size  mesh size of the non-critical parts [mm]
                   coarse_mat   material for that mesh size
                   shank_fine   fine length of the shank next to the thread, times d_s (0)
                   head_fine    fine length of the shank below the head, times d_s (1)
                   head_in      fine depth into the head, times d_s (0)
               Defaults are given in brackets. The parts are tied to each other.
    stabilize : automatic stabilization, needed to follow the force drop after failure. True
               uses the adaptive scheme of Abaqus. {'magnitude': 2e-4, 'adaptive': None}
               keeps the damping factor constant. Prefer the latter: the adaptive scheme
               can raise the peak force.
    damage_viscosity : small viscosity of the damage, e.g. 1e-4, helps in the same phase
    stall_attempts : increments without progress before the job is ended. Use about 200
               together with stabilize.
    stop_at_initiation, stop_at_drop : end the job at the first damage or shortly after the
               force starts to drop
    washers  : {'d_i', 'd_o', 't'} to add elastic washers below head and nut. The load then
               acts on the washers.

    Returns a dictionary of arrays: deformation, force, rotation, moment, link_force,
    link_elongation and others, plus 'damage' with the location of the first damage.
    """
    if zones:
        zones = dict(zones)
        zones["coarse_material"] = material_input(zones.pop("coarse_mat"), damage=True, u_f=u_f)
    model_input = {
        "job_name": job_name,
        "geometry": geometry,
        "material": material_input(mat, damage=True, u_f=u_f),
        "link": link_input(link),
        "mesh_size": mesh_size,
        "delta": delta,
        "theta": theta,
        "load_at": load_at,
        "increment": increment,
        "n_cpus": n_cpus,
        "keep_odb": keep_odb,
        "save_cae": save_cae,
        "damage_location": damage_location,
        "stabilize": stabilize,
        "zones": zones,
        "washers": washers,
    }
    if damage_viscosity:
        model_input["damage_viscosity"] = damage_viscosity

    check = None
    if stop_at_drop or stop_at_initiation:
        mode = "drop" if stop_at_drop else "initiation"

        def check(work_dir, job):
            return failure_reached(work_dir, job, load_at, link, mode)
    out = run_abaqus("bolt_model.py", model_input, work_root, stall_attempts=stall_attempts, stop_check=check)
    return {k: (v if k in ("damage", "energy") else np.asarray(v, dtype=float)) for k, v in out.items()}


# ----------------------------------------------------------------------------
# Failure of a bolt
# ----------------------------------------------------------------------------
def failure_reached(work_dir, job, load_at, link, mode="initiation"):
    """
    Check a running bolt job, using a copy of its output database.

    mode 'initiation' : True once an element is damaged
    mode 'drop'       : True once the force drop is 0.3 mm old
    The end of an HV thread link counts in both cases. If the database cannot be read yet
    the answer is False.
    """
    odb = Path(work_dir) / (job + ".odb")
    if not odb.exists():
        return False
    tmp = Path(work_dir) / "_status"
    try:
        tmp.mkdir(exist_ok=True)
        shutil.copy(odb, tmp / "s.odb")
        shutil.copy(SCRIPT_DIR / "odb_status.py", tmp / "odb_status.py")
        subprocess.run("%s python odb_status.py s.odb %s s.json" % (ABAQUS_CMD, load_at), cwd=tmp, shell=True,
                       capture_output=True, timeout=900)
        with open(tmp / "s.json") as f:
            r = json.load(f)
        (tmp / "s.json").unlink()
    except Exception:
        return False
    if mode == "initiation" and r.get("init_frame") is not None:
        return True
    if mode == "drop":
        start, _ = drop_start(r["deformation"], r["force"])
        if start is not None and r["deformation"][-1] > start + 0.3:
            return True
    Delta_f = link.get("Delta_f")
    return bool(Delta_f and r["link_elongation"] and max(r["link_elongation"]) >= 0.999 * Delta_f)


def drop_start(d, F, window=1.0, gap=0.2, tol=0.01):
    """
    Start of the force drop.

    While the bolt necks, the force falls almost along a straight line. The drop starts
    where the force leaves this line by more than tol times the peak. The line is fitted to
    the last `window` mm, leaving out the `gap` mm just before the point.

    Returns the deformation and the index of the last point on the line, or (None, None).
    """
    d, F = np.asarray(d, float), np.asarray(F, float)
    i = int(np.argmax(F))
    for j in range(i + 1, len(F)):
        sel = (d >= d[j] - gap - window) & (d <= d[j] - gap) & (np.arange(len(d)) > i)
        if sel.sum() < 3:
            continue
        a, b = np.polyfit(d[sel], F[sel], 1)
        if F[j] < a * d[j] + b - tol * F[i]:
            k = max(j - 1, i)
            return float(d[k]), k
    return None, None


def failure_point(res, link, drop_rate=2.0):
    """
    Deformation at the first sudden force drop after the peak.

    A drop is sudden if the force falls much faster (drop_rate times) than the initial
    stiffness; necking and thread softening are far slower than that. Without such a drop
    the last point of the analysis is returned.

    Returns the deformation, 'stripping' or 'fracture', and True if a drop was found.
    """
    d, F = np.asarray(res["deformation"], float), np.asarray(res["force"], float)
    i = int(np.argmax(F))
    j50 = int(np.argmax(F >= 0.5 * F[i]))
    k = F[j50] / max(d[j50], 1e-12)
    delta_f, found = d[-1], False
    for j in range(i + 1, len(F)):
        dF, dd = F[j] - F[j - 1], d[j] - d[j - 1]
        if dF < -0.005 * F[i] and -dF > drop_rate * k * max(dd, 0.0):
            delta_f, found = d[j - 1], True
            break
    Delta_u = link.get("Delta_u")
    stripping = Delta_u is not None and res["link_elongation"].max() > Delta_u
    return float(delta_f), "stripping" if stripping else "fracture", found


def failure_initiation(res, link):
    """
    First failure of a bolt: damage in an element of the bolt ('fracture') or the end of the
    thread link ('stripping'), whichever comes first.

    Returns the deformation [mm], the mode ('none' if nothing failed) and, for fracture, the
    position (x, y, z) of the damaged element. y runs along the bolt from its lower end.
    """
    d = np.asarray(res["deformation"], float)
    candidates = []
    damage = res.get("damage") or {}
    if damage.get("init_deformation") is not None:
        candidates.append((float(damage["init_deformation"]), "fracture", damage.get("init_at")))
    Delta_f = link.get("Delta_f")
    u = np.asarray(res["link_elongation"], float)
    if Delta_f is not None and u.max() >= Delta_f:
        j = int(np.argmax(u >= Delta_f))
        if j == 0:
            candidates.append((float(d[0]), "stripping", None))
        else:
            w = (Delta_f - u[j - 1]) / max(u[j] - u[j - 1], 1e-12)
            candidates.append((float(d[j - 1] + w * (d[j] - d[j - 1])), "stripping", None))
    if not candidates:
        return float(d[-1]), "none", None
    return min(candidates, key=lambda c: c[0])
