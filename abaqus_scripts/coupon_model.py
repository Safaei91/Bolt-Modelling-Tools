# -*- coding: utf-8 -*-
"""
Abaqus/CAE script: tensile coupon (Sections 3.3 and 5.1 to 5.3).

Called by hsbolt.abaqus.run_coupon(), which writes input.json and reads output.json.
It is not meant to be run by hand.

One eighth of the specimen is modeled: a quarter of the section and half of the length.
The global Y axis is the specimen axis and y = 0 is mid-length. The planes x = 0, y = 0
and z = 0 are symmetry planes. The top face is pulled.

Specimen types (input['geometry']['type']):
    'reduced'        round bar, gauge length only, with the imperfection of Eq. 11
    'complete'       round bar with parallel length, transition and head
    'notched'        complete round bar with a V-notch at mid-length
    'flat'           flat bar, gauge length only, width b0 along x, thickness a0 along z
    'flat_complete'  flat bar with parallel length, transition and grip

Works with Python 2.7 (Abaqus up to 2023) and Python 3 (from Abaqus 2024).
"""
from __future__ import print_function, division

import json
import math
import os
import sys

from abaqus import mdb
from abaqusConstants import *
from caeModules import *          # part, material, step, load, mesh, job, ...
import mesh
import regionToolset
from odbAccess import openOdb

try:                                    # abaqusConstants hides sum(), max() and min()
    from builtins import sum, max, min  # Python 3
except ImportError:
    from __builtin__ import sum, max, min  # Python 2


def job_completed(job):
    """Look for the final message in the status file; the job object is not updated in noGUI mode."""
    try:
        with open(job + '.sta') as f:
            return 'COMPLETED SUCCESSFULLY' in f.read()
    except IOError:
        return False


TOL = 1e-4
BIG = 1e3
MODEL = 'Model-1'


# ----------------------------------------------------------------------------
# Geometry
# ----------------------------------------------------------------------------
def v_notch(rg, rc, yc, Rn):
    """
    V-notch with a rounded root. The straight flanks start on the surface at (rg, +-yc) and
    are tangent to a circle of radius Rn, whose lowest point is at the radius rc.
    Returns the lowest point and the tangent point of the upper flank.
    """
    def gap(x0):   # distance from the circle center to the flank, minus Rn
        return (rc + Rn - x0) * yc / math.hypot(rg - x0, yc) - Rn

    lo, hi = rc - 100.0, rc          # bisection
    for _ in range(200):
        mid = 0.5 * (lo + hi)
        if gap(mid) > 0.0:
            lo = mid
        else:
            hi = mid
    x0 = 0.5 * (lo + hi)
    length = math.hypot(rg - x0, yc)
    ux, uy = (rg - x0) / length, yc / length
    t = (rc + Rn - x0) * ux
    return (rc, 0.0), (x0 + t * ux, t * uy)


def profile(g):
    """
    Half of the longitudinal profile, x = radius and y = axis. Returns the lines and arcs,
    the top coordinate, and the heights at which the part is cut for meshing.
    """
    rg = 0.5 * g['d_g']
    y_gauge = 0.5 * g['L_g']

    if g['type'] == 'reduced':
        top = y_gauge
        segments = [('line', (0.0, 0.0), (rg, 0.0)),
                    ('line', (rg, 0.0), (rg, top)),
                    ('line', (rg, top), (0.0, top))]
        levels = []
    else:
        rw = 0.5 * g['W']
        R = g['R_f']
        yp = 0.5 * g['L_p']
        if R is None or R < rw - rg:
            raise ValueError('R_f must be given and be >= (W - d_g) / 2.')
        yf = yp + math.sqrt(R**2 - (R - (rw - rg))**2)
        top = yf + g['L_h']
        levels = [y_gauge, yp, yf]

        segments = []
        if g['type'] == 'notched':
            yc = 0.5 * g['L_c']
            root, tangent = v_notch(rg, 0.5 * g['d_c'], yc, g['R_n'])
            segments += [('line', (0.0, 0.0), root),
                         ('arc', (root[0] + g['R_n'], 0.0), root, tangent),
                         ('line', tangent, (rg, yc))]
            start = (rg, yc)
            levels.append(yc)
        else:
            segments.append(('line', (0.0, 0.0), (rg, 0.0)))
            start = (rg, 0.0)

        segments += [('line', start, (rg, yp)),
                     ('arc', (rg + R, yp), (rg, yp), (rw, yf)),
                     ('line', (rw, yf), (rw, top)),
                     ('line', (rw, top), (0.0, top))]

    segments.append(('line', (0.0, top), (0.0, 0.0)))
    levels = sorted(set(round(y, 6) for y in levels if TOL < y < top - TOL))
    return segments, top, levels


def build_flat_part(model, g):
    """Gauge length of a flat bar."""
    top = 0.5 * g['L_g']
    s = model.ConstrainedSketch(name='profile', sheetSize=4.0 * top)
    s.rectangle(point1=(0.0, 0.0), point2=(0.5 * g['b0'], top))
    p = model.Part(name='COUPON', dimensionality=THREE_D, type=DEFORMABLE_BODY)
    p.BaseSolidExtrude(sketch=s, depth=0.5 * g['a0'])
    del model.sketches['profile']
    return p, top


def build_flat_complete_part(model, g):
    """
    Complete flat bar: half-width profile in the x-y plane, extruded over half the thickness.

        y ^
      top +------+          clamp edge
          | head |  W/2
       yf +.     |
          | '.   |          transition radius R_f
       yp +  '---+
          |      |          parallel length
          |      |          the neck forms at y = 0 by itself
        0 +------+--> x
            b0/2
    """
    rg, rw, R = 0.5 * g['b0'], 0.5 * g['W'], g['R_f']
    yp = 0.5 * g['L_p']
    step = rw - rg
    if 0.9 * R <= step < R + 1.0:
        # A step close to R_f would leave very thin elements at the grip edge. A quarter
        # circle that fits the step exactly avoids them.
        R = step
    segments = [('line', (0.0, 0.0), (rg, 0.0)), ('line', (rg, 0.0), (rg, yp))]
    if step < R:
        yf = yp + math.sqrt(R**2 - (R - step)**2)
        segments.append(('arc', (rg + R, yp), (rg, yp), (rw, yf)))
    else:
        yf = yp + R
        segments.append(('arc', (rg + R, yp), (rg, yp), (rg + R, yf)))
        if rw - (rg + R) > TOL:
            segments.append(('line', (rg + R, yf), (rw, yf)))
    top = g['y_top'] if g.get('y_top') else yf + g['L_h']
    segments += [('line', (rw, yf), (rw, top)), ('line', (rw, top), (0.0, top)),
                 ('line', (0.0, top), (0.0, 0.0))]
    # No cut at the end of the transition: the arc meets that plane tangentially, and the sharp
    # corner would distort the elements.
    cuts = (0.5 * g['L_g'], yp) + ((g['y_fine'],) if g.get('y_fine') else ())
    levels = sorted(set(round(y, 6) for y in cuts))
    s = model.ConstrainedSketch(name='profile', sheetSize=4.0 * top)
    for seg in segments:
        if seg[0] == 'line':
            s.Line(point1=seg[1], point2=seg[2])
        else:
            s.ArcByCenterEnds(center=seg[1], point1=seg[2], point2=seg[3], direction=CLOCKWISE)
    p = model.Part(name='COUPON', dimensionality=THREE_D, type=DEFORMABLE_BODY)
    p.BaseSolidExtrude(sketch=s, depth=0.5 * g['a0'])
    del model.sketches['profile']
    r_in = 0.05 * g['b0']
    for y in levels:
        datum = p.DatumPlaneByPrincipalPlane(principalPlane=XZPLANE, offset=y)
        cell = p.cells.findAt(((r_in, y, r_in),))
        p.PartitionCellByDatumPlane(cells=cell, datumPlane=p.datums[datum.id])
    return p, top


def build_part(model, g):
    if g['type'] == 'flat':
        return build_flat_part(model, g)
    if g['type'] == 'flat_complete':
        return build_flat_complete_part(model, g)
    segments, top, levels = profile(g)

    s = model.ConstrainedSketch(name='profile', sheetSize=4.0 * top)
    s.ConstructionLine(point1=(0.0, -2.0 * top), point2=(0.0, 2.0 * top))
    for seg in segments:
        if seg[0] == 'line':
            s.Line(point1=seg[1], point2=seg[2])
        else:
            s.ArcByCenterEnds(center=seg[1], point1=seg[2], point2=seg[3], direction=CLOCKWISE)

    p = model.Part(name='COUPON', dimensionality=THREE_D, type=DEFORMABLE_BODY)
    p.BaseSolidRevolve(sketch=s, angle=90.0, flipRevolveDirection=OFF)
    del model.sketches['profile']

    # Abaqus may put the quarter on the +z or on the -z side.
    z_sign = 1.0 if max(v.pointOn[0][2] for v in p.vertices) > TOL else -1.0
    r_in = 0.05 * g.get('d_c', g['d_g'])
    for y in levels:
        datum = p.DatumPlaneByPrincipalPlane(principalPlane=XZPLANE, offset=y)
        cell = p.cells.findAt(((r_in, y, z_sign * r_in),))
        p.PartitionCellByDatumPlane(cells=cell, datumPlane=p.datums[datum.id])
    return p, top


# ----------------------------------------------------------------------------
# Material
# ----------------------------------------------------------------------------
def build_material(model, m, part):
    mat = model.Material(name='STEEL')
    mat.Density(table=((7.85e-09,),))
    mat.Elastic(table=((m['E'], m.get('nu', 0.3)),))
    mat.Plastic(table=tuple(tuple(row) for row in m['plastic_table']))
    if m.get('damage'):
        mat.DuctileDamageInitiation(table=tuple(tuple(row) for row in m['damage']['table']))
        mat.ductileDamageInitiation.DamageEvolution(type=DISPLACEMENT, softening=LINEAR,
                                                    table=((m['damage']['u_f'],),))
    model.HomogeneousSolidSection(name='SECTION', material='STEEL', thickness=None)
    part.SectionAssignment(region=regionToolset.Region(cells=part.cells), sectionName='SECTION')


# ----------------------------------------------------------------------------
# Mesh, imperfection and sets
# ----------------------------------------------------------------------------
def build_mesh(assembly, inst, size, damage, through_thickness=False, y_fine=None, coarse=None, viscosity=None):
    """
    Mesh of C3D8R elements of the given size.

    For the complete flat bar, y_fine and coarse stretch the elements along the axis above
    y_fine, away from the neck. Width and thickness keep the fine size everywhere, so that no
    transition is needed inside a section.
    """
    assembly.seedPartInstance(regions=(inst,), size=size, deviationFactor=0.1, minSizeFactor=0.1)
    if y_fine and coarse and coarse > size:
        for i in range(len(inst.edges)):
            v = inst.edges[i].getVertices()
            a, b = inst.vertices[v[0]].pointOn[0], inst.vertices[v[-1]].pointOn[0]
            along_y = abs(a[0] - b[0]) < TOL and abs(a[2] - b[2]) < TOL and abs(a[1] - b[1]) > TOL
            if along_y and min(a[1], b[1]) > y_fine - TOL:
                assembly.seedEdgeBySize(edges=inst.edges[i:i + 1], size=coarse, deviationFactor=0.1,
                                        constraint=FINER)
    assembly.setMeshControls(regions=inst.cells, elemShape=HEX, technique=SWEEP,
                             algorithm=ADVANCING_FRONT)
    if through_thickness:
        sweep_through_thickness(assembly, inst)
        structured_boxes(assembly, inst)
    else:
        sweep_along_axis(assembly, inst)
    assembly.setElementType(regions=(inst.cells,), elemTypes=(
        mesh.ElemType(elemCode=C3D8R, elemLibrary=STANDARD, kinematicSplit=AVERAGE_STRAIN,
                      hourglassControl=DEFAULT, elemDeletion=ON if damage else OFF,
                      maxDegradation=0.99, **({'viscosity': viscosity} if viscosity else {})),
        mesh.ElemType(elemCode=C3D6, elemLibrary=STANDARD),
        mesh.ElemType(elemCode=C3D4, elemLibrary=STANDARD)))
    assembly.generateMesh(regions=(inst,))


def sweep_along_axis(assembly, inst):
    """Sweep the cells along the specimen axis. This gives hexahedra at the axis, where fracture starts."""
    for cell in inst.cells:
        for i in cell.getEdges():
            x, y, z = inst.edges[i].pointOn[0]
            if abs(x) < TOL and abs(z) < TOL:
                assembly.setSweepPath(region=cell, edge=inst.edges[i], sense=FORWARD)
                break


def sweep_through_thickness(assembly, inst):
    """Complete flat bar: sweep the cells along the thickness."""
    for cell in inst.cells:
        for i in cell.getEdges():
            v = inst.edges[i].getVertices()
            a, b = inst.vertices[v[0]].pointOn[0], inst.vertices[v[-1]].pointOn[0]
            if abs(a[0] - b[0]) < TOL and abs(a[1] - b[1]) < TOL:
                assembly.setSweepPath(region=cell, edge=inst.edges[i], sense=FORWARD)
                break


def structured_boxes(assembly, inst):
    """Complete flat bar: structured mesh in every cell without an arc."""
    for n in range(len(inst.cells)):
        cell = inst.cells[n]
        has_arc = False
        for i in cell.getEdges():
            try:
                inst.edges[i].getRadius()
                has_arc = True
                break
            except Exception:
                pass
        if not has_arc:
            assembly.setMeshControls(regions=inst.cells[n:n + 1], elemShape=HEX, technique=STRUCTURED)


def apply_imperfection(assembly, inst, d_g, delta, L_neck):
    """Eq. 11: move the nodes towards the axis, in proportion to the reduced radius at their height."""
    rg = 0.5 * d_g
    nodes = [(n.label, n.coordinates) for n in inst.nodes]
    for label, (x, y, z) in nodes:
        if math.hypot(x, z) < TOL:
            continue
        s = min(abs(y) / L_neck, 0.5)
        scale = (6.0 * delta * s**2 - 8.0 * delta * s**3 + rg) / rg
        assembly.editNode(nodes=inst.nodes.sequenceFromLabels((label,)),
                          coordinate1=x * scale, coordinate3=z * scale)
    print('Imperfection applied: delta = %.5f mm, L_neck = %.2f mm' % (delta, L_neck))


def make_sets(assembly, inst, top, y_gauge, r_center):
    faces = inst.faces
    # node on the surface at mid-length, gives the size of the neck
    assembly.Set(name='NECK', nodes=inst.nodes.getByBoundingBox(
        r_center - TOL, -TOL, -TOL, r_center + TOL, TOL, TOL))
    assembly.Set(name='BASE', faces=faces.getByBoundingBox(-BIG, -TOL, -BIG, BIG, TOL, BIG))
    assembly.Set(name='TOP', faces=faces.getByBoundingBox(-BIG, top - TOL, -BIG, BIG, top + TOL, BIG))
    assembly.Set(name='XSYM', faces=faces.getByBoundingBox(-TOL, -BIG, -BIG, TOL, BIG, BIG))
    assembly.Set(name='ZSYM', faces=faces.getByBoundingBox(-BIG, -BIG, -TOL, BIG, BIG, TOL))
    assembly.Set(name='GAUGE', nodes=inst.nodes.getByBoundingBox(
        -BIG, y_gauge - TOL, -BIG, BIG, y_gauge + TOL, BIG))

    # Elements along the axis. Fracture starts in one of them.
    on_axis = set(n.label for n in inst.nodes
                  if abs(n.coordinates[0]) < TOL and abs(n.coordinates[2]) < TOL)
    labels = [e.label for e in inst.elements
              if sum(1 for n in e.getNodes() if n.label in on_axis) >= 2]
    assembly.Set(name='AXIS', elements=inst.elements.sequenceFromLabels(labels))
    return labels


# ----------------------------------------------------------------------------
# Results
# ----------------------------------------------------------------------------
def section_boundary(instance, base_labels, half_b, half_a):
    """
    Nodes around the quarter section at y = 0 of a flat bar, in order, and three of its corners:

        z ^  <-------- a0/2
          |            ^
          |            |
          +----------> + --> x
                      b0/2
    """
    xyz = dict((n.label, n.coordinates) for n in instance.nodes if n.label in base_labels)

    def edge(test, key, reverse):
        return sorted([l for l, c in xyz.items() if test(c)], key=lambda l: key(xyz[l]), reverse=reverse)

    loop = (edge(lambda c: abs(c[2]) < TOL, lambda c: c[0], False) +
            edge(lambda c: abs(c[0] - half_b) < TOL, lambda c: c[2], False) +
            edge(lambda c: abs(c[2] - half_a) < TOL, lambda c: c[0], True) +
            edge(lambda c: abs(c[0]) < TOL, lambda c: c[2], True))
    outline = []
    for l in loop:                       # the corners appear twice
        if l not in outline:
            outline.append(l)

    def at(x, z):
        return min(xyz, key=lambda l: (xyz[l][0] - x)**2 + (xyz[l][2] - z)**2)
    corners = {'center_top': at(0.0, half_a), 'corner': at(half_b, half_a), 'mid_side': at(half_b, 0.0)}
    return outline, xyz, corners


def section_measures(fo, base, outline, xyz, corners):
    """Deformed section: area, thickness at the center and at the edge, width at mid-thickness and at the surface."""
    u = dict((v.nodeLabel, v.data) for v in fo['U'].getSubset(region=base).values)
    x = dict((l, xyz[l][0] + float(u[l][0])) for l in outline)
    z = dict((l, xyz[l][2] + float(u[l][2])) for l in outline)
    pts = [(x[l], z[l]) for l in outline]
    area = 0.5 * abs(sum(pts[i][0] * pts[i - 1][1] - pts[i - 1][0] * pts[i][1] for i in range(len(pts))))
    c, k, m = corners['center_top'], corners['corner'], corners['mid_side']
    return [4.0 * area, 2.0 * z[c], 2.0 * z[k], 2.0 * x[m], 2.0 * x[k]]


def read_results(odb_path, axis_labels, r_center, strain_tensor=False, half_b=None, half_a=None):
    odb = openOdb(odb_path, readOnly=True)
    asm = odb.rootAssembly
    top, gauge, axis = asm.nodeSets['TOP'], asm.nodeSets['GAUGE'], asm.elementSets['AXIS']
    neck = asm.nodeSets['NECK']

    instance = list(odb.rootAssembly.instances.values())[0]
    y_axis = {}
    for e in instance.elements:
        if e.label in axis_labels:
            ys = [instance.getNodeFromLabel(n).coordinates[1] for n in e.connectivity]
            y_axis[e.label] = sum(ys) / len(ys)

    out = {'top_disp': [], 'force': [], 'gauge_elongation': [], 'neck_radius': [],
           'axis_elements': list(axis_labels), 'axis_y': [y_axis[l] for l in axis_labels],
           'peeq': [], 'triax': []}
    if strain_tensor:
        # flat bars: plastic strain components 11, 22, 33, 12, 13, 23 (22 is axial) and the section
        out['pe'], out['section'] = [], []
        base = asm.nodeSets['BASE']
        base_labels = set(n.label for n in base.nodes[0])
        outline, xyz, corners = section_boundary(instance, base_labels, half_b, half_a)

    frames = list(odb.steps['UNIFORM'].frames) + list(odb.steps['LOAD'].frames)[1:]
    for frame in frames:
        fo = frame.fieldOutputs
        rf = fo['RF'].getSubset(region=top).values
        u_top = fo['U'].getSubset(region=top).values
        u_gauge = fo['U'].getSubset(region=gauge).values
        out['force'].append(4.0 * sum(float(v.data[1]) for v in rf))
        out['top_disp'].append(float(u_top[0].data[1]))
        out['gauge_elongation'].append(2.0 * sum(float(v.data[1]) for v in u_gauge) / len(u_gauge))
        u_neck = fo['U'].getSubset(region=neck).values[0].data
        out['neck_radius'].append(math.hypot(r_center + float(u_neck[0]), float(u_neck[2])))

        peeq, triax = {}, {}
        for v in fo['PEEQ'].getSubset(region=axis).values:
            peeq.setdefault(v.elementLabel, []).append(float(v.data))
        for v in fo['S'].getSubset(region=axis).values:
            mises = float(v.mises)
            t = (float(v.data[0]) + float(v.data[1]) + float(v.data[2])) / 3.0 / mises \
                if mises > 0.0 else 1.0 / 3.0
            triax.setdefault(v.elementLabel, []).append(t)
        # element average, None if the element is deleted
        out['peeq'].append([sum(peeq[l]) / len(peeq[l]) if l in peeq else None for l in axis_labels])
        out['triax'].append([sum(triax[l]) / len(triax[l]) if l in triax else None for l in axis_labels])
        if strain_tensor:
            pe = {}
            for v in fo['PE'].getSubset(region=axis).values:
                pe.setdefault(v.elementLabel, []).append([float(d) for d in v.data])
            out['pe'].append([[sum(c) / len(pe[l]) for c in zip(*pe[l])] if l in pe else None
                              for l in axis_labels])
            out['section'].append(section_measures(fo, base, outline, xyz, corners))

    odb.close()
    return out


# ----------------------------------------------------------------------------
# Main
# ----------------------------------------------------------------------------
def main(inp):
    g = inp['geometry']
    damage = bool(inp['material'].get('damage'))
    job = str(inp['job_name'])   # Python 2 versions do not accept unicode names

    model = mdb.models[MODEL]
    part, top = build_part(model, g)
    build_material(model, inp['material'], part)

    a = model.rootAssembly
    a.DatumCsysByDefault(CARTESIAN)
    inst = a.Instance(name='COUPON-1', part=part, dependent=OFF)
    build_mesh(a, inst, inp['mesh_size'], damage, through_thickness=(g['type'] == 'flat_complete'),
               y_fine=g.get('y_fine'), coarse=g.get('coarse'), viscosity=inp.get('damage_viscosity'))

    # largest dimension of the section
    d_ref = max(g['a0'], g['b0']) if g['type'] in ('flat', 'flat_complete') else g['d_g']
    if g['type'] in ('reduced', 'flat') and inp.get('imperfection'):
        apply_imperfection(a, inst, d_ref, inp['imperfection']['delta'],
                           inp['imperfection']['L_neck'])
    # radius (round) or half-width (flat) at mid-length
    r_center = 0.5 * {'notched': g.get('d_c'), 'flat': g.get('b0'),
                      'flat_complete': g.get('b0')}.get(g['type'], g.get('d_g'))
    axis_labels = make_sets(a, inst, top, 0.5 * g['L_g'], r_center)

    # The first step goes almost to necking with large increments, the second one to the end
    # with small ones. The second step is never stabilized: the viscous forces are largest near
    # the pulled end and would move the neck away from the imperfection.
    d_pre, d_end = inp['pre_disp'], inp['top_disp']
    fine = min(1.0, inp['increment'] * d_end / (d_end - d_pre))
    uniform = dict(name='UNIFORM', previous='Initial', nlgeom=ON,
                   initialInc=0.1, maxInc=0.1, minInc=1e-12,
                   maxNumInc=100000, matrixSolver=DIRECT, matrixStorage=UNSYMMETRIC)
    if inp.get('stabilize_uniform'):
        uniform.update(stabilizationMethod=DISSIPATED_ENERGY_FRACTION,
                       stabilizationMagnitude=inp['stabilize_uniform'],
                       adaptiveDampingRatio=None, continueDampingFactors=False)
    model.StaticStep(**uniform)
    model.StaticStep(name='LOAD', previous='UNIFORM', nlgeom=ON,
                     initialInc=fine, maxInc=fine, minInc=1e-12,
                     maxNumInc=100000, matrixSolver=DIRECT, matrixStorage=UNSYMMETRIC)
    strain_tensor = bool(inp.get('strain_tensor')) and g['type'] in ('flat', 'flat_complete')
    variables = ('S', 'PEEQ', 'U', 'RF') + (('SDEG', 'STATUS') if damage else ()) + \
                (('PE',) if strain_tensor else ())
    model.fieldOutputRequests['F-Output-1'].setValues(variables=variables)

    model.DisplacementBC(name='BASE', createStepName='Initial', region=a.sets['BASE'], u2=SET)
    model.DisplacementBC(name='XSYM', createStepName='Initial', region=a.sets['XSYM'], u1=SET)
    model.DisplacementBC(name='ZSYM', createStepName='Initial', region=a.sets['ZSYM'], u3=SET)
    model.DisplacementBC(name='PULL', createStepName='UNIFORM', region=a.sets['TOP'], u2=d_pre)
    model.boundaryConditions['PULL'].setValuesInStep(stepName='LOAD', u2=d_end)

    n_cpus = inp.get('n_cpus', 1)
    mdb.Job(name=job, model=MODEL, numCpus=n_cpus, numDomains=n_cpus,
            memory=90, memoryUnits=PERCENTAGE)
    if inp.get('save_cae'):
        mdb.saveAs(pathName=job + '.cae')
    mdb.jobs[job].submit(consistencyChecking=OFF)
    mdb.jobs[job].waitForCompletion()
    if not os.path.exists(job + '.odb'):
        raise RuntimeError('Abaqus job %s did not start.' % job)
    completed = job_completed(job)

    out = read_results(job + '.odb', axis_labels, r_center, strain_tensor,
                       0.5 * g.get('b0', 0.0), 0.5 * g.get('a0', 0.0))
    out['completed'] = completed
    with open('output.json', 'w') as f:
        json.dump(out, f)
    if not inp.get('keep_odb'):
        os.remove(job + '.odb')


with open(sys.argv[-1] if sys.argv[-1].endswith('.json') else 'input.json') as f:
    main(json.load(f))
