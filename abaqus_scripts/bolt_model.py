# -*- coding: utf-8 -*-
"""
Abaqus/CAE script: HR or HV bolt under tension and bending (Sections 4 and 6.1).

Called by hsbolt.abaqus.run_bolt(), which writes input.json and reads output.json.
It is not meant to be run by hand.

The bolt axis is the global Y axis, with y = 0 at the lower end of the bolt.

    BOLT   head, shank and threaded part in one solid; the thread is a plain
           cylinder of diameter d_t
    NUT    ring with inner diameter d_t
    LINK   axial connector, 1 mm long, at mid-height of the nut. One end is
           coupled to the threaded surface of the bolt, the other end to the bore
           of the nut. It carries the thread behavior.

Bolt and nut touch without friction. The load is applied to reference points on the
bearing faces of head and nut.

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
from connectorBehavior import ConnectorElasticity, ConnectorPlasticity, ConnectorDamage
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


TOL = 1e-3
BIG = 1e3
MODEL = 'Model-1'


def levels(g):
    """y of the bottom of the nut, its bearing face, the end of the thread, the head bearing face and the top."""
    y_nut_bottom = g['L_r']
    y_nut_top = y_nut_bottom + g['t_n']
    y_thread_end = y_nut_top + g['L_t']
    y_head = y_thread_end + g['L_s']
    y_top = y_head + g['t_h']
    return y_nut_bottom, y_nut_top, y_thread_end, y_head, y_top


def taper_length(g):
    """Length of the cone between thread (d_t) and shank (d_s), 0 for a sharp step."""
    return float(g.get('L_taper', 0.0) or 0.0)


def partition_quarters(part):
    """Cut a part into quarters, so that it can be swept and the axis lies on cell edges."""
    for plane in (XYPLANE, YZPLANE):
        datum = part.DatumPlaneByPrincipalPlane(principalPlane=plane, offset=0.0)
        part.PartitionCellByDatumPlane(cells=part.cells, datumPlane=part.datums[datum.id])


def sweep_along_axis(assembly, inst):
    """Sweep the cells along the bolt axis. This gives hexahedra at the axis, where fracture starts."""
    for cell in inst.cells:
        for i in cell.getEdges():
            x, y, z = inst.edges[i].pointOn[0]
            if abs(x) < TOL and abs(z) < TOL:
                assembly.setSweepPath(region=cell, edge=inst.edges[i], sense=FORWARD)
                break


# ----------------------------------------------------------------------------
# Parts
# ----------------------------------------------------------------------------
def build_bolt(model, g):
    y1, y2, y3, y4, y5 = levels(g)
    rt, rs, rh = 0.5 * g['d_t'], 0.5 * g['d_s'], 0.5 * g['d_h']
    lt = taper_length(g)
    points = [(0.0, 0.0), (rt, 0.0), (rt, y3), (rs, y3 + lt), (rs, y4), (rh, y4), (rh, y5), (0.0, y5), (0.0, 0.0)]
    points = [p for i, p in enumerate(points) if i == 0 or p != points[i - 1]]

    s = model.ConstrainedSketch(name='bolt', sheetSize=4.0 * y5)
    s.ConstructionLine(point1=(0.0, -2.0 * y5), point2=(0.0, 2.0 * y5))
    for p1, p2 in zip(points[:-1], points[1:]):
        s.Line(point1=p1, point2=p2)
    p = model.Part(name='BOLT', dimensionality=THREE_D, type=DEFORMABLE_BODY)
    p.BaseSolidRevolve(sketch=s, angle=360.0, flipRevolveDirection=OFF)
    del model.sketches['bolt']

    # cut at every change of the section
    for y in (y1, y2, y3) + ((y3 + lt,) if lt > TOL else ()) + (y4,):
        datum = p.DatumPlaneByPrincipalPlane(principalPlane=XZPLANE, offset=y)
        p.PartitionCellByDatumPlane(cells=p.cells.findAt(((0.0, y, 0.0),)),
                                    datumPlane=p.datums[datum.id])
    partition_quarters(p)
    return p


def build_bolt_segment(model, g, name, y_lo, y_hi):
    """
    Part of the bolt between y_lo and y_hi, for the Zonal mesh. Each part has its own mesh
    size and is tied to its neighbors in main().
    """
    y1, y2, y3, y4, y5 = levels(g)
    rt, rs, rh = 0.5 * g['d_t'], 0.5 * g['d_s'], 0.5 * g['d_h']

    lt = taper_length(g)

    def radius(y):
        if y < y3:
            return rt
        if y < y3 + lt:
            return rt + (rs - rt) * (y - y3) / lt
        return rs if y < y4 else rh

    pts = [(0.0, y_lo), (radius(y_lo + TOL), y_lo)]
    if lt > TOL:              # zone_limits() never cuts through the cone
        if y_lo + TOL < y3 < y_hi - TOL:
            pts += [(rt, y3), (rs, y3 + lt)]
        steps = ((y4, rs, rh),)
    else:
        steps = ((y3, rt, rs), (y4, rs, rh))
    for yl, r_below, r_above in steps:
        if y_lo + TOL < yl < y_hi - TOL and abs(r_below - r_above) > TOL:
            pts += [(r_below, yl), (r_above, yl)]
    pts += [(radius(y_hi - TOL), y_hi), (0.0, y_hi), (0.0, y_lo)]
    # remove points that (almost) coincide
    pts = [q for i, q in enumerate(pts)
           if i == 0 or abs(q[0] - pts[i - 1][0]) + abs(q[1] - pts[i - 1][1]) > 10 * TOL]
    s = model.ConstrainedSketch(name=name, sheetSize=4.0 * y5)
    s.ConstructionLine(point1=(0.0, -2.0 * y5), point2=(0.0, 2.0 * y5))
    for p1, p2 in zip(pts[:-1], pts[1:]):
        s.Line(point1=p1, point2=p2)
    p = model.Part(name=name, dimensionality=THREE_D, type=DEFORMABLE_BODY)
    p.BaseSolidRevolve(sketch=s, angle=360.0, flipRevolveDirection=OFF)
    del model.sketches[name]
    if abs(y_lo - y4) < TOL:
        # The shank is tied to the inner disc of this face only, the ring around it is the
        # bearing face. Split the face between the two.
        face = p.faces.findAt(((0.5 * (rs + rh), y_lo, 0.0),))[0]
        axis = p.DatumAxisByPrincipalAxis(principalAxis=XAXIS)
        tr = p.MakeSketchTransform(sketchPlane=face, sketchUpEdge=p.datums[axis.id], sketchPlaneSide=SIDE1,
                                   origin=(0.0, y_lo, 0.0))
        sk = model.ConstrainedSketch(name=name + '_split', sheetSize=4.0 * rh, transform=tr)
        sk.CircleByCenterPerimeter(center=(0.0, 0.0), point1=(rs, 0.0))
        p.PartitionFaceBySketch(faces=p.faces.findAt(((0.5 * (rs + rh), y_lo, 0.0),)), sketch=sk,
                                sketchUpEdge=p.datums[axis.id], sketchOrientation=RIGHT)
        del model.sketches[name + '_split']
    for y in (y1, y2, y3) + ((y3 + lt,) if lt > TOL else ()) + (y4,):
        if y_lo + TOL < y < y_hi - TOL:
            datum = p.DatumPlaneByPrincipalPlane(principalPlane=XZPLANE, offset=y)
            p.PartitionCellByDatumPlane(cells=p.cells.findAt(((0.0, y, 0.0),)), datumPlane=p.datums[datum.id])
    partition_quarters(p)
    return p


def zone_limits(g, z):
    """
    Parts of the Zonal mesh as (name, y_lo, y_hi, 'fine' or 'coarse'), from bottom to top:

        coarse   bolt end below the nut (no load there)
        fine     nut and free thread, plus shank_fine d_s of the shank
        coarse   shank
        fine     head_fine d_s of the shank below the head, plus head_in d_s of the head
        coarse   head

    The two fine zones are joined when the shank between them is too short.
    """
    y1, y2, y3, y4, y5 = levels(g)
    d = g['d_s']
    y0 = y1 if z.get('tail_coarse', True) else 0.0
    ya = max(y3 + z.get('shank_fine', 0.0) * d, y3 + taper_length(g))
    yb = y4 - z.get('head_fine', 1.0) * d
    yc = min(y4 + z.get('head_in', 0.0) * d, y5 - 1.0)
    segs = [('BOLT-TAIL', 0.0, y0, 'coarse')] if y0 > TOL else []
    if yc - yb < TOL and ya < y4 - TOL:       # no fine zone below the head
        return segs + [('BOLT-1', y0, ya, 'fine'), ('BOLT-SHANK', ya, y4, 'coarse'), ('BOLT-HEAD', y4, y5, 'coarse')]
    if ya >= yb - 0.5 * d:
        return segs + [('BOLT-1', y0, yc, 'fine'), ('BOLT-HEAD', yc, y5, 'coarse')]
    return segs + [('BOLT-1', y0, ya, 'fine'), ('BOLT-SHANK', ya, yb, 'coarse'),
                   ('BOLT-2', yb, yc, 'fine'), ('BOLT-HEAD', yc, y5, 'coarse')]


def build_nut(model, g):
    rt, rn = 0.5 * g['d_t'], 0.5 * g['d_n']
    s = model.ConstrainedSketch(name='nut', sheetSize=4.0 * rn)
    s.ConstructionLine(point1=(0.0, -2.0 * rn), point2=(0.0, 2.0 * rn))
    s.rectangle(point1=(rt, 0.0), point2=(rn, g['t_n']))
    p = model.Part(name='NUT', dimensionality=THREE_D, type=DEFORMABLE_BODY)
    p.BaseSolidRevolve(sketch=s, angle=360.0, flipRevolveDirection=OFF)
    del model.sketches['nut']
    partition_quarters(p)
    return p


def build_material(model, m, name, section):
    """Steel with plasticity, optional ductile damage, and its solid section."""
    mat = model.Material(name=name)
    mat.Density(table=((7.85e-09,),))
    mat.Elastic(table=((m['E'], m.get('nu', 0.3)),))
    mat.Plastic(table=tuple(tuple(row) for row in m['plastic_table']))
    if m.get('damage'):
        mat.DuctileDamageInitiation(table=tuple(tuple(row) for row in m['damage']['table']))
        mat.ductileDamageInitiation.DamageEvolution(type=DISPLACEMENT, softening=LINEAR,
                                                    table=((m['damage']['u_f'],),))
    model.HomogeneousSolidSection(name=section, material=name, thickness=None)


def assign_section(part, section):
    part.SectionAssignment(region=regionToolset.Region(cells=part.cells), sectionName=section)


def build_washer(model, w, name):
    """Elastic ring with inner and outer diameter d_i, d_o and thickness t."""
    ri, ro = 0.5 * w['d_i'], 0.5 * w['d_o']
    s = model.ConstrainedSketch(name=name, sheetSize=4.0 * ro)
    s.ConstructionLine(point1=(0.0, -2.0 * ro), point2=(0.0, 2.0 * ro))
    s.rectangle(point1=(ri, 0.0), point2=(ro, w['t']))
    p = model.Part(name=name, dimensionality=THREE_D, type=DEFORMABLE_BODY)
    p.BaseSolidRevolve(sketch=s, angle=360.0, flipRevolveDirection=OFF)
    del model.sketches[name]
    partition_quarters(p)
    assign_section(p, 'SECTION_W')
    return p


# ----------------------------------------------------------------------------
# Assembly tools
# ----------------------------------------------------------------------------
def tie(model, name, main_s, sec_s):
    try:                                   # argument names up to Abaqus 2021
        model.Tie(name=name, master=main_s, slave=sec_s, positionToleranceMethod=COMPUTED,
                  adjust=ON, tieRotations=ON, thickness=ON)
    except TypeError:
        model.Tie(name=name, main=main_s, secondary=sec_s, positionToleranceMethod=COMPUTED,
                  adjust=ON, tieRotations=ON, thickness=ON)


def select_faces(inst, condition):
    """Faces of an instance with a point (radius r, height y) that fulfills condition(r, y)."""
    points = []
    for f in inst.faces:
        x, y, z = f.pointOn[0]
        if condition(math.hypot(x, z), y):
            points.append(((x, y, z),))
    if not points:
        raise RuntimeError('No face found for a coupling.')
    return inst.faces.findAt(*points)


def coupling(model, name, rp, faces, kinematic=False):
    """
    Couple faces to a reference point: distributing with uniform weights, or kinematic, which
    keeps the face flat and rigid.
    """
    a = model.rootAssembly
    model.Coupling(name=name, controlPoint=regionToolset.Region(referencePoints=(a.referencePoints[rp.id],)),
                   surface=regionToolset.Region(side1Faces=faces), influenceRadius=WHOLE_SURFACE,
                   couplingType=KINEMATIC if kinematic else DISTRIBUTING, weightingMethod=UNIFORM, localCsys=None,
                   u1=ON, u2=ON, u3=ON, ur1=ON, ur2=ON, ur3=ON)


# ----------------------------------------------------------------------------
# Thread link
# ----------------------------------------------------------------------------
def build_link(model, g, link, bolt, nut):
    a = model.rootAssembly
    y1, y2 = levels(g)[:2]
    rt = 0.5 * g['d_t']
    y_mid = 0.5 * (y1 + y2)

    rp_thread = a.ReferencePoint(point=(0.0, y_mid + 0.5, 0.0))
    rp_nut = a.ReferencePoint(point=(0.0, y_mid - 0.5, 0.0))
    coupling(model, 'LINK_THREAD', rp_thread, select_faces(
        bolt, lambda r, y: abs(r - rt) < TOL and y1 + TOL < y < y2 - TOL))
    coupling(model, 'LINK_NUT', rp_nut, select_faces(nut, lambda r, y: abs(r - rt) < TOL))

    behaviors = [ConnectorElasticity(components=(1,), table=((link['K'],),))]
    if link['type'] == 'HV':
        # Eq. 20 as (force, plastic deformation, rate). The link fails at Delta_f and then
        # loses its force over 0.01 Delta_f.
        behaviors.append(ConnectorPlasticity(
            components=(1,), isotropicTable=tuple((f, u, 0.0) for f, u in link['plastic_table'])))
        behaviors.append(ConnectorDamage(
            components=(1,), affectedComponents=(1,), useAffected=ON,
            criterion=PLASTIC_MOTION, initiationTable=((link['damage_initiation'], 0.0),),
            evolutionType=MOTION_TYPE, softening=LINEAR, evolutionTable=((link['u_fail'],),)))
    model.ConnectorSection(name='THREAD', translationalType=AXIAL, u1ReferenceLength=1.0)
    model.sections['THREAD'].setValues(behaviorOptions=tuple(behaviors))

    wire = a.WirePolyLine(points=((a.referencePoints[rp_thread.id], a.referencePoints[rp_nut.id]),),
                          mergeType=IMPRINT, meshable=OFF)
    edges = a.edges.findAt(((0.0, y_mid, 0.0),))
    a.Set(name='LINK', edges=edges)
    a.SectionAssignment(region=a.sets['LINK'], sectionName='THREAD')


# ----------------------------------------------------------------------------
# Results
# ----------------------------------------------------------------------------
def damage_location(odb, deformation):
    """
    Where and when the bolt fails.

    init_*     first frame with damage in the bolt (SDEG > 0) and the center of that element.
               Damage never decreases, so the frame is found by bisection.
    removed    centers of the elements that are deleted first
    sdeg_*, peeq_*   largest damage and plastic strain in that frame (or in the last frame
               if no element is deleted) and where they occur

    Positions are (x, y, z) in the undeformed bolt.
    """
    insts = [i for n, i in odb.rootAssembly.instances.items() if n.startswith('BOLT')]
    centroid = {}
    for inst in insts:
        coords = dict((n.label, n.coordinates) for n in inst.nodes)
        for e in inst.elements:
            pts = [coords[i] for i in e.connectivity]
            centroid[(inst.name, e.label)] = [float(sum(p[k] for p in pts) / len(pts)) for k in range(3)]
    frames = odb.steps['LOAD'].frames

    def subset(frame, name):
        out = []
        for inst in insts:
            out += [(inst.name, v) for v in frame.fieldOutputs[name].getSubset(region=inst).values]
        return out

    def top_sdeg(i):
        values = subset(frames[i], 'SDEG')
        return max(values, key=lambda v: v[1].data) if values else None

    init = {'init_frame': None, 'init_deformation': None, 'init_at': None}
    last = top_sdeg(len(frames) - 1)
    if last is not None and last[1].data > 0.0:
        lo, hi = 0, len(frames) - 1          # no damage at lo, damage at hi
        while hi - lo > 1:
            mid = (lo + hi) // 2
            v = top_sdeg(mid)
            if v is not None and v[1].data > 0.0:
                hi = mid
            else:
                lo = mid
        v = top_sdeg(hi)
        init = {'init_frame': hi, 'init_deformation': deformation[hi], 'init_at': centroid[(v[0], v[1].elementLabel)]}
    first = len(frames) - 1
    removed = []
    for i, frame in enumerate(frames):
        removed = sorted(set((n, v.elementLabel) for n, v in subset(frame, 'STATUS') if v.data < 0.5))
        if removed:
            first = i
            break
    result = {'frame': first, 'deformation': deformation[first],
              'removed': [centroid[label] for label in removed]}
    result.update(init)
    for name in ('SDEG', 'PEEQ'):
        top = max(subset(frames[first], name), key=lambda v: v[1].data)
        result[name.lower() + '_max'] = float(top[1].data)
        result[name.lower() + '_at'] = centroid[(top[0], top[1].elementLabel)]
    return result


# ----------------------------------------------------------------------------
# Main
# ----------------------------------------------------------------------------
def main(inp):
    g = inp['geometry']
    job = str(inp['job_name'])   # Python 2 versions do not accept unicode names
    y1, y2, y3, y4, y5 = levels(g)

    model = mdb.models[MODEL]
    a = model.rootAssembly
    a.DatumCsysByDefault(CARTESIAN)
    nut_part = build_nut(model, g)
    z = inp.get('zones')
    ties = []
    build_material(model, inp['material'], 'STEEL', 'SECTION')
    if not z:
        bolt_part = build_bolt(model, g)
        assign_section(bolt_part, 'SECTION')
        assign_section(nut_part, 'SECTION')
        bolt = a.Instance(name='BOLT-1', part=bolt_part, dependent=OFF)
        bolts = [(bolt, inp['mesh_size'])]
        nut_size = inp['mesh_size']
    else:
        # The coarse parts get the material calibrated for their own mesh size.
        build_material(model, z['coarse_material'], 'STEEL_C', 'SECTION_C')
        bolts, prev = [], None
        rs = 0.5 * g['d_s']
        for name, y_lo, y_hi, kind in zone_limits(g, z):
            part = build_bolt_segment(model, g, 'P_' + name, y_lo, y_hi)
            assign_section(part, 'SECTION' if kind == 'fine' else 'SECTION_C')
            inst = a.Instance(name=name, part=part, dependent=OFF)
            bolts.append((inst, inp['mesh_size'] if kind == 'fine' else z['coarse_size']))
            if prev is not None:
                lower, lower_kind = prev
                f_low = select_faces(lower, lambda r, y, yy=y_lo: abs(y - yy) < TOL)
                if abs(y_lo - y4) < TOL:               # head: only the disc above the shank
                    f_up = select_faces(inst, lambda r, y, yy=y_lo: abs(y - yy) < TOL and r < rs - TOL)
                else:
                    f_up = select_faces(inst, lambda r, y, yy=y_lo: abs(y - yy) < TOL)
                s_low = a.Surface(side1Faces=f_low, name='TIE_%s_LOW' % name)
                s_up = a.Surface(side1Faces=f_up, name='TIE_%s_UP' % name)
                main_s, sec_s = (s_low, s_up) if lower_kind == 'coarse' else (s_up, s_low)
                tie(model, 'TIE_' + name, main_s, sec_s)
                ties.append((s_low, s_up))
            prev = (inst, kind)
        assign_section(nut_part, 'SECTION_C')
        nut_size = z['coarse_size']
        bolt = [b for b, _ in bolts if b.name == 'BOLT-1'][0]   # the part inside the nut
    nut = a.Instance(name='NUT-1', part=nut_part, dependent=OFF)
    a.translate(instanceList=('NUT-1',), vector=(0.0, y1, 0.0))

    # Washers lie inside the grip: one below the head, one on the nut.
    w = inp.get('washers')
    washers = []
    if w:
        model.Material(name='WASHER_STEEL').Elastic(table=((w.get('E', 210000.0), w.get('nu', 0.3)),))
        model.HomogeneousSolidSection(name='SECTION_W', material='WASHER_STEEL', thickness=None)
        wp = build_washer(model, w, 'WASHER')
        w_head = a.Instance(name='WASHER-HEAD', part=wp, dependent=OFF)
        a.translate(instanceList=('WASHER-HEAD',), vector=(0.0, y4 - w['t'], 0.0))
        w_nut = a.Instance(name='WASHER-NUT', part=wp, dependent=OFF)
        a.translate(instanceList=('WASHER-NUT',), vector=(0.0, y2, 0.0))
        washers = [w_head, w_nut]

    # Mesh of C3D8R elements. Fully damaged elements are deleted.
    for inst, size in bolts + [(nut, nut_size)] + [(wi, nut_size) for wi in washers]:
        a.seedPartInstance(regions=(inst,), size=size, deviationFactor=0.1, minSizeFactor=0.1)
        a.setMeshControls(regions=inst.cells, elemShape=HEX_DOMINATED, technique=SWEEP,
                          algorithm=ADVANCING_FRONT)
    for inst, size in bolts:
        sweep_along_axis(a, inst)
    cells = nut.cells
    for inst, size in bolts:
        cells = cells + inst.cells
    for wi in washers:
        cells = cells + wi.cells
    a.setElementType(regions=(cells,), elemTypes=(
        mesh.ElemType(elemCode=C3D8R, elemLibrary=STANDARD, kinematicSplit=AVERAGE_STRAIN,
                      hourglassControl=ENHANCED, distortionControl=ON, lengthRatio=0.1,
                      elemDeletion=ON, maxDegradation=0.98,
                      **({'viscosity': inp['damage_viscosity']} if inp.get('damage_viscosity') else {})),
        mesh.ElemType(elemCode=C3D6, elemLibrary=STANDARD),
        mesh.ElemType(elemCode=C3D4, elemLibrary=STANDARD)))
    a.generateMesh(regions=tuple(i for i, _ in bolts) + (nut,) + tuple(washers))

    rh, rs = 0.5 * g['d_h'], 0.5 * g['d_s']
    head_faces = None
    for inst, _ in bolts:
        try:
            head_faces = select_faces(inst, lambda r, y: abs(y - y4) < TOL and r > rs + TOL)
            break
        except RuntimeError:
            pass
    nut_faces = select_faces(nut, lambda r, y: abs(y - y2) < TOL)
    # The washers are not tied. Friction keeps the bolt from sliding sideways on them.
    w_pairs = []
    if washers:
        w_head, w_nut = washers
        for nm, faces, wi, yw in (('HEAD', head_faces, w_head, y4), ('NUT', nut_faces, w_nut, y2)):
            s_b = a.Surface(side1Faces=faces, name='WC_%s_B' % nm)
            s_w = a.Surface(side1Faces=select_faces(wi, lambda r, y, yy=yw: abs(y - yy) < TOL),
                            name='WC_%s_W' % nm)
            w_pairs.append((s_b, s_w))

    # Contact
    model.ContactProperty('FRICTIONLESS')
    model.interactionProperties['FRICTIONLESS'].TangentialBehavior(formulation=FRICTIONLESS)
    model.interactionProperties['FRICTIONLESS'].NormalBehavior(
        pressureOverclosure=HARD, allowSeparation=ON, constraintEnforcementMethod=DEFAULT)
    model.ContactStd(name='CONTACT', createStepName='Initial')
    model.interactions['CONTACT'].includedPairs.setValuesInStep(stepName='Initial', useAllstar=ON)
    model.interactions['CONTACT'].contactPropertyAssignments.appendInStep(
        stepName='Initial', assignments=((GLOBAL, SELF, 'FRICTIONLESS'),))
    if w_pairs:
        model.ContactProperty('WASHER_FRICTION')
        model.interactionProperties['WASHER_FRICTION'].TangentialBehavior(
            formulation=PENALTY, directionality=ISOTROPIC, table=((w.get('mu', 0.2),),),
            maximumElasticSlip=FRACTION, fraction=0.005)
        model.interactionProperties['WASHER_FRICTION'].NormalBehavior(
            pressureOverclosure=HARD, allowSeparation=ON, constraintEnforcementMethod=DEFAULT)
        model.interactions['CONTACT'].contactPropertyAssignments.appendInStep(
            stepName='Initial', assignments=tuple((s_b, s_w, 'WASHER_FRICTION') for s_b, s_w in w_pairs))
    if ties:                                           # no contact between tied faces
        model.interactions['CONTACT'].excludedPairs.setValuesInStep(stepName='Initial', addPairs=tuple(ties))

    # Thread link
    build_link(model, g, inp['link'], bolt, nut)

    # Reference points on the bearing faces, or on the outer faces of the washers
    if washers:
        yh, yn = y4 - w['t'], y2 + w['t']
        f_head = select_faces(washers[0], lambda r, y: abs(y - yh) < TOL)
        f_nut = select_faces(washers[1], lambda r, y: abs(y - yn) < TOL)
    else:
        yh, yn, f_head, f_nut = y4, y2, head_faces, nut_faces
    rp_head = a.ReferencePoint(point=(0.0, yh, 0.0))
    rp_nut = a.ReferencePoint(point=(0.0, yn, 0.0))
    kin = bool(washers) and w.get('coupling') == 'kinematic'
    coupling(model, 'HEAD', rp_head, f_head, kin)
    coupling(model, 'NUT', rp_nut, f_nut, kin)
    a.Set(name='RP_HEAD', referencePoints=(a.referencePoints[rp_head.id],))
    a.Set(name='RP_NUT', referencePoints=(a.referencePoints[rp_nut.id],))

    # Step
    step_options = dict(name='LOAD', previous='Initial', nlgeom=ON,
                        initialInc=inp['increment'], maxInc=inp['increment'], minInc=1e-12,
                        maxNumInc=100000, matrixSolver=DIRECT, matrixStorage=UNSYMMETRIC)
    # adaptive = None keeps the damping factor constant
    stab = inp.get('stabilize')
    if stab:
        stab = stab if isinstance(stab, dict) else {}
        step_options.update(stabilizationMethod=DISSIPATED_ENERGY_FRACTION,
                            stabilizationMagnitude=stab.get('magnitude', 2e-4),
                            adaptiveDampingRatio=stab.get('adaptive', 0.05), continueDampingFactors=False)
    model.StaticStep(**step_options)
    model.fieldOutputRequests['F-Output-1'].setValues(
        variables=('S', 'PEEQ', 'U', 'UR', 'RF', 'RM', 'CTF', 'CU')
        + (('SDEG', 'STATUS') if inp['material'].get('damage') else ())
        + (('CSTRESS', 'CDISP') if washers else ()))

    # Elongation and rotation are imposed together. The rotation about the bolt axis is held,
    # otherwise the bolt could spin freely in the nut.
    if inp['load_at'] == 'head':
        fixed, loaded, sign = 'RP_NUT', 'RP_HEAD', 1.0
    else:
        fixed, loaded, sign = 'RP_HEAD', 'RP_NUT', -1.0
    model.EncastreBC(name='FIXED', createStepName='Initial', region=a.sets[fixed])
    demand = {'u1': 0.0, 'u3': 0.0} if washers else {}
    model.DisplacementBC(name='DEMAND', createStepName='LOAD', region=a.sets[loaded],
                         u2=sign * inp['delta'], ur1=inp['theta'], ur2=0.0, **demand)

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

    # Results at the loaded point
    odb = openOdb(job + '.odb', readOnly=True)
    point = odb.rootAssembly.nodeSets[loaded]
    # Displacement and rotation of the loaded point, and its reaction force and moment
    link = odb.rootAssembly.elementSets['LINK'] if 'LINK' in odb.rootAssembly.elementSets.keys() else None
    out = {'deformation': [], 'force': [], 'rotation': [], 'moment': [],
           'link_force': [], 'link_elongation': [], 'completed': completed,
           'moment_fixed': [], 'lateral': []}
    fpoint = odb.rootAssembly.nodeSets[fixed]
    out['n_elements'] = sum(len(i.elements) for i in odb.rootAssembly.instances.values())
    for frame in odb.steps['LOAD'].frames:
        fo = frame.fieldOutputs
        out['deformation'].append(sign * float(fo['U'].getSubset(region=point).values[0].data[1]))
        out['force'].append(sign * float(fo['RF'].getSubset(region=point).values[0].data[1]))
        out['rotation'].append(float(fo['UR'].getSubset(region=point).values[0].data[0]))
        out['moment'].append(float(fo['RM'].getSubset(region=point).values[0].data[0]))
        out['moment_fixed'].append(float(fo['RM'].getSubset(region=fpoint).values[0].data[0]))
        out['lateral'].append(float(fo['U'].getSubset(region=point).values[0].data[2]))
        try:   # force and elongation of the thread link
            out['link_force'].append(float(fo['CTF'].getSubset(region=link).values[0].data[0]))
            out['link_elongation'].append(float(fo['CU'].getSubset(region=link).values[0].data[0]))
        except Exception:
            out['link_force'].append(0.0)
            out['link_elongation'].append(0.0)
    # Energies of the model. ALLSD should stay small compared with ALLIE when stabilization is used.
    try:
        hr = [r for k, r in odb.steps['LOAD'].historyRegions.items() if k.startswith('Assembly')][0]
        out['energy'] = dict((v, [[float(t), float(e)] for t, e in hr.historyOutputs[v].data])
                             for v in ('ALLIE', 'ALLSD', 'ALLPD', 'ALLWK') if v in hr.historyOutputs.keys())
    except Exception:
        out['energy'] = {}
    if inp.get('damage_location') and inp['material'].get('damage'):
        out['damage'] = damage_location(odb, out['deformation'])
    odb.close()

    with open('output.json', 'w') as f:
        json.dump(out, f)
    if not inp.get('keep_odb'):
        os.remove(job + '.odb')


with open(sys.argv[-1] if sys.argv[-1].endswith('.json') else 'input.json') as f:
    main(json.load(f))
