"""Run inside Autodesk Fusion (Utilities > Scripts and Add-ins, or the Fusion MCP script tool)
with the "NECK BODY Updated" design active.

It measures each joint axis by nudging the joint 0.2 rad (then restores it), exports one
STL per link (visual = normal quality, collision = low quality; metres, link-frame
relative, Z up like ROS) and writes config/fusion_export.json with per-part mass data.
Then run:  python3 tools/generate_urdf.py

The design has no grounded part and the head parts are not jointed to anything, so the
links below are listed by hand: each list is one rigid group from the Fusion design.
"""
import adsk.core, adsk.fusion, math, json, struct, os

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

# URDF link -> Fusion occurrence paths that move together
LINKS = {
    'base_link': ['stand v36:1', 'SERVO BASE v1:1', '20x20mmx30mm alminum profile v7:1',
                  'STS3215_ROS v2:1'],
    'lower_neck_link': ['STS3215_ROS v2 (1):1', 'SERVO BASE v1 (1):1',
                        '20x20mmx50mm alminum profile v4:1', 'SERVO ROTATE v1:1+Component3:1'],
    'upper_neck_link': ['merge v6:1+SERVO BASE v1 (2):1', 'STS3215_ROS v2 (2):1'],
    # new head / PCB Holder / Headpiece Connector are loose in Fusion; they sit on the wrist
    'head_link': ['Wrist rotation v4:1+WRIST v37:1', 'STS3215_ROS v2 (3):1',
                  'new head:1+head core :1', 'PCB Holder:1', 'Headpiece Connector:1'],
}
# (Fusion joint, URDF joint, parent link, child link)
JOINTS = [('Revolute 4', 'lower_pitch_joint', 'base_link', 'lower_neck_link'),
          ('Revolute 1', 'upper_pitch_joint', 'lower_neck_link', 'upper_neck_link'),
          ('Revolute 8', 'head_yaw_joint', 'upper_neck_link', 'head_link')]
NUDGE = 0.2  # rad; flipped to -0.2 for a joint whose upper limit is below it


def f2r(p):  # Fusion cm -> metres (design is Z-up like ROS)
    return [p[0] / 100.0, p[1] / 100.0, p[2] / 100.0]


def mat(occ):
    m = occ.transform2.asArray()
    return [list(m[0:3]), list(m[4:7]), list(m[8:11])], [m[3], m[7], m[11]]


def mmul(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def mT(A):
    return [[A[j][i] for j in range(3)] for i in range(3)]


def mv(A, v):
    return [sum(A[i][k] * v[k] for k in range(3)) for i in range(3)]


def sub(a, b):
    return [a[i] - b[i] for i in range(3)]


def relative(parent, child):
    (Rp, tp), (Rc, tc) = parent, child
    return mmul(mT(Rp), Rc), mv(mT(Rp), sub(tc, tp))


def write_stl(path, tris):
    with open(path, 'wb') as f:
        f.write(b'neck_body_v2 export'.ljust(80, b' '))
        f.write(struct.pack('<I', len(tris)))
        for a, b, c in tris:
            u = sub(b, a); v = sub(c, a)
            n = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]]
            l = math.sqrt(sum(x * x for x in n)) or 1.0
            f.write(struct.pack('<12fH', n[0] / l, n[1] / l, n[2] / l, *a, *b, *c, 0))


def run(_context: str):
    app = adsk.core.Application.get()
    design = adsk.fusion.Design.cast(app.activeProduct)
    root = design.rootComponent
    js = {j.name: j for j in root.allJoints}
    occs = {o.fullPathName: o for o in root.allOccurrences}
    orig = {n: js[n].jointMotion.rotationValue for n in js}
    data = {'source_document': app.activeDocument.name, 'fusion_joint_values_at_export_time': orig,
            'joints': {}, 'links': {}}
    for q in ('visual', 'collision'):
        os.makedirs(os.path.join(PKG, 'meshes', q), exist_ok=True)
    os.makedirs(os.path.join(PKG, 'config'), exist_ok=True)

    # --- link frames: base on the floor under the Fusion origin, others at their joint origin
    base_bodies = [b for p in LINKS['base_link'] for b in occs[p].bRepBodies if b.isVisible]
    frame_cm = {'base_link': [0.0, 0.0, min(b.boundingBox.minPoint.z for b in base_bodies)]}
    for jn, _, parent, child in JOINTS:
        o = js[jn].geometryOrOriginOne.origin
        frame_cm[child] = [o.x, o.y, o.z]

    # --- measure axes by nudging each joint (nothing is grounded, so measure child-in-parent)
    try:
        for jn, urdf_name, parent, child in JOINTS:
            j = js[jn]
            if abs(orig[jn]) > 1e-9:
                raise RuntimeError(jn + ' is not at 0; set all joints to 0 first')
            P = occs[LINKS[parent][0]]; C = occs[LINKS[child][0]]
            Ap, Ac = mat(P), mat(C)
            lim = j.jointMotion.rotationLimits
            nudge = NUDGE
            if lim.isMaximumValueEnabled and lim.maximumValue < nudge:
                nudge = -NUDGE
            j.jointMotion.rotationValue = nudge; adsk.doEvents()
            Bp, Bc = mat(P), mat(C)
            j.jointMotion.rotationValue = 0.0; adsk.doEvents()
            RA, tA = relative(Ap, Ac); RB, tB = relative(Bp, Bc)
            D = mmul(RB, mT(RA)); tD = sub(tB, mv(D, tA))
            ax = [D[2][1] - D[1][2], D[0][2] - D[2][0], D[1][0] - D[0][1]]
            s = math.sqrt(sum(a * a for a in ax))
            ax = [a / s * (1 if nudge > 0 else -1) for a in ax]  # axis for a POSITIVE joint value
            ang = math.atan2(s / 2, (D[0][0] + D[1][1] + D[2][2] - 1) / 2)
            ax_world = mv(Ap[0], ax)
            o = frame_cm[child]
            op = mv(mT(Ap[0]), sub(o, Ap[1]))
            res = sub([a + b for a, b in zip(mv(D, op), tD)], op)
            data['joints'][jn] = {
                'urdf_name': urdf_name, 'parent': parent, 'child': child,
                'origin_world_m': f2r(o), 'axis_world': ax_world,
                'measured_angle': ang, 'origin_residual_cm': res,
                'lower': lim.minimumValue if lim.isMinimumValueEnabled else None,
                'upper': lim.maximumValue if lim.isMaximumValueEnabled else None}
    finally:
        for n in js:
            js[n].jointMotion.rotationValue = orig[n]
        adsk.doEvents()

    # --- per-link meshes and per-part mass data
    for ln, paths in LINKS.items():
        fo = f2r(frame_cm[ln])
        data['links'][ln] = {'frame_world_m': fo, 'parts': []}
        for p in paths:
            occ = occs[p]
            bl = [b for b in occ.bRepBodies if b.isLightBulbOn and b.isVisible]
            pp = occ.getPhysicalProperties(adsk.fusion.CalculationAccuracy.HighCalculationAccuracy)
            c = pp.centerOfMass
            _, xx, yy, zz, xy, yz, xz = pp.getXYZMomentsOfInertia()
            data['links'][ln]['parts'].append({
                'occurrence': p, 'n_bodies': len(bl),
                'materials': sorted(set(b.material.name for b in bl)),
                'mass_kg': pp.mass, 'volume_cm3': pp.volume, 'com_cm': [c.x, c.y, c.z],
                'I_world_origin_kgcm2': [xx, yy, zz, xy, yz, xz]})
        for q, tag in ((adsk.fusion.TriangleMeshQualityOptions.NormalQualityTriangleMesh, 'visual'),
                       (adsk.fusion.TriangleMeshQualityOptions.LowQualityTriangleMesh, 'collision')):
            tris = []
            for p in paths:
                for b in occs[p].bRepBodies:
                    if not (b.isLightBulbOn and b.isVisible):
                        continue
                    mc = b.meshManager.createMeshCalculator(); mc.setQuality(q)
                    tm = mc.calculate()
                    co = tm.nodeCoordinatesAsDouble; idx = tm.nodeIndices
                    pts = [sub(f2r(co[i:i + 3]), fo) for i in range(0, len(co), 3)]
                    for i in range(0, len(idx), 3):
                        tris.append((pts[idx[i]], pts[idx[i + 1]], pts[idx[i + 2]]))
            write_stl(os.path.join(PKG, 'meshes', tag, ln + '.stl'), tris)
            data['links'][ln]['tris_' + tag] = len(tris)

    with open(os.path.join(PKG, 'config', 'fusion_export.json'), 'w') as f:
        json.dump(data, f, indent=2)
    print(json.dumps({k: {'axis': v['axis_world'], 'angle': v['measured_angle'],
                          'res': v['origin_residual_cm'], 'lim': [v['lower'], v['upper']]}
                      for k, v in data['joints'].items()}, indent=1))
    print({k: (v['tris_visual'], v['tris_collision']) for k, v in data['links'].items()})
