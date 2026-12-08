"""Run inside Autodesk Fusion (Utilities > Scripts and Add-ins, or the Fusion MCP script tool)
with the "NECK BODY" design active. It temporarily drives all as-built joints to 0, measures
each joint axis by perturbing it, exports per-link STL meshes (visual = normal quality,
collision = low quality) in the ROS frame (Z up as in the Fusion design, metres, relative to each link frame),
writes config/fusion_export.json, then restores the original joint values.
Then run:  python3 tools/generate_urdf.py
"""
import adsk.core, adsk.fusion, math, json, struct, os

OUT = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), '').replace('\', '/')
LINKS = [('base_link', 'stand:1'), ('pan_link', 'SERVO ROTATE:1'), ('mid_link', 'merge:1'), ('head_link', 'Wrist rotation:1')]
JOINTS = [('Revolute 1', 'SERVO ROTATE:1+Component165:1', 'base_link', 'pan_link'),
          ('Revolute 2', 'merge:1+SERVO BASE v1:1', 'pan_link', 'mid_link'),
          ('Revolute 3', 'Wrist rotation:1+WRIST v37:1', 'mid_link', 'head_link')]


def f2r(p):  # this design is Z-up in Fusion, like ROS: only cm -> m
    return [p[0] / 100.0, p[1] / 100.0, p[2] / 100.0]


def fv2r(v):
    return [v[0], v[1], v[2]]


def bodies(occ, out):
    for b in occ.bRepBodies:
        if b.isLightBulbOn and b.isVisible:
            out.append(b)
    for c in occ.childOccurrences:
        if c.isLightBulbOn:
            bodies(c, out)


def mat(occ):
    m = occ.transform2.asArray()
    return [list(m[0:4]), list(m[4:8]), list(m[8:12])]


def axis_from(A, B):
    RA = [r[:3] for r in A]; RB = [r[:3] for r in B]
    R = [[sum(RB[i][k] * RA[j][k] for k in range(3)) for j in range(3)] for i in range(3)]
    tA = [A[i][3] for i in range(3)]; tB = [B[i][3] for i in range(3)]
    t = [tB[i] - sum(R[i][k] * tA[k] for k in range(3)) for i in range(3)]
    ax = [R[2][1] - R[1][2], R[0][2] - R[2][0], R[1][0] - R[0][1]]
    s = math.sqrt(sum(a * a for a in ax)); ax = [a / s for a in ax]
    return R, t, ax, math.atan2(s / 2, (R[0][0] + R[1][1] + R[2][2] - 1) / 2)


def write_stl(path, tris):
    with open(path, 'wb') as f:
        f.write(b'neck_body export'.ljust(80, b' '))
        f.write(struct.pack('<I', len(tris)))
        for a, b, c in tris:
            u = [b[i] - a[i] for i in range(3)]; v = [c[i] - a[i] for i in range(3)]
            n = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]]
            l = math.sqrt(sum(x * x for x in n)) or 1.0
            f.write(struct.pack('<12fH', n[0] / l, n[1] / l, n[2] / l, *a, *b, *c, 0))


def run(_context: str):
    app = adsk.core.Application.get()
    design = adsk.fusion.Design.cast(app.activeProduct)
    root = design.rootComponent
    js = {j.name: j for j in root.allAsBuiltJoints}
    top = {o.name: o for o in root.occurrences}
    allo = {o.fullPathName: o for o in root.allOccurrences}
    orig = {n: js[n].jointMotion.rotationValue for n in js}
    data = {'fusion_joint_values_at_export_time': orig, 'joints': {}, 'links': {}}
    try:
        for n in js:
            js[n].jointMotion.rotationValue = 0.0
        adsk.doEvents()
        for jn, childpath, parent, child in JOINTS:
            j = js[jn]; o = allo[childpath]
            A = mat(o)
            j.jointMotion.rotationValue = 0.2; adsk.doEvents()
            B = mat(o)
            j.jointMotion.rotationValue = 0.0; adsk.doEvents()
            R, t, ax, ang = axis_from(A, B)
            g = j.geometry; p0 = [g.origin.x, g.origin.y, g.origin.z]
            res = [p0[i] - sum(R[i][k] * p0[k] for k in range(3)) - t[i] for i in range(3)]
            lim = j.jointMotion.rotationLimits
            data['joints'][jn] = {'parent': parent, 'child': child, 'origin_fusion_cm': p0, 'origin_ros_m': f2r(p0),
                                  'axis_fusion': ax, 'axis_ros': fv2r(ax), 'measured_angle': ang, 'residual_cm': res,
                                  'lower': lim.minimumValue if lim.isMinimumValueEnabled else None,
                                  'upper': lim.maximumValue if lim.isMaximumValueEnabled else None}
        bb_all = []; bodies(top['stand:1'], bb_all)
        zmin = min(b.boundingBox.minPoint.z for b in bb_all)
        base_origin_f = [0.0, 0.0, zmin]  # base_link sits on the floor under the Fusion origin
        data['base_origin_fusion_cm'] = base_origin_f
        frame = {'base_link': f2r(base_origin_f)}
        for jn, cp, parent, child in JOINTS:
            frame[child] = data['joints'][jn]['origin_ros_m']
        data['link_frame_world_ros_m'] = frame
        for ln, on in LINKS:
            occ = top[on]
            bl = []; bodies(occ, bl)
            mats = {}
            for b in bl:
                mats[b.material.name] = mats.get(b.material.name, 0) + 1
            pp = occ.getPhysicalProperties(adsk.fusion.CalculationAccuracy.HighCalculationAccuracy)
            c = pp.centerOfMass
            _, xx, yy, zz, xy, yz, xz = pp.getXYZMomentsOfInertia()
            _, p1, p2, p3 = pp.getPrincipalMomentsOfInertia()
            info = {'occ': on, 'n_bodies': len(bl), 'materials': mats, 'mass_kg': pp.mass, 'com_fusion_cm': [c.x, c.y, c.z],
                    'I_world_origin_kgcm2': [xx, yy, zz, xy, yz, xz], 'principal_kgcm2': [p1, p2, p3], 'volume_cm3': pp.volume}
            for q, tag in ((adsk.fusion.TriangleMeshQualityOptions.NormalQualityTriangleMesh, 'visual'),
                           (adsk.fusion.TriangleMeshQualityOptions.LowQualityTriangleMesh, 'collision')):
                tris = []; fo = frame[ln]
                for b in bl:
                    mc = b.meshManager.createMeshCalculator(); mc.setQuality(q)
                    tm = mc.calculate()
                    co = tm.nodeCoordinatesAsDouble; idx = tm.nodeIndices
                    pts = []
                    for i in range(0, len(co), 3):
                        r = f2r([co[i], co[i + 1], co[i + 2]]); pts.append([r[0] - fo[0], r[1] - fo[1], r[2] - fo[2]])
                    for i in range(0, len(idx), 3):
                        tris.append((pts[idx[i]], pts[idx[i + 1]], pts[idx[i + 2]]))
                write_stl(OUT + 'meshes/' + tag + '/' + ln + '.stl', tris)
                info['tris_' + tag] = len(tris)
            data['links'][ln] = info
    finally:
        for n in js:
            js[n].jointMotion.rotationValue = orig[n]
        adsk.doEvents()
    with open(OUT + 'config/fusion_export.json', 'w') as f:
        json.dump(data, f, indent=2)
