"""Hand-eye refinement of the D455 from the recorded depth: the robot model (URDF collision meshes, FK of the recorded joints) aligned to
the measured D455 depth over many still poses (robust point-to-point ICP), the correction applied to camera_extrinsics.yaml.
As the KUKA's scripts/calib/fit_extrinsics.py, for the 7 joints of the FR3 (the Franka Hand is in the model, the D405 is not: its points
are among the 20 % farthest, dropped at every step)."""
import glob, sys, os, re, json, numpy as np, yaml, trimesh, xml.etree.ElementTree as ET
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from ament_index_python.packages import get_package_share_directory
from franka_thales_experiments.utils.robot_description import urdf_xml
from franka_thales_experiments.utils.urdf_chain import KinematicChain
X = urdf_xml(); root = ET.fromstring(X); rng = np.random.default_rng(0)
LINKS = {}
for link in root.findall('link'):
    c = link.find('collision')
    if c is None or c.find('geometry/mesh') is None: continue
    fn = c.find('geometry/mesh').get('filename'); pkg, rel = re.match(r'package://([^/]+)/(.*)', fn).groups()
    m = trimesh.load(os.path.join(get_package_share_directory(pkg), rel), force='mesh')
    o = c.find('origin'); xyz = np.array([float(v) for v in (o.get('xyz', '0 0 0') if o is not None else '0 0 0').split()])
    rpy = [float(v) for v in (o.get('rpy', '0 0 0') if o is not None else '0 0 0').split()]
    P = m.sample(4000) @ Rotation.from_euler('xyz', rpy).as_matrix().T + xyz
    LINKS[link.get('name')] = P
CH = {n: (None if n == 'fr3_link0' else KinematicChain.from_urdf(X, 'base', n)) for n in LINKS}   # base = fr3_link0
JOINTS = [f'fr3_joint{k}' for k in range(1, 8)]
e = yaml.safe_load(open(get_package_share_directory('franka_thales_experiments') + '/config/camera_extrinsics.yaml'))
R0 = Rotation.from_quat([e['rotation'][k] for k in 'xyzw']).as_matrix(); t0 = np.array([e['translation'][k] for k in 'xyz'])
def model(q):
    out = []
    for n, P in LINKS.items():
        if CH[n] is None: out.append(P); continue
        c = CH[n]; x = np.zeros(c.n_joints)
        for k, j in enumerate(JOINTS):
            if j in c.joint_names: x[c.joint_names.index(j)] = q[k]
        T = c.forward(x); out.append(P @ T[:3, :3].T + T[:3, 3])
    return np.vstack(out)
def cloud(f, stride=3):
    z = np.load(f); d = z['depth'][::stride, ::stride].astype(float) * 1e-3; K = z['K']
    v, u = np.mgrid[0:z['depth'].shape[0]:stride, 0:z['depth'].shape[1]:stride]
    ok = (d > 0.25) & (d < 2.6)
    x = (u[ok] - K[2]) * d[ok] / K[0]; y = (v[ok] - K[5]) * d[ok] / K[4]
    return np.c_[x, y, d[ok]], z['q']
def load(files):
    data = []
    for f in files:
        pc, q = cloud(f); M = model(q); data.append((pc, M, cKDTree(M)))
    return data
def resid(data, R, t, thr=0.15):
    out = []
    for pc, M, tree in data:
        pb = pc @ R.T + t
        d, _ = tree.query(pb, distance_upper_bound=thr); d = d[np.isfinite(d)]
        out.append(np.median(d) if len(d) > 200 else np.nan)
    return np.array(out)
def icp(data, R, t, iters=40):
    for it in range(iters):
        thr = max(0.02, 0.12 * (0.9 ** it))
        A, B = [], []
        for pc, M, tree in data:
            pb = pc @ R.T + t
            d, i = tree.query(pb, distance_upper_bound=thr); ok = np.isfinite(d)
            if ok.sum() < 200: continue
            keep = ok & (d <= np.percentile(d[ok], 80))
            A.append(pc[keep]); B.append(M[i[keep]])
        A, B = np.vstack(A), np.vstack(B)
        # Kabsch: find R, t with R A + t = B
        ca, cb = A.mean(0), B.mean(0); H = (A - ca).T @ (B - cb); U, S, Vt = np.linalg.svd(H)
        Dg = np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))]); R = Vt.T @ Dg @ U.T; t = cb - R @ ca
    return R, t
if __name__ == '__main__':
    day = sys.argv[1]
    files = sorted(glob.glob(f'/ros2_ws/src/experiment_logs/calib_frames/{day}_*.npz'))
    runs = sorted({os.path.basename(f)[:15] for f in files})
    if len(files) < 8: sys.exit(f'only {len(files)} still poses: at least 8 needed (REC_IMAGES=1, the arm still for 1 s in different poses)')
    if len(runs) == 1: print('ONE run only: fit and test on alternate poses of the same run')
    tr = files[::2] if len(runs) == 1 else [f for f in files if runs.index(os.path.basename(f)[:15]) % 2 == 0]; te = [f for f in files if f not in tr]
    print(day, len(files), 'frames,', len(runs), 'runs; fit on', len(tr), 'test on', len(te), flush=True)
    Dtr, Dte = load(tr), load(te)
    R, t = icp(Dtr, R0.copy(), t0.copy())
    dR = np.degrees(Rotation.from_matrix(R @ R0.T).magnitude()); dt = 100 * np.linalg.norm(t - t0)
    for name, D in (('fit', Dtr), ('test', Dte)):
        a, b = resid(D, R0, t0), resid(D, R, t)
        print(f'{name}: median model-depth distance {1000*np.nanmedian(a):.1f} mm -> {1000*np.nanmedian(b):.1f} mm (per frame p90 {1000*np.nanpercentile(a,90):.1f} -> {1000*np.nanpercentile(b,90):.1f})')
    print(f'correction: {dt:.1f} cm, {dR:.2f} deg; new t {np.round(t, 4).tolist()}')
    q = Rotation.from_matrix(R).as_quat()
    json.dump(dict(t=t.tolist(), q=q.tolist(), dt_cm=dt, dR_deg=dR, test_old_mm=1000 * float(np.nanmedian(a)), test_mm=1000 * float(np.nanmedian(b))), open(f'/ros2_ws/src/experiment_logs/calib_frames/fit_{day}.json', 'w'))
