"""D455 aligned depth + joints from the FR3 runs recorded with REC_IMAGES=1 (zstd), one frame every ~2 s with the arm still.
As the KUKA's scripts/calib/extract_frames.py; runs on the host (calib_from_bags.sh). Up to 4 colour images a run go
to calib_frames/vis for draw_check.py."""
import sqlite3, glob, json, sys, struct, subprocess, numpy as np, os, cv2
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'experiment_logs', 'calib_frames')
JS = '/NS_1/joint_states'; JOINTS = [f'fr3_joint{k}' for k in range(1, 8)]; COLOR = '/camera/camera/color/image_raw'
os.makedirs(os.path.join(OUT, 'vis'), exist_ok=True)
def unz(b): return subprocess.run(['zstd', '-dc'], input=b, capture_output=True).stdout
def img(b):
    o = 4
    def al(n):
        nonlocal o; o += (-(o - 4)) % n
    sec, ns = struct.unpack_from('<iI', b, o); o += 8; l = struct.unpack_from('<I', b, o)[0]; o += 4 + l
    al(4); h, w = struct.unpack_from('<II', b, o); o += 8
    l = struct.unpack_from('<I', b, o)[0]; enc = b[o + 4:o + 4 + l - 1].decode(); o += 4 + l
    o += 1; al(4); step = struct.unpack_from('<I', b, o)[0]; o += 4; n = struct.unpack_from('<I', b, o)[0]; o += 4
    return sec + ns * 1e-9, h, w, enc, step, b[o:o + n]
def js(b):
    o = 4
    def al(n):
        nonlocal o; o += (-(o - 4)) % n
    sec, ns = struct.unpack_from('<iI', b, o); o += 8; l = struct.unpack_from('<I', b, o)[0]; o += 4 + l
    al(4); n = struct.unpack_from('<I', b, o)[0]; o += 4; names = []
    for _ in range(n):
        al(4); l = struct.unpack_from('<I', b, o)[0]; names.append(b[o + 4:o + 4 + l - 1].decode()); o += 4 + l
    al(4); n = struct.unpack_from('<I', b, o)[0]; o += 4; al(8); pos = struct.unpack_from(f'<{n}d', b, o)
    return sec + ns * 1e-9, dict(zip(names, pos))
def kinfo(b):
    for o in range(4, len(b) - 72, 4):
        k = struct.unpack_from('<9d', b, o)
        if 300 < k[0] < 1500 and k[1] == 0 and k[8] == 1.0 and k[3] == 0: return k
for run in sys.argv[1:]:
    f = glob.glob(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'experiment_logs', run, 'bag', '*.db3'))
    if not f: continue
    db = sqlite3.connect('file:' + f[0] + '?mode=ro', uri=True)
    tid = {n: i for i, n in db.execute('select id, name from topics')}
    if '/camera/camera/aligned_depth_to_color/image_raw' not in tid or JS not in tid: print(run, 'skip: no D455 depth in the bag (record with REC_IMAGES=1)'); continue
    K = kinfo(unz(db.execute('select data from messages where topic_id=? limit 1', (tid['/camera/camera/color/camera_info'],)).fetchone()[0]))
    # joints at ~10 Hz to find still stretches
    J = []
    for ts, d in db.execute('select timestamp, data from messages where topic_id=? order by timestamp', (tid[JS],)):
        if J and ts * 1e-9 - J[-1][0] < 0.1: continue
        t, q = js(unz(d))
        if all(k in q for k in JOINTS): J.append((ts * 1e-9, np.array([q[k] for k in JOINTS])))
    if len(J) < 20: print(run, 'few joints'); continue
    T = np.array([j[0] for j in J]); Q = np.array([j[1] for j in J])
    saved, last_t, last_q = 0, -1e9, None
    for i in range(5, len(J) - 5):
        still = np.max(np.abs(Q[i + 5] - Q[i - 5])) < 0.003       # < 0.2 deg in 1 s
        if not still or T[i] - last_t < 2.0: continue
        if last_q is not None and np.max(np.abs(Q[i] - last_q)) < 0.05 and T[i] - last_t < 20: continue   # a new pose, or 20 s later
        r = db.execute('select data from messages where topic_id=? and timestamp>=? order by timestamp limit 1', (tid['/camera/camera/aligned_depth_to_color/image_raw'], int(T[i] * 1e9))).fetchone()
        if not r: continue
        st, h, w, enc, step, d = img(unz(r[0]))
        depth = np.frombuffer(d[:h * step], np.uint16).reshape(h, step // 2)[:, :w]
        np.savez_compressed(f'{OUT}/{run[13:]}_{saved:03d}.npz', depth=depth, q=Q[i], K=np.array(K), t=st)
        if saved % 5 == 0 and saved < 20 and COLOR in tid:
            r = db.execute('select data from messages where topic_id=? and timestamp>=? order by timestamp limit 1', (tid[COLOR], int(T[i] * 1e9))).fetchone()
            if r:
                _, ch, cw, cenc, cstep, cd = img(unz(r[0])); im = np.frombuffer(cd[:ch * cstep], np.uint8).reshape(ch, cstep)[:, :3 * cw].reshape(ch, cw, 3)
                cv2.imwrite(f'{OUT}/vis/{run[13:]}_{saved:03d}.png', im if cenc == 'bgr8' else im[..., ::-1])
                json.dump(dict(K=list(K), q=Q[i].tolist()), open(f'{OUT}/vis/{run[13:]}_{saved:03d}.json', 'w'))
        saved += 1; last_t, last_q = T[i], Q[i]
    print(run, 'frames', saved, flush=True)
