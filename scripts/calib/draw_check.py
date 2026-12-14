import glob, json, sys, numpy as np, cv2
# 30/11: the day as argument (calib_from_bags.sh calls it and opens the image); red = calibration in use, green = the new fit
DAY = sys.argv[1] if len(sys.argv) > 1 else '20261125'
sys.argv = ['x']; exec(open('/ros2_ws/src/scripts/calib/fit_extrinsics.py').read().split("if __name__ == '__main__':")[0])
fit = json.load(open(f'/ros2_ws/src/experiment_logs/calib_frames/fit_{DAY}.json'))
Rn = Rotation.from_quat(fit['q']).as_matrix(); tn = np.array(fit['t'])
c0 = KinematicChain.from_urdf(X, 'base', 'fr3_hand_tcp'); cols = [c0.joint_names.index(j) for j in JOINTS]
tiles = []
for f in sorted(glob.glob(f'/ros2_ws/src/experiment_logs/calib_frames/vis/{DAY}_*.png')):
    im = cv2.imread(f); m = json.load(open(f[:-4] + '.json')); K = m['K']; q = np.array(m['q'])
    x = np.zeros(c0.n_joints); x[cols] = q; T = c0.forward(x)
    M = model(q)[::25]
    for (R, t, col) in ((R0, t0, (0, 0, 255)), (Rn, tn, (0, 255, 0))):
        def pr(p):
            c = R.T @ (p - t); return int(K[0] * c[0] / c[2] + K[2]), int(K[4] * c[1] / c[2] + K[5])
        for p in M: cv2.circle(im, pr(p), 1, col, -1)
        tip = T[:3, 3]; cv2.circle(im, pr(tip), 7, col, 2)
    cv2.putText(im, 'red = old calibration, green = new', (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
    tiles.append(cv2.resize(im, (im.shape[1] // 2, im.shape[0] // 2)))
if not tiles: sys.exit('no colour images of that day: nothing drawn')
while len(tiles) % 2: tiles.append(np.zeros_like(tiles[0]))
cv2.imwrite(f'/ros2_ws/src/experiment_logs/calib_frames/vis/grid_{DAY}.jpg', np.vstack([np.hstack(tiles[i:i + 2]) for i in range(0, len(tiles), 2)]))
