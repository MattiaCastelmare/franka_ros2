import csv, json, re, sys, numpy as np
for cell in sys.argv[1:]:
    ep = json.load(open(cell + '/run_manifest_sim.json'))['episode']; t0 = ep['t_start_sim']; t1 = ep['t_end_sim']
    R = list(csv.DictReader(open(cell + '/campaign_diag.csv')))
    t = np.array([float(r['t']) for r in R]); m = (t >= t0) & (t <= t1)
    nspd = np.array([float(r['n_spd']) for r in R])[m]; sspd = np.array([float(r['slack_spd']) for r in R])[m]
    sobs = np.array([float(r['slack_obs']) for r in R])[m]; tt = t[m] - t0
    tp = []
    for ln in open(cell + '/launch.log', errors='replace'):
        if 'CBFDIAG t=' in ln:
            a = re.search(r'CBFDIAG t=([-\d.]+)', ln); b = re.search(r' tppc=([-\d.]+)/', ln)
            if a and b and t0 <= float(a.group(1)) <= t1: tp.append((float(a.group(1)) - t0, float(b.group(1))))
    tp = np.array(tp); w = np.interp(tt, tp[:, 0], tp[:, 1])
    act = w > 0.05; hi = w >= 0.5
    print(cell.split('/')[-1], 'ticks', m.sum(), '| spd rows present %.1f%% (when w>0.05: %.1f%%, w>=0.5: %.1f%%) | slack_spd>1e-3 %.1f%% (w>=0.5: %.1f%%) max %.2f | obs slack>1e-3 %.1f%%' % (
        100 * np.mean(nspd > 0), 100 * np.mean(nspd[act] > 0), 100 * np.mean(nspd[hi] > 0), 100 * np.mean(sspd > 1e-3),
        100 * np.mean(sspd[hi] > 1e-3), sspd.max(), 100 * np.mean(sobs > 1e-3)))
