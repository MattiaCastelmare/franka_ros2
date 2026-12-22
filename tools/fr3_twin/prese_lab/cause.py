import json,glob,sys,re,collections,numpy as np
sys.path[:0]=['/ros2_ws/src/grasp_sim']; import lab_objects as L
from scipy.spatial.transform import Rotation as R
def sdist(name,p):
    b=9.
    for k,s,c,q,_ in L.LAB[name][4]:
        x=R.from_quat([q[1],q[2],q[3],q[0]]).as_matrix().T@(p-np.array(c))
        if k=='sphere': d=np.linalg.norm(x)-s[0]
        elif k=='cylinder': a=np.array([np.hypot(x[0],x[1])-s[0],abs(x[2])-s[1]]); d=min(max(a),0)+np.linalg.norm(np.maximum(a,0))
        else: a=abs(x)-np.array(s); d=min(a.max(),0)+np.linalg.norm(np.maximum(a,0))
        b=min(b,d)
    return 100*b
for pat in sys.argv[1:]:
    C=collections.Counter(); print('==',pat)
    for f in sorted(glob.glob(f'/ros2_ws/src/risultati/{pat}_[0-8].jsonl')+glob.glob(f'/ros2_ws/src/risultati/{pat}[0-7].jsonl')):
        log=open(f[:-1].replace('.json','.log') if 0 else f.replace('.jsonl','.log'),errors='replace').read()
        for r in map(json.loads,open(f)):
            T=np.array(r['tcp_obj'][0]) if r.get('tcp_obj') else None; d=sdist(r['object'],T) if T is not None else np.nan; g=r.get('last_grasp_obj') or r.get('grasp_obj'); dg=sdist(r['object'],np.array(g[0])) if g else np.nan
            ab=' '.join(r['aborts']); w=r.get('width_mm')
            c=('valida' if r['success'] and r['hand_force_max_n']<=.5 and r['bump_n']<30 else 'presa toccando la mano' if r['success'] and r['hand_force_max_n']>.5 else 'presa con urto' if r['success'] else 'mai chiusa' if not r.get('close_s') else 'chiusa lontano dall oggetto (>2 cm)' if d>2 else 'chiusa sull oggetto ma vuota' if (w or 0)<2 else 'persa dopo la presa'); C[c]+=1
            print('  %-14s %-34s TCP-solido %5.1f cm, larg %s, mano %.0f N, urto %.0f, chiude %s, incl %s'%(r['offer'][4:],c,d,w,r['hand_force_max_n'],r['bump_n'],r.get('close_s'),r['outcome'][:28]))
    print('  ',dict(C))
