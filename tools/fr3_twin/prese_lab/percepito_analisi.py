import numpy as np,json,sys,os
from scipy.spatial.transform import Rotation as R
X=sys.argv[1]; print('offerta            esito | centro visto - vero cm (base xyz) | presa: distanza dal SOLIDO vero cm (negativa=dentro) , spostamento base xyz dal centro | eta')
sys.path[:0]=['/ros2_ws/src/grasp_sim']; import lab_objects as L
def sdist(name,p):
    b=9.
    for k,s,c,q,_ in L.LAB[name][4]:
        Q=R.from_quat([q[1],q[2],q[3],q[0]]).as_matrix(); x=Q.T@(p-np.array(c))
        if k=='sphere': d=np.linalg.norm(x)-s[0]
        elif k=='cylinder': a=np.array([np.hypot(x[0],x[1])-s[0],abs(x[2])-s[1]]); d=min(max(a),0)+np.linalg.norm(np.maximum(a,0))
        else: a=abs(x)-np.array(s); d=min(a.max(),0)+np.linalg.norm(np.maximum(a,0))
        b=min(b,d)
    return b
for i in range(8):
    f=f'/ros2_ws/src/risultati/perc_{X}{i}.npz'
    if not os.path.exists(f) or not os.path.exists(f'/ros2_ws/src/risultati/{X}{i}.jsonl'): continue
    z=np.load(f); o=z['obj']; g=z['grasp']; c=z['cen']; tc=z['tcp']
    for r in map(json.loads,open(f'/ros2_ws/src/risultati/{X}{i}.jsonl')):
        t={}
        for a,b,*_ in r['phases']: t.setdefault(b,a)
        d0=r['sim_t0']+t.get('APPROACH',5); d1=r['sim_t0']+t.get('CLOSE',7); O=lambda s:o[np.argmin(abs(o[:,0]-s))]
        cc=c[(c[:,0]>d0-1)&(c[:,0]<d0)]; e=np.array([x[1:4]-O(x[0])[1:4] for x in cc]) if len(cc) else np.full((1,3),np.nan)
        gg=g[(g[:,0]>d0-.6)&(g[:,0]<d0+.05)]; sd=[]; of=[]
        for x in gg: q=O(x[0]); Q=R.from_quat(q[4:8]).as_matrix(); sd.append(100*sdist(r['object'],Q.T@(x[2:5]-q[1:4]))); of.append(100*(x[2:5]-q[1:4]))
        st=100*sdist(r['object'],np.array(r['tcp_obj'][0])) if r.get('tcp_obj') else np.nan; mv=100*np.linalg.norm(O(d1)[1:4]-O(d0)[1:4])
        print('%-14s %-5s | %s | %s %s | pinza chiusa a %.1f cm dal solido, oggetto mosso %.1f cm in discesa | centro vero %s'%(r['offer'][4:],'PRESO' if r['success'] else 'no',(100*np.median(e,0)).round(1),np.round(np.median(sd),1) if sd else None,np.median(of,0).round(1) if of else None,st,mv,(100*O(d0)[1:4]).round(0)))
