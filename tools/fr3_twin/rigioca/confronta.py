"""24/12/2026: the follow of the FR3 on the twin against the real robot, on the same recorded hands (22-23/12). The delay with the measure of the
thesis table (confronto_kuka_fr3.run: windows of 4 s with the hand moving >= 8 cm, the shift with the smallest shape error), the same windows in
both. Tool from the joints (FK, fr3_hand_tcp) in both; the real one also from /handover/end_effector_state (the table's)."""
import glob,json,os,subprocess,sys,numpy as np
from scipy.signal import savgol_filter
sys.path[:0]=['/ros2_ws/src/franka_thales_experiments',os.path.dirname(os.path.abspath(__file__))]
from franka_thales_experiments.utils.urdf_chain import KinematicChain
from tutti import ordine
W=os.path.abspath(os.path.dirname(os.path.abspath(__file__))+'/../../../risultati/rigioca'); FS=60.; L=json.load(open(W+'/lista.json'))
U=subprocess.run(['xacro','/ros2_ws/install/franka_description/share/franka_description/robots/fr3/fr3.urdf.xacro','hand:=true'],capture_output=True,text=True).stdout
CH=KinematicChain.from_urdf(U,'base','fr3_hand_tcp')
def fk(Q):
    o=np.zeros((len(Q),3)); q=np.zeros(CH.n_joints)
    for i,x in enumerate(Q): q[:7]=x; o[i]=CH.forward(q)[:3,3]
    return o
def grid(t,X,s): return np.c_[[np.interp(s,t,X[:,i]) for i in range(X.shape[1])]].T
def finestre(te,E,th,P,a,b):
    """(start, delay, shape error [cm]) of every window, as in confronto_kuka_fr3.run"""
    s=np.arange(a+2.,b-.1,1/FS); out={}
    if len(s)<150: return out
    k=np.clip(np.searchsorted(th,s),1,len(th)-1); seen=np.minimum(abs(s-th[k-1]),abs(th[k]-s))<.1
    X,Y=grid(te,E,s),savgol_filter(grid(th,P,s),13,2,axis=0)
    for w in range(0,len(s)-240,120):
        z=slice(w,w+240)
        if not seen[z].all() or np.ptp(Y[z],axis=0).max()<.08: continue
        best=[]
        for d in range(60):
            if w+240+d>len(s): break
            D=X[w+d:w+240+d]-Y[z]; best.append(np.median(np.linalg.norm(D-np.median(D,0),axis=1)))
        if len(best)>=40: d=int(np.argmin(best)); out[w]=(d/FS,100*best[d])
    return out
R=[];TT=[]; cache={}
for x in L:
    f=f"{W}/esiti/{x['nome']}.npz"
    if not os.path.exists(f): print(x['nome'],'manca'); continue
    if x['run'] not in cache: cache[x['run']]=np.load(f"{W}/{x['run']}_reale.npz")
    z=cache[x['run']]; g=np.load(f); t0,a,b=x['t0'],x['a'],x['b']
    h='/handover/hand_state|'; ok=z[h+'position_valid'].astype(bool); th=z[h+'t'][ok]-t0; P=np.c_[z[h+'palm_position.x'],z[h+'palm_position.y'],z[h+'palm_position.z']][ok]
    e='/handover/end_effector_state|'; ok=z[e+'valid'].astype(bool)&np.isfinite(z[e+'position.x']); te=z[e+'t'][ok]-t0; E=np.c_[z[e+'position.x'],z[e+'position.y'],z[e+'position.z']][ok]
    j='/NS_1/franka/joint_states|'; tj=z[j+'t']-t0; m=(tj>-1)&(tj<b-t0+1.5); tj=tj[m][::2]; Xr=fk(z[j+'position'][:,ordine(z[j+'name'])][m][::2])
    J=g['J']; H=g['H']; T=g['T']; hv=H[:,4]>0; ph=[(float(p.split(' ',1)[0]),p.split(' ',1)[1].split('|')[0]) for p in g['phases']]
    s=np.arange(a-t0+.3,b-t0-.1,.02); pt=np.array([p[0] for p in ph]); fol=np.array([ph[max(0,np.searchsorted(pt,u,side='right')-1)][1]=='FOLLOW' for u in s])
    d=100*np.linalg.norm(grid(J[:,0],J[:,1:4],s)-grid(tj,Xr,s),axis=1)[fol]
    c='/handover/tcp_target|'; kk=[k for k in z.files if k.startswith(c) and 'position' in k]; tr=z[c+'t']-t0; TR=np.c_[[z[k] for k in sorted(kk)]].T
    dt=100*np.linalg.norm(grid(T[:,0],T[:,1:4],s)-grid(tr,TR,s),axis=1)[fol]
    dee=100*np.median(np.linalg.norm(grid(te,E,s)-grid(tj,Xr,s),axis=1))
    # the same recorded hand; its arrival at the brain in both
    A,Bj,G=finestre(te,E,th,P,a-t0,b-t0),finestre(tj,Xr,th,P,a-t0,b-t0),finestre(J[:,0],J[:,1:4],H[hv][:,0],H[hv][:,1:4],a-t0,b-t0)
    W_=sorted(set(A)&set(Bj)&set(G)); R+=[(x['nome'],w,*A[w],*Bj[w],*G[w]) for w in W_]; TT+=[(x['nome'],*v) for v in zip(d,dt)]
    r=np.array([v[2:] for v in R if v[0]==x['nome']],float).reshape(-1,6)
    print(f"{x['nome']}: FOLLOW gemello {100*fol.mean():.0f} % | tool med {np.median(d):.2f} p90 {np.percentile(d,90):.2f} cm | bersaglio med {np.median(dt):.2f} p90 {np.percentile(dt,90):.2f} cm | tabella-giunti {dee:.2f} cm | finestre {len(W_)}/{len(A)}"
          +(f" ritardo vero {np.median(r[:,0]):.3f} (giunti {np.median(r[:,2]):.3f}) gemello {np.median(r[:,4]):.3f}" if len(r) else ''),flush=True)
r=np.array([v[2:] for v in R],float); D=np.array([v[1] for v in TT]); DT=np.array([v[2] for v in TT]); df=r[:,4]-r[:,2]
print(f"\nTUTTE: {len(r)} finestre in {len({v[0] for v in R})} inseguimenti\n ritardo mediano: robot {np.median(r[:,0]):.3f} (tabella), {np.median(r[:,2]):.3f} (giunti) | gemello {np.median(r[:,4]):.3f} s\n medie: {r[:,0].mean():.3f} {r[:,2].mean():.3f} | {r[:,4].mean():.3f}"
      f"\n differenza finestra per finestra (gemello - robot, giunti): mediana {1000*np.median(df):.0f} ms, media {1000*df.mean():.0f}, |.| mediana {1000*np.median(abs(df)):.0f}, entro 50 ms {100*np.mean(abs(df)<=.051):.0f} %"
      f"\n scarto dalla mano tolto il ritardo: robot {np.median(r[:,1]):.2f} (giunti {np.median(r[:,3]):.2f}) gemello {np.median(r[:,5]):.2f} cm\n tool gemello-vero: mediana {np.median(D):.2f} p90 {np.percentile(D,90):.2f} cm su {len(D)*.02:.0f} s | bersaglio del cervello: mediana {np.median(DT):.2f} p90 {np.percentile(DT,90):.2f} cm")
json.dump([list(map(str,v[:1]))+[float(q) for q in v[1:]] for v in R],open(W+'/finestre.json','w'))
