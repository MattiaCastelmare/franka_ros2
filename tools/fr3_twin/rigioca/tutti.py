"""Every real FOLLOW longer than 5 s (the ones of the thesis table) on the twin, in the isolated containers. python3 tutti.py [names...]  CONT=fr3_g1,fr3_g2"""
import json,os,subprocess,sys,threading,time,numpy as np
H=os.path.dirname(os.path.abspath(__file__)); W=os.path.abspath(H+'/../../../risultati/rigioca'); os.makedirs(W+'/esiti',exist_ok=True)
SOFT='-p kd_ref:=10.0 -p kp_ref:=50.0 -p fb_lowpass_hz:=15.0'; POST=' -p posture_penalty:=0.2 -p joint4_low_margin_free:=true'
RUNS={'20261222_163209':'','20261222_164402':'','20261222_165731':SOFT,'20261222_190023':SOFT+POST,'20261223_095852':SOFT+POST,'20261223_100423':SOFT+POST}
def ordine(n):
    """/franka/joint_states of the real robot lists the joints 1 3 6 7 2 4 5: the columns of joints 1..7"""
    u=set(map(str,n)); assert len(u)==1,u; k=json.loads(u.pop()); return [k.index(f'fr3_joint{i}') for i in range(1,8)]
L=[]
for r,fol in RUNS.items():
    z=np.load(f'{W}/{r}_reale.npz'); J='/NS_1/franka/joint_states|'; t=z[J+'t']; q=z[J+'position'][:,ordine(z[J+'name'])]; P='/handover/grasp_phase|'; ph=[str(x).split('|')[0] for x in z[P+'data']]; tp=np.r_[z[P+'t'],t[-1]]
    c=[x for x,y in zip(z['/handover/command|t'],map(str,z['/handover/command|data'])) if y=='follow']; k=0
    for i,p in enumerate(ph):
        if p!='FOLLOW' or tp[i+1]-tp[i]<=5: continue
        t0=max(x for x in c if x<=tp[i]+.05)-.02
        L.append(dict(nome=f'{r[6:]}_{k}',run=r,t0=float(t0),secondi=float(tp[i+1]-t0),a=float(tp[i]),b=float(tp[i+1]),q0=','.join(f'{x:.4f}' for x in q[max(0,np.searchsorted(t,t0)-1)]),fol=fol)); k+=1
json.dump(L,open(W+'/lista.json','w'),indent=1)
if __name__=='__main__':
    want=sys.argv[1:]; Q=sorted([x for x in L if not want or x['nome'] in want],key=lambda x:-x['secondi']); lock=threading.Lock()
    def go(c):
        while True:
            with lock:
                if not Q: return
                x=Q.pop(0)
            s=time.time(); subprocess.run(['docker','exec',c,'bash','/ros2_ws/src/tools/fr3_twin/rigioca/uno.sh',x['nome'],x['run'],f"{x['t0']:.4f}",f"{x['secondi']:.2f}",x['q0'],x['fol']])
            print(time.strftime('%H:%M:%S'),c,x['nome'],f"{x['secondi']:.0f} s registrati in {time.time()-s:.0f} s",'ok' if os.path.exists(f"{W}/esiti/{x['nome']}.npz") else 'FALLITO',f'restano {len(Q)}',flush=True)
    T=[threading.Thread(target=go,args=(c,)) for c in os.environ.get('CONT','fr3_g1').split(',')]; [x.start() for x in T]; [x.join() for x in T]
