"""The real motion of the six FR3 sessions replayed on the twin (joints, tool, hand, phases, commands, target), from the extracted signals:
risultati/rigioca/RUN_reale.npz. On the lab PC, inside the container."""
import numpy as np,sys,os
D='/ros2_ws/src/experiment_logs/dati_run_fr3/segnali/franka_voice_'; O='/ros2_ws/src/risultati/rigioca/'
for r in ('20261222_163209','20261222_164402','20261222_165731','20261222_190023','20261223_095852','20261223_100423'):
    z=np.load(D+r+'.npz'); K=z.files; w={}
    for t in ('/NS_1/franka/joint_states','/handover/end_effector_state','/handover/hand_state','/handover/grasp_phase','/handover/command','/handover/tcp_target'):
        for k in K:
            if k.startswith(t+'|') and not any(s in k for s in ('effort','covariance','#n','landmark')): w[k]=z[k]
    np.savez_compressed(O+r+'_reale.npz',**w)
    ph=[str(x).split('|')[0] for x in z['/handover/grasp_phase|data']]; t=z['/handover/grasp_phase|t']; c=list(zip(z['/handover/command|t'],map(str,z['/handover/command|data'])))
    print('##',r,'t0',round(float(t[0]),1)); a=t[0]
    print('  fasi',' '.join(f'{x}@{y-a:.1f}' for x,y in zip(ph,t))[:1500]); print('  comandi',' '.join(f'{x}@{y-a:.1f}' for y,x in c)[:700])
print([k for k in w][:40])
