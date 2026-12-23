# one twin with the force log: python3 diag.py LABEL OBJECT SEED DOMAIN CPUS   (settings of variant DA in diagA.json)
import json, os, sys, subprocess, re
os.chdir(os.path.expanduser('~/Git/franka_ros2')); lab,o,seed,dom,cpu=sys.argv[1:6]
src=open('tools/fr3_twin/prese_lab/vasca.py').read(); ns={}
i=src.index("B = ('-p confirm"); j=src.index("HOST_RESERVE = "); exec(src[i:j],ns)
v=json.load(open('tools/fr3_twin/prese_lab/diagA.json'))[0]
e=dict(os.environ, GRASP_SIM_LAB_OFFERS='/ros2_ws/src/tools/fr3_twin/prese_lab/offerte_lab_165731.json', GRASP_SIM_FLOOR_Z='-0.95', GRASP_SIM_OFFER_AT_TAKE='1',
  EXTRA=ns['B']+v['brain'], FOLLOWER_EXTRA=ns['K'], POSE_PLUS=v['pose'], SEME=seed, GRASP_SIM_FORCE_LOG=f'/ros2_ws/src/risultati/forza_{lab}.txt', **v['env'])
for k in sys.argv[6:]:
    a,b=k.split('=',1)
    if a=='BRAIN': e['EXTRA']+=' '+b
    elif a=='POSE': e['POSE_PLUS']+=' '+b
    else: e[a]=b
subprocess.run(['tools/fr3_twin/prova_lab.sh',lab,dom,cpu,'base',o],env=e)
