import rosbag2_py,numpy as np,cv2,sys
sys.path[:0]=['/ros2_ws/src/grasp_sim']
import lab_objects as L
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
T0=1797955000.; C='/d405/d405/color/image_raw/compressed'; Z='/d405/d405/aligned_depth_to_color/image_raw/compressedDepth'; K='/d405/d405/color/camera_info'
r=rosbag2_py.SequentialCompressionReader(); r.open(rosbag2_py.StorageOptions(uri='/ros2_ws/src/experiment_logs/franka_voice_20261222_165731/bag',storage_id='sqlite3'),rosbag2_py.ConverterOptions('','')); r.set_filter(rosbag2_py.StorageFilter(topics=[C,Z,K])); ty={t.name:get_message(t.type) for t in r.get_all_topics_and_types() if t.name in (C,Z,K)}
want={l:s for l,_,_,s in L.OFFERS}; N={l:{} for l in want}; Kc=None
while r.has_next():
    k,b,t=r.read_next(); t=t*1e-9-T0
    if k==K and Kc is None: Kc=np.array(deserialize_message(b,ty[k]).k).reshape(3,3); continue
    if k in (C,Z):
        for l,s in want.items():
            if abs(t-s)<.12 and (k not in N[l] or abs(t-s)<abs(N[l][k][0]-s)): N[l][k]=(t,b)
# chords read on the pictures (tile 400 x 300), with where to take the distance
CH={'nastro':[('altezza',(135,197),(145,255),(170,220)),('diametro',(135,199),(222,192),(175,222))],'palla':[('diametro',(161,222),(243,222),(205,225))],'tazza_manico':[('diametro',(173,208),(252,208),(178,212))],'telefono':[('lunghezza',(86,240),(232,215),(150,230)),('larghezza',(97,206),(108,272),(140,235))],
 'carte':[('lunghezza',(147,247),(210,180),(195,225)),('larghezza',(147,247),(185,280),(180,240))],'cavalletto':[('visibile',(138,228),(214,230),(175,229)),('diametro',(170,217),(170,241),(170,229))],'penna':[('visibile',(142,238),(278,196),(200,219)),('diametro',(200,214),(203,224),(201,219))],'airpods_palmo':[('lungo',(206,186),(253,188),(229,187)),('largo',(229,174),(230,200),(229,187))],
 'airpods_dita':[('lungo',(155,174),(186,230),(170,200))],'bottiglia':[('diametro',(82,226),(150,180),(112,208)),('visibile',(97,180),(205,290),(130,225))]}
for l,cs in CH.items():
    im=cv2.imdecode(np.frombuffer(bytes(deserialize_message(N[l][C][1],ty[C]).data),np.uint8),1); d=cv2.imdecode(np.frombuffer(bytes(deserialize_message(N[l][Z][1],ty[Z]).data)[12:],np.uint8),-1).astype(float)*1e-3; f=im.shape[1]/400.
    if np.median(d[d>0])>3: d*=.1
    for n,a,b,c in cs:
        x,y=int(c[0]*f),int(c[1]*f); w=d[y-6:y+7,x-6:x+7]; w=w[(w>.05)&(w<.7)]; z=np.median(w) if len(w)>10 else np.nan; print('%-14s %-10s %.1f cm (distanza %.0f cm)'%(l,n,100*np.hypot(a[0]-b[0],a[1]-b[1])*f*z/Kc[0,0],100*z))
