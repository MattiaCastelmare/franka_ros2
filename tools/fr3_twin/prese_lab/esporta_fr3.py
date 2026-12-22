"""22/12: a run of the FR3 in the same format as dati_run_kuka/segnali (script/esporta.py), read with leggi.Run. The 1 kHz joints at 250 Hz, as the
KUKA's; no images. In the container: python3 esporta_fr3.py <run folder> <out.npz>"""
import json, sys
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
def flat(m, pre=''):
    """(name, value) of every leaf: scalars, strings, arrays of numbers; lists of messages become arrays of their leaves."""
    for f in m.get_fields_and_field_types():
        v = getattr(m, f); n = pre + f
        if hasattr(v, 'get_fields_and_field_types'):
            if set(v.get_fields_and_field_types()) == {'sec', 'nanosec'}: yield n, v.sec + v.nanosec * 1e-9
            else: yield from flat(v, n + '.')
        elif isinstance(v, (bool, int, float, str)): yield n, v
        elif isinstance(v, bytes): yield n, v[0] if len(v) == 1 else list(v)
        else:
            v = list(v)
            if v and hasattr(v[0], 'get_fields_and_field_types'):
                L = [dict(flat(x)) for x in v]
                for k in L[0]: yield n + '[].' + k, [d[k] for d in L]
            elif v and isinstance(v[0], str): yield n, json.dumps(v)
            else: yield n, v



r = rosbag2_py.SequentialCompressionReader()
r.open(rosbag2_py.StorageOptions(uri=sys.argv[1] + '/bag', storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
ty = {t.name: t.type for t in r.get_all_topics_and_types() if 'Image' not in t.type and t.name not in ('/tf', '/tf_static')}
r.set_filter(rosbag2_py.StorageFilter(topics=list(ty)))
C, T, V, seen = {k: get_message(v) for k, v in ty.items()}, {}, {}, {}
while r.has_next():
    k, b, t = r.read_next()
    seen[k] = seen.get(k, -1) + 1
    if k in ('/NS_1/franka/joint_states', '/NS_1/qddot_nom', '/NS_1/torque_cmd', '/ruckig_follower/joint_states') and seen[k] % 4:
        continue
    i = len(T.setdefault(k, []))
    for f, v in flat(deserialize_message(b, C[k])):
        V.setdefault(k, {}).setdefault(f, {})[i] = v
    T[k].append(t * 1e-9)
res, info = {}, {}
for tn in T:
    info[tn] = dict(type=ty[tn], n=len(T[tn]), illeggibili=0); res[f'{tn}|t'] = np.array(T[tn])
    for k, D in V.get(tn, {}).items():
        x = [D.get(j) for j in range(len(T[tn]))]
        if any(isinstance(q, list) for q in x):
            x = [q if isinstance(q, list) else [] for q in x]; n = np.array([len(q) for q in x], np.int32)
            a = np.array([w for q in x for w in q]); a = a.astype(np.float32) if a.dtype == np.float64 and 'stamp' not in k else a
            if len(set(n)) == 1 and n[0]: res[f'{tn}|{k}'] = a.reshape(len(x), -1)
            else: res[f'{tn}|{k}'] = a; res[f'{tn}|{k}#n'] = n
        elif any(isinstance(q, str) for q in x): res[f'{tn}|{k}'] = np.array([q or '' for q in x])
        else: res[f'{tn}|{k}'] = np.array([np.nan if q is None else q for q in x])
res['info'] = np.array(json.dumps(info)); np.savez_compressed(sys.argv[2], **res); print(sys.argv[2], len(info), 'topic')
