import numpy as np
import json
from pathlib import Path
from collections import Counter
def rows(p):
 return [json.loads(l) for l in p.open() if l.startswith('{')]
def review(f):
 e=f/'episode'
 tr=[json.loads(l) for l in (e/'truth.jsonl').open()]
 t=np.array([i[0]/1e9 for i in tr])
 p=np.array([i[1]['mogi_bot'] for i in tr])
 tf=rows(e/'tf.jsonl')
 ts=np.array([i['tf_ns']/1e9 for i in tf])
 a=json.loads((f/'alignment.json').read_text())
 r=a['world_to_map_yaw_rad'];c,s=np.cos(r),np.sin(r)
 R=np.array([[c,-s],[s,c]]);T=a['world_to_map_translation_xy_m']
 est=(np.array([i['map_base'][:2] for i in tf])-T)@R
 err=np.linalg.norm(est-np.column_stack([np.interp(ts,t,v) for v in p[:,:2].T]),axis=1)
 valid=(ts>=t.min())&(ts<=t.max())
 out=dict(max_tf_m=err[valid].max(),max_tf_time=ts[valid][err[valid].argmax()],tf_samples=int(valid.sum()))
 for key in tr[0][1]:
  if key=='mogi_bot':continue
  b=np.array([i[1][key][:2] for i in tr]);delta=b-p[:,:2]
  v=(delta[:,0]+1j*delta[:,1])*np.exp(-1j*p[:,3])
  def gap(l,w,dx=0,dy=0):return np.hypot(np.maximum(abs(v.real-dx)-l,0),np.maximum(abs(v.imag-dy)-w,0))-.2
  g=np.minimum.reduce([gap(.2,.1),gap(.1,.025,0,.15),gap(.1,.025,0,-.15),gap(.015,.015,.225),gap(.05,.05)])
  out[key]=dict(min_gap_m=g.min(),time=t[g.argmin()],red=int((g<0).sum()))
 events=rows(e/'motion.log')
 out['events']=Counter(x['event'] for x in events)
 pauses=[]
 for name in ('aisle','cross'):
  a=[x['sim_s'] for x in events if x['body']==name and x['event']=='DWELL']
  b=[x['sim_s'] for x in events if x['body']==name and x['event']=='RESUME']
  pauses.extend(y-x for x,y in zip(a,b))
 out['pause_s']=[min(pauses),max(pauses)]
 out['heartbeats']=Counter(x['live'] for x in rows(e/'contact_health.jsonl'))
 return out
print(json.dumps({p.name:review(p) for p in sorted(Path('runs/step1d_calib').glob('40300?'))},indent=2))
