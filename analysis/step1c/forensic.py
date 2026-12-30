import numpy as np,json,sys,math,base64,zlib
from pathlib import Path
from scipy.ndimage import label
def rows(p):
 return [json.loads(l) for l in p.open()]
def inspect(f):
 e=f/'episode'
 tr=rows(e/'truth.jsonl')
 t=np.array([i[0]/1e9 for i in tr])
 p=np.array([i[1]['mogi_bot'] for i in tr])
 tf=rows(e/'tf.jsonl')
 ts=np.array([i['tf_ns']/1e9 for i in tf])
 a=json.loads(((f if (f/'alignment.json').exists() else f/'offline_hold')/'alignment.json').read_text())
 r=a['world_to_map_yaw_rad'];c,s=np.cos(r),np.sin(r)
 R=np.array([[c,-s],[s,c]]);T=a['world_to_map_translation_xy_m']
 est=(np.array([i['map_base'][:2] for i in tf])-T)@R
 err=np.linalg.norm(est-p[np.minimum(len(p)-1,t.searchsorted(ts)),:2],axis=1)
 print(f.name,'tf error median/max/last',np.median(err),max(err),err[-1])
 print("maxerr time",ts[err.argmax()]); cmd=rows(e/"commands.jsonl")
 if f.name=="401003":
  for sec in [69,70,72,74,76,90,148]:
   j=np.argmin(abs(ts-sec));print(sec,p[np.argmin(abs(t-sec)),:2],err[j],[(i["vx"],i["wz"]) for i in cmd if sec<=i["sim_ns"]/1e9<sec+1][:1])
 for key in tr[0][1]:
  if key=='mogi_bot':continue
  b=np.array([i[1][key][:2] for i in tr]);delta=b-p[:,:2]
  x,y=(delta[:,0]+1j*delta[:,1])*np.exp(-1j*p[:,3]),None
  x,y=x.real,x.imag
  def gap(l,w,dx=0,dy=0):return np.hypot(np.maximum(abs(x-dx)-l,0),np.maximum(abs(y-dy)-w,0))-.2
  fp=gap(.22,.19)
  real=np.minimum.reduce([gap(.2,.1),gap(.1,.025,0,.15),gap(.1,.025,0,-.15),gap(.015,.015,.225)])
  print(key,'min URDF',real.min())
  for k in np.where(np.diff(np.r_[False,fp<0,False]))[0].reshape(-1,2):
   i=k[0]+np.argmin(fp[slice(*k)])
   def vel(v):return np.round((v[i+2,:2]-v[i-2,:2])/(t[i+2]-t[i-2]),3)
   print('overlap',t[k[0]],t[k[1]-1],t[i],round(np.degrees(np.arctan2(y[i],x[i])),2),vel(p),vel(b),real[i],p[i,:2])
 if f.name!='401003':return
 od=rows(e/'nav_diagnostic/odom_pose.jsonl')
 ti=min(od,key=lambda o:abs(o['receive_monotonic_ns']-27804143115464))['header_stamp_ns']
 print('decision',ti,tr[np.argmin(abs(t-ti/1e9))],tf[np.argmin(abs(ts-ti/1e9))])
 goal=np.array([5.84,8.07]);print('goal world',(goal-T)@R)
 for layer in ('map','global'):
  a=rows(e/(layer+'.jsonl'))
  for stamp,_,w,h,res,o,raw in sorted(a,key=lambda x:abs(x[0]-ti))[:2]:
   g=np.frombuffer(zlib.decompress(base64.b64decode(raw)),dtype='i1').reshape(h,w)
   ij=np.floor((np.array([[5.08,11.72],goal])-o[:2])/res).astype(int)[:,::-1]
   lab,_=label((g>=0)&(g<99))
   print(layer,stamp,'cost,component,size',[(g[tuple(j)],lab[tuple(j)],(lab==lab[tuple(j)]).sum()) for j in ij])
   if layer=="map":
    from scipy.ndimage import distance_transform_edt
    for radius in [.18,.20,.21]:
     cc,_=label((distance_transform_edt(g!=100)*res>radius)&(g>=0));print(radius,[cc[tuple(j)] for j in ij])
for path in sys.argv[1:]:inspect(Path(path))
