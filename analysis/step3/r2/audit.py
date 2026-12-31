import json,base64,zlib,csv,re,math
from pathlib import Path
import numpy as np
from scipy.ndimage import label,distance_transform_edt
D=Path('runs/step3_multiseed/batch3a')
O=Path(__file__).parent
def rows(p):
 with p.open() as f:
  for l in f: yield json.loads(l)
def until(p,t):
 for v in rows(p):
  if v[0]>t: break
  yield v
def grid(v):
 return np.frombuffer(zlib.decompress(base64.b64decode(v[-1])),dtype='i1').reshape(v[3],v[2])
def save(name,data):
 (O/name).write_text(json.dumps(data,indent=2,ensure_ascii=False,allow_nan=False,default=lambda x:x.tolist())+'\n')
maps={};info={}
for k in (431105,431004,431020,431019,431010,431015,431002,431017,431003,431018):
 p=D/str(k)/'episode'
 a=list(rows(p/'nav_diagnostic/observer_clock_anchors.jsonl'))
 n=int(re.search(r'phase=request session=\S+ decision=1 ns=(\d+)',(p/'explorer.log').read_text())[1])
 assert a[0]['receive_monotonic_ns']<=n<=a[-1]['receive_monotonic_ns']
 t=np.interp(n,[v['receive_monotonic_ns'] for v in a],[v['latest_clock_ns'] for v in a])
 m=list(until(p/'map.jsonl',t));v=m[0]; g=grid(v); maps[k]=(g,v[5][:2])
 j=info[k]=dict(request_ns_est=t,first_map=v[:-1],counts=[int((g==c).sum()) for c in (0,100,-1)],distinct_before_request=len({x[-1] for x in m}))
 truth=list(until(p/'truth.jsonl',v[0]+30000000))
 j['truth']=[q for q in truth if q[0]>=v[0]-2e9]
 j['at_map']=min(truth,key=lambda q:abs(v[0]-q[0]))
 j['poses_range']={s:[fn([q[1][s] for q in j['truth']],axis=0) for fn in (np.min,np.max)] for s in truth[-1][1]}
 goals=json.loads((p/'decision_1.json').read_text())['candidate_pool_pre_truncation']['valid_candidates']
 j['goals']=[[h['goal_point']['x'],h['goal_point']['y'],h['frontier_size']] for h in goals]
 b=(p/'benchmark.log').read_text().splitlines()
 j['slam']=[l for l in b if 'async_slam_toolbox' in l and ('Activating' in l or 'Registering sensor' in l or 'maximum laser' in l or re.search(r'queue|transform|\bTF\b',l,re.I))][:20]
 print(k,v[0]/1e9,g.shape,j['counts'],j['distinct_before_request'],np.round(j['goals'],2).tolist(),j['at_map'])
 if not (p/'filter.log').exists():continue
 logs=(p/'filter.log').read_text().splitlines()
 j['filter']=[x for x in logs if 'strategy=' in x or 'periodic' in x][:3]
 j['bootstrap']=int(re.search(r'bootstrap_tf_fallback_frames=(\d+)',j['filter'][1])[1])
 def read(name):
  seq=list(until(p/(name+'.jsonl'),t))
  stamps=[r[0] for r in seq]
  j[name]=dict(first20_ns=stamps[:20],count=len(seq),irregular=[(u,w) for u,w in zip(stamps,stamps[1:]) if w-u!=50000000])
  return {r[0]:base64.b64decode(r[-1]) for r in seq}
 x,y=read('scan'),read('filtered')
 common=x.keys()&y.keys()
 j.update(common=len(common),beams=sum(len(x[s])//4 for s in common),raw_only=sorted(x.keys()-common),filtered_only=sorted(y.keys()-common),changed={s:int(np.count_nonzero(np.frombuffer(x[s],'<u4')!=np.frombuffer(y[s],'<u4'))) for s in common if x[s]!=y[s]})
 print(t/1e9,len(x),len(y),len(common),j['beams'],len(j['changed']),j['filter'][0][:32],j['scan']['irregular'][:2],j['filtered']['irregular'][:2])
 if k in (431105,431020):
  gl=list(until(p/'global.jsonl',t+1e9))
  h=grid(min(gl,key=lambda q:abs(q[0]-t)))
  start,end=[tuple(np.floor((np.array(pt)-gl[0][5][:2])/gl[0][4]).astype(int)[::-1]) for pt in ([0,0],j['goals'][0][:2])]
  j['global']=dict(unique=len({q[-1] for q in gl}),start_yx=start,end_yx=end,values=[h[start],h[end]])
  for name,mask in [('known',(h>=0)&(h<99)),('unknown_allowed',h<99)]:
   l=label(mask)[0]
   j['global'][name]=[bool(l[start]==l[end]),int((l==l[end]).sum())]
  print(j['global'])
save('startup.json',info)
diff={}
for fail,ref in [(431105,431004),(431020,431019)]:
 g,o=maps[fail]; h,u=maps[ref]
 assert np.max(np.abs(np.subtract(o,u)))<.025
 def pad(g):return np.pad(g,((0,139-len(g)),(0,0)),constant_values=-2)
 g,h=pad(g),pad(h)
 y,x=np.where((h==0)&(g!=0));X,Y=(x+.5)*.05+o[0],(y+.5)*.05+o[1]
 angle=np.degrees(np.arctan2(Y,X)); r=np.hypot(X,Y)
 wall=distance_transform_edt(h!=100)[y,x]*.05
 wx=1.23+X*np.cos(-3.1)-Y*np.sin(-3.1);wy=6.35+X*np.sin(-3.1)+Y*np.cos(-3.1)
 cyl=np.minimum(np.hypot(wx+4.25,wy-1.55),np.hypot(wx-1,wy+4))
 with (O/f'{fail}_missing.csv').open('w') as f:
  w=csv.writer(f);w.writerow('col row map_x map_y angle_deg radius fail_value ref_occ_distance world_x world_y cylinder_distance'.split());w.writerows(zip(x,y,X,Y,angle,r,g[y,x],wall,wx,wy,cyl))
 diff[fail]=dict(ref=ref,lost=len(x),new=int(((g==0)&(h!=0)).sum()),to_unknown=sum(g[y,x]==-1),to_occupied=sum(g[y,x]==100),within_15cm=sum(wall<=.151),min_cylinder=cyl.min(),sectors_from_minus180_step30=np.histogram(angle,np.arange(-180,181,30))[0],radius_0_2_4_6_12=np.histogram(r,[0,2,4,6,12])[0],components8=label((h==0)&(g!=0),np.ones((3,3)))[1])
 print(diff[fail])
save('diff.json',diff)
for u,w in [(431004,431002),(431019,431017)]:
 print("ref",u,w,np.sum(maps[u][0]!=maps[w][0]),np.subtract(maps[u][1],maps[w][1]))
ret=[]
for r in json.loads((D/'checkpoint_trials.json').read_text()):
 if r['seed'] not in (4302,4303):continue
 p=D/str(r['run'])/'episode'
 t=next(q['sim_time_ns'] for q in rows(p/'metrics/episode_boundary_events.jsonl') if q['event']=='FRONTIER_EXHAUSTED')
 v=min(rows(p/'tf.jsonl'),key=lambda q:abs(q['tf_ns']-t))
 x,y=v['map_base'][:2]
 s,q=min(rows(p/'truth.jsonl'),key=lambda q:abs(q[0]-t))
 a,b=q['mogi_bot'][:2]
 dist=math.hypot(a-1.23,b-6.35)
 L=r['return_distance_m']
 ret.append([r['run'],t/1e9,(v['tf_ns']-t)/1e9,x,y,math.hypot(x,y),(s-t)/1e9,a,b,dist,L,L-dist])
 print([round(c,3) for c in ret[-1]])
with (O/'return.csv').open('w') as f:
 w=csv.writer(f);w.writerow('run t tf_dt map_x map_y map_r world_dt world_x world_y world_r return_m excess_m'.split());w.writerows(ret)
p=D/'431020/episode'
timeline=list(rows(p/'timeline.jsonl'))
stop=next(q['monotonic_ns'] for q in timeline if q['kind']=='STOP_CONFIRMED')
sel=[q for q in timeline if q.get('role')=='benchmark' and q['kind'] in ['BEFORE','BRIDGE_EXITED','AFTER','EMPTY']]
for q in sel:
 q['members']=[u for u in q['members'] if u['pid'] in (283,288)]
 print(q)
reaps=[q for q in timeline if q['kind']=='REAP']
assert len(reaps)==10 and all(q['code']==0 and q['empty'] for q in reaps)
assert sel[-2]['result']=='SENT' and sel[-2]['action']=='SIGINT' and sel[-2]['monotonic_ns']>stop
for pid in [283,288]:
 pts=[u for q in sel[:-1] for u in q['members'] if u['pid']==pid]
 assert len(pts)==3 and len({q['start_ticks'] for q in pts})==1 and all(q['state'] in 'RS' for q in pts)
save('shutdown.json',dict(stop=stop,sequence=sel,reaps=reaps,log=[l[:160] for l in (p/'benchmark.log').read_text().splitlines() if 'exit code -2' in l]))
for k,u in [(431105,431004),(431020,431019),(431105,431002),(431020,431017),(431004,431002),(431019,431017)]:
 def scans(i):
  return {v[-1]:v[0] for v in until(D/str(i)/'episode/scan.jsonl',info[i]['request_ns_est'])}
 x,y=scans(k),scans(u)
 from collections import Counter
 print(k,u, Counter((x[s]-y[s])/1e9 for s in x.keys()&y.keys()).most_common(3))
for k in (431105,431020,431010,431015):
 p=D/str(k)/'episode'
 t=info[k]['request_ns_est']
 v=min(until(p/'global.jsonl',t+1e9),key=lambda q:abs(q[0]-t))
 h=grid(v)
 pt=tuple(np.floor((np.array(info[k]['goals'][0][:2])-v[5][:2])/v[4]).astype(int)[::-1])
 y,x=pt
 print(k,pt,h[y-2:y+3,x-2:x+3].tolist())
for k in [431105,431010,431015,431020]:
 for u in range((431005 if k==431105 else k)-4,(431005 if k==431105 else k)):
  def early(i):
   return {v[-1]:v[0] for v in until(D/str(i)/'episode/scan.jsonl',21e9)}
  x,y=early(k),early(u)
  m=next(rows(D/str(u)/'episode/map.jsonl'))
  print(k,u,Counter((x[s]-y[s])/1e9 for s in x.keys()&y.keys()).most_common(3),int((grid(m)==0).sum()),np.array_equal(grid(m),maps[k][0]))
for k,u in [(431105,431003),(431020,431018)]:
 for i in (k,u):
  p=D/str(i)/'episode'
  t=info[i]['request_ns_est']
  v=min(until(p/'global.jsonl',t+1e9),key=lambda q:abs(q[0]-t))
  h=grid(v)
  if i==k: prev=h
  print(i,info[i]['goals'],v[0]/1e9,np.count_nonzero(h!=prev),[int(((prev==-1)&(h>=0)).sum()),int((h==-1).sum())],min(rows(p/'tf.jsonl'),key=lambda q:abs(q['sim_ns']-t))['map_base'],[a['status_name'] for a in json.loads((p/'decision_1_traces.json').read_text())['query_diagnostics']])
  z=tuple(np.floor((np.array(info[i]['goals'][0][:2])-v[5][:2])/v[4]).astype(int)[::-1])
  l=label((h>=0)&(h<99))[0]
  print('target',z,l[z]==l[25,24],int((l==l[z]).sum()),'unknown5',int((h[z[0]-2:z[0]+3,z[1]-2:z[1]+3]<0).sum()),'value',h[z])
