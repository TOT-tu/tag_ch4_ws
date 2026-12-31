from grid import *
from collections import deque,Counter
e=base/'431105/episode'
def check(k,i):
 p=base/str(k)/'episode'
 msg=(p/'explorer.log').read_text()
 a=list(lines(p/'nav_diagnostic/observer_clock_anchors.jsonl'))
 n=int(re.search(fr'phase=request session=\S+ decision={i} ns=(\d+)',msg)[1])
 def clock(n):return np.interp(n,[v['receive_monotonic_ns'] for v in a],[v['latest_clock_ns']/1e9 for v in a])
 t=clock(n)
 if k==431105:
  sync=next(v for v in lines(p/'timeline.jsonl') if v['kind']=='BRIDGE_SIGINT')
  wall=re.findall(r'\[(\d+\.\d+)\].*Failed to create a plan from potential',(p/'benchmark.log').read_text())[i-1]
  t=clock(float(wall)*1e9-sync['wall_ns']+sync['sent_ns'])
 print('event',k,i,t)
 for name in ['map','global']:
  snaps=[]
  for v in lines(p/(name+'.jsonl')):
   snaps.append(v)
   if v[0]>1e9*(t+.8):break
  row=min(snaps,key=lambda v:abs(v[0]-1e9*t))
  g=unpack(row)
  print(name,row[0],len(set(v[-1] for v in snaps)),{v:int((g==v).sum()) for v in [-1,0,99,100]})
  if k!=431105:continue
  dist=np.full(g.shape,99999);dist[25,24]=0
  q=deque([(25,24)])
  while q:
   y,x=q.popleft()
   for v,u in ((y-1,x),(y+1,x),(y,x-1),(y,x+1)):
    if not (0<u<g.shape[1]-1 and 0<v<g.shape[0]-1 and g[v,u]<99):continue
    cost=dist[y,x]+int(g[v,u]<0)
    if cost<dist[v,u]:
     dist[v,u]=cost
     (q.appendleft if g[v,u]>=0 else q.append)((v,u))
  print('minimum unknown cells',dist[45,68], 'target neighborhood',g[43:48,66:71].tolist())
  print('line unknown',[(x,round(25+(x-24)*20/44)) for x in range(24,69) if g[round(25+(x-24)*20/44),x]<0])
  print('8 connected known',label((g>=0)&(g<99),np.ones((3,3)))[0][[25,45],[24,68]])
for k in [431002,431004,431105]:check(k,1)
check(431105,2)
for key in ['map','global']:
 print(key,'unique entire',len(set(v[-1] for v in lines(e/(key+'.jsonl')))))
for ns in [25841211675,26140010273,26560000000]:
 def beams(name):
  return {v[0]:np.frombuffer(base64.b64decode(v[-1]),dtype='f') for v in lines(e/(name+'.jsonl')) if v[0]<=ns}
 x,y=beams('scan'),beams('filtered')
 common=x.keys()&y.keys()
 print(ns,len(x),len(y),len(common),sum((np.isfinite(x[t])&np.isnan(y[t])).sum() for t in common))
print('truth',next(lines(e/'truth.jsonl')))
truth=[v for v in lines(e/'truth.jsonl') if v[0]<=23970000000]
for key in ['ch4_aisle','ch4_cross','mogi_bot']:
 xy=np.array([v[1][key][:2] for v in truth])
 print(key,xy.min(0),xy.max(0))
print('early filter',[(i['kind'],i.get('monotonic_ns')) for i in lines(e/'timeline.jsonl') if i['kind']=='LAUNCH'][:4])
align=read(base/'review/431105/alignment.json')
angle=align['world_to_map_yaw_rad']
R=np.array([[np.cos(angle),-np.sin(angle)],[np.sin(angle),np.cos(angle)]])
row=next(lines(e/"map.jsonl"))
p=np.vstack([(np.array([[64,43],[65,44],[66,44],[67,45]])+.5)*row[4]+row[5][:2],[2.219705,1.022937]])
world=(p-align['world_to_map_translation_xy_m'])@R
print('world',world)
for key in ['ch4_aisle','ch4_cross']:
 pts=np.array([v[1][key][:2] for v in lines(e/'truth.jsonl') if v[0]<=26560000000])
 print(key,'closest to unknown through 26.56',np.linalg.norm(pts[:,None]-world[None,:4],axis=2).min())
for k in [431002,431004,431105]:
 p=base/str(k)/'episode'
 g=unpack(next(lines(p/'global.jsonl')))
 x=read(p/'decision_1_traces.json')
 print(k,[(v['source'],v['target'],q['planner_error_code']) for v,q in zip(x['query_trace'],x['query_diagnostics']) if v['source']==0])
for k in (431002,431004,431105):
 path=base/str(k)/'episode'
 odom=list(lines(path/'nav_diagnostic/odom_pose.jsonl'))
 x=np.array([v['receive_monotonic_ns'] for v in odom])
 for n in re.findall(r'phase=request session=\S+ decision=\d+ ns=(\d+)',(path/'explorer.log').read_text())[:2 if k==431105 else 1]:
  j=np.searchsorted(x,int(n))
  print(k,n,'odom brackets',[(v['receive_monotonic_ns'],v['latest_clock_ns']) for v in odom[j-1:j+1]])
 g=unpack(next(lines(path/'global.jsonl')))
 lab,_=label((g>=0)&(g<99))
 if k==431105:print("target component xy",np.argwhere(lab==lab[45,68])[:,::-1].tolist())
 else:print("known component sizes",[int((lab==lab[y,x]).sum()) for x,y in [(57,53),(74,20),(78,23),(83,38)]])
