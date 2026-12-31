from review import *
import re,csv
b=Path('runs/step2b_closed_loop')
for f in [b/'421002',Path('runs/step1d_calib/403002')]:
 e=f/'episode'
 sync=next(v for v in rows(e/'timeline.jsonl') if v['kind']=='BRIDGE_SIGINT')
 anchors=rows(e/'nav_diagnostic/observer_clock_anchors.jsonl')
 wall=[(v['receive_monotonic_ns']+sync['wall_ns']-sync['sent_ns'])/1e9 for v in anchors]
 sim=[v['latest_clock_ns']/1e9 for v in anchors]
 truth=rows(e/'truth.jsonl')
 events=rows(e/'motion.log')
 errors=[]
 for p in sorted(e.glob('*_traces.json'),key=lambda p:int(p.name.split('_')[1])):
  d=read(p)
  for q,v in zip(d['query_trace'],d['query_diagnostics']):
   if v['planner_error_code']==208:
    errors.append((d['decision_id'],q['source'],q['target']))
 logs=[l for l in (e/'benchmark.log').read_text().splitlines() if 'plugin failed to plan' in l]
 print(f,len(errors),len(logs))
 with (b/(f.name+'_failures.csv')).open('w') as out:
  w=csv.writer(out);w.writerow('decision from to wall sim x y yaw aisle_m aisle_state cross_m cross_state log'.split())
  for l,edge in zip(logs,errors):
   t=float(re.search(r'\[(\d+\.\d+)\]',l)[1])
   s=np.interp(t,wall,sim)
   _,p=min(truth,key=lambda v:abs(v[0]/1e9-s))
   r=p['mogi_bot']; row=[*edge,t,round(s,3),*[round(r[i],3) for i in (0,1,3)]]
   for n in ['aisle','cross']:
    ev=next((v['event'] for v in reversed(events) if v['body']==n and v['sim_s']<=s),'M')
    row.extend([round(np.linalg.norm(np.subtract(p['ch4_'+n][:2],r[:2])),3),{'DWELL':'D','YIELD':'Y'}.get(ev,'M')])
   w.writerow(row+[l]);print(*row)
 grids=rows(e/'global.jsonl')
 with (b/(f.name+'_failures.csv')).open() as inp:
  data=list(csv.reader(inp))
 for row in data[1:]:
  sim=float(row[4])
  t,_,w,h,res,o,raw=max((v for v in grids if v[0]<=sim*1e9),key=lambda v:v[0])
  grid=np.frombuffer(zlib.decompress(base64.b64decode(raw)),dtype='i1').reshape(h,w)
  nums=list(map(float,re.findall(r'-?\d+\.\d+',row[-1].split('plan from ')[1])[:4]))
  row.append(round(sim-t/1e9,3))
  for x,y in np.array(nums).reshape(2,2):
   u,v=np.floor(([x,y]-np.array(o[:2]))/res).astype(int)
   row.append(int(grid[v,u]) if 0<=v<h and 0<=u<w else 'outside')
 data[0].extend(['grid_age','start_cost','goal_cost'])
 with (b/(f.name+'_cost.csv')).open('w') as out:csv.writer(out).writerows(data)
 print('cost', [r[-3:] for r in data[1:]])
 print('stages',[(v['event'],v['associated_distance_m']) for v in read(e/'metrics/episode_interval_metrics.json')['associations']])
