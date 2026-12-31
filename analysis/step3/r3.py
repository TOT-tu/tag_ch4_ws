from pathlib import Path
import json,re,zlib,base64
import numpy as np
from scipy.ndimage import label
old=Path('runs/step3_multiseed/batch3a')
new=old.with_name('batch3a_r3')
def read(p):return json.loads(p.read_bytes())
def rows(p):
 with p.open() as f:
  for line in f:yield json.loads(line)
def grid(v):return np.frombuffer(zlib.decompress(base64.b64decode(v[-1])),dtype='i1').reshape(v[3],v[2])
data=[]
for root in (old,new):
 for r in read(root/'checkpoint_trials.json'):
  if r['seed'] not in (4301,4304):continue
  p=root/str(r['run'])/'episode'
  first=next(rows(p/'map.jsonl'))
  ref=next(rows(old/('431105' if r['seed']==4301 else '431020')/'episode/map.jsonl'))
  r['same_initial_pixels']=np.array_equal(grid(first),grid(ref))
  n=int(re.search(r'phase=request session=\S+ decision=1 ns=(\d+)',(p/'explorer.log').read_text())[1])
  a=list(rows(p/'nav_diagnostic/observer_clock_anchors.jsonl'))
  t=np.interp(n,[v['receive_monotonic_ns'] for v in a],[v['latest_clock_ns'] for v in a])
  d=read(p/'decision_1.json')
  g=next(q['goal_point'] for q in d['candidate_pool_pre_truncation']['valid_candidates'] if not d['core_selected'] or q['source_index']==d['selected_source_index'])
  target=[g['x'],g['y']]
  v=min(rows(p/'global.jsonl'),key=lambda q:abs(q[0]-t))
  h=grid(v)
  x,y=np.floor((np.array(target)-v[5][:2])/v[4]).astype(int)
  i,j=np.floor(-np.array(v[5][:2])/v[4]).astype(int)
  l=label((h>=0)&(h<99))[0]
  r.update(first_target=target,global_dt=(v[0]-t)/1e9,unknown=int((h[y-2:y+3,x-2:x+3]<0).sum()),connected=bool(l[y,x] and l[y,x]==l[j,i]),selected=d['core_selected'],first_queries=[q['status_name'] for q in read(p/'decision_1_traces.json')['query_diagnostics']])
  if root==new:r['method']='Ours-A'
  data.append(r)
data.sort(key=lambda r:(r['seed'],r['run']))
(new/'comparison.json').write_text(json.dumps(data,indent=2,allow_nan=False))
out=['## Step 3A-R3 · Bookstore 方案 A 独立验证','',
'历史样本保留原判。R3 仅将 M3 全局障碍层的 scan.topic 调为 /scan_static。两局启动前核实真实订阅、参数和 QoS，安全链继续使用 /scan。首轮取被选目标，未选时取唯一候选。未知数取最接近请求的 Global 快照 5×5 区域。时间 s，距离 m，GCR 为百分数。']
def fmt(v):
 if v is None:return '—'
 if isinstance(v,list):return ','.join(map(fmt,v))
 return f'{v:.3f}' if isinstance(v,float) else str(v)
for group in ['same_initial_pixels first_target global_dt unknown connected selected roi first_return','map_peak map_end map_gcr global_peak global_end global_gcr map_width map_final_width global_width global_final_width','explore_time_s explore_distance_m return_time_s return_distance_m total_time_s total_distance_m matrix_fail aborted canceled recoveries','contacts heartbeat gap tf hz filter_total_frames filter_post_bootstrap_tf_fallback_frames filter_core_fallback_frames']:
 keys=['run','method']+group.split()
 out.extend(['','|'+'|'.join(keys)+'|','|'+'---|'*len(keys)])
 for r in data:out.append('|'+'|'.join(fmt(r[k]) for k in keys)+'|')
for r in data:print(r['run'],r['same_initial_pixels'],np.round(r['first_target'],3),r['unknown'],r['connected'],r['selected'],r['global_peak'],r['first_queries'].count('SUCCESS'),len(r['first_queries']))
(new/'R3.md').write_text('\n'.join(out)+'\n')
