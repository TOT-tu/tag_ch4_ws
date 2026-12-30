from pathlib import Path
import numpy as np,json,contextlib,io
with contextlib.redirect_stdout(io.StringIO()):
 from review import review,rows
for p in sorted(Path('runs').glob('step1[de]_*/40300?')):
 e=p/'episode'
 v=review(p)
 g=json.loads((p/'layers.json').read_text())
 for k in ['map','global','local']:
  layer=g[k];v[k]=[layer['peak']['ghost'],layer['final']['ghost'],layer['final']['known'],layer['final']['ratio'],layer['widths']['aisle']]
 r=json.loads((p/'receipt.json').read_text())
 log=(e/'benchmark.log').read_text()
 v['task_wall_s']=r['task_wall_s']
 v['failed']=log.count('plugin failed to plan')
 v['missed']=log.lower().count('control loop missed')
 v['contact_count']=len(g['contacts'])
 v['clean']=all(x['empty'] for x in rows(e/'timeline.jsonl') if x['kind']=='REAP')
 t=np.array([x['source_timestamp'] for x in rows(e/'command_source.log') if x['source']=='controller_server'])
 dt=np.diff(t)/1e6
 u=dt[(dt>0)&(dt<=160)]
 v['control']=[len(dt),len(u),*np.percentile(u,[50,95,99]),1000/u.mean()]
 print(p.name,json.dumps(v))
