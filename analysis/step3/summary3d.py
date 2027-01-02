"""From repository root run python3 -B analysis/step3/summary3d.py 3D."""
from report import base, batch, plan, trial, read, rows, root
from static_review import section
from pathlib import Path
from statistics import mean
import csv, json, tempfile

assert batch == '3D' and len(plan)==8 and read(base/'batch_status.json')['state']=='COMPLETE'
out=Path(tempfile.mkdtemp(dir=root/'.tmp',prefix='3d-'))
print(out)
data=[]
for spec in plan:
    slot,scene,start,seed,method,dyn=spec
    a=trial(spec)
    f=base/str(a['run'])
    assert a['run']-slot in (0,100,200,300)
    for n in range(slot,a['run']+1,100):
        p=base/str(n)
        log=rows(p/'episode/timeline.jsonl')
        assert sum(v['kind']=='START_ATTEMPT' for v in log)==int(p==f)
        assert read(p/'removed.json')['status']=='exited'
        groups=[v for v in log if v['kind']=='REAP']
        assert groups and all(v['empty'] for v in groups)
        if p!=f:
            c=read(p/'cold.json')
            assert c['state']=='COLD' and c['starts']==0 and c['request']['slot']==slot
    e=f/'episode'
    pose=read(e/'world_start_pose.json')
    assert pose['status']=='PASS' and pose['start_name']==start
    assert pose['start_alias']==dict(S1='B1',C1='C1')[start]
    assert read(f/'alignment.json')['world_start_xy']==pose['position_xyz'][:2]
    g=read(e/'graph.json')
    raw=set(g['/scan']['sub'])
    shared={'global_costmap','slam_toolbox'}
    assert {'collision_monitor','local_costmap'}<=raw
    if method=='ours':
        static=set(g['/scan_static']['sub'])
        assert not raw&shared and shared<=static and not static&{'local_costmap','collision_monitor'}
        assert 'tag_ch4_dynamic_filter' in raw and g['/scan_static']['pub']==['tag_ch4_dynamic_filter']
        assert read(f/'filter.json')['total_frames']==a['filter_total_frames']
    else:
        assert shared<=raw
    assert not any('incompatible' in line.lower() and 'qos' in line.lower() for path in e.glob('*.log') for line in path.open(errors='replace'))
    a.update(slot=slot,start=start,cold=(a['run']-slot)//100)
    end=section(f,scene)
    layers=read(f/'layers.json')
    for k in ('map','global'):
        a[k+'_end_width']=end[k]['width_m'] if min(end[k]['values'])>=0 else None
        ratio=layers[k]['peak']['ratio']
        a[k+'_peak_gcr']=100*ratio if ratio is not None else None
    data.append(a)
with (out/'trials.csv').open('w') as stream:
    w=csv.DictWriter(stream,fieldnames=data[0])
    w.writeheader()
    w.writerows(data)
summary={}
pairs=[]
for start in ('S1','C1'):
    subset=[x for x in data if x['start']==start]
    summary[start]={}
    for m in ('raw','ours'):
        g=[x for x in subset if x['method']==m]
        assert [x['seed'] for x in g]==[4301,4302]
        summary[start][m]={k:mean(float(x[k]) for x in g) for k in g[0] if all(isinstance(x[k],(int,float)) for x in g)}
    for x,y in zip(subset[::2],subset[1::2]):
        assert x['seed']==y['seed'] and (x['method'],y['method'])==('raw','ours')
        pairs.append(dict(start=start,seed=x['seed'],raw=x['run'],ours=y['run'],delta={k:float(y[k]-x[k]) for k in summary[start]['raw'] if k in summary[start]['ours'] and k not in ('slot','seed','run')}))
for name,obj in [('summary',summary),('paired',pairs)]:
    (out/(name+'.json')).write_text(json.dumps(obj,indent=2,allow_nan=False))
def fmt(v):
    return '—' if v is None else f'{v:.4f}'.rstrip('0').rstrip('.')
lines=[]
for start in summary:
    r,o=summary[start].values()
    lines.extend(['','## '+start+' 同种子均值与逐局对照','','|指标|4301 Raw|4301 Ours|4302 Raw|4302 Ours|Raw 均值|Ours 均值|均差 O−R|','|---|---:|---:|---:|---:|---:|---:|---:|'])
    for k in data[0]:
        if k in ('slot','scene','seed','method','start'):continue
        vs=[x[k] for x in data if x['start']==start]
        diff=o[k]-r[k] if k in r and k in o else None
        vs.extend([r.get(k),o.get(k),diff] if k!='run' else [None]*3)
        lines.append('|'+k+'|'+'|'.join(map(fmt,vs))+'|')
(out/'tables.md').write_text('\n'.join(lines)+'\n')
