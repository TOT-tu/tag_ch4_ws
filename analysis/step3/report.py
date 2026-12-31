"""Offline paired summary from accepted receipts, terminal evidence and time series."""
import sys,json,csv,statistics as st,hashlib,zipfile,tempfile
from pathlib import Path
from collections import Counter
import yaml
root=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(root/'step2b'))
from review import review,read,rows
batch=sys.argv[1]
base=root/'runs/step3_multiseed'/('batch'+batch.lower())
plan=yaml.safe_load((base/'plan.yaml').read_text())[batch]

def trial(row,diagnostic=None):
    slot,scene,start,seed,m,dyn=row
    if diagnostic:
        f=diagnostic
        key='hold.json'
        assert read(f/key)['state']=='HOLD' and not (f/'accepted.json').exists()
        r=read(f/key)['request']
    else:
        f,=[p/str(slot+i*100) for p in (base,base/'review') for i in range(4) if (p/str(slot+i*100)/'accepted.json').exists()]
        key='receipt.json'
        r=read(f/'accepted.json')
    source=base/f.name
    e=source/'episode'
    assert [r[k] for k in ('slot','scene','start','seed','strategy','dynamic')]==row
    assert read(f/key)['request']==r==read(e/'request.json')
    v=review(f,source,key)
    receipt=read(f/key)
    assert v['clean'] and (source/'removed.json').exists()
    data=dict(run=int(f.name),scene=scene,seed=seed,method=m,roi=v['roi'],first_return=int(v['first_return']),endpoint=int(v['endpoint']=='PASS'),wall=v['task_wall_s'],tf=v['max_tf_m'],hz=v['control'][-1],missed=v['missed'])
    intervals=read(e/'metrics/episode_interval_metrics.json')
    for stage in ['explore','return','total']:
        for name in ['time_s','distance_m']:
            key=stage+'_'+name
            data[key]=intervals.get(key) if isinstance(intervals.get(key),(int,float)) else None
    acts=read(e/'actions.json')
    feedback={}
    feedback_path=e/'nav_diagnostic/navigate_feedback.jsonl'
    if not feedback_path.exists():
        assert acts=={} and receipt['endpoint']=='FAIL' and (diagnostic or (receipt['actions']==0 and receipt['terminal']['episode']==r['episode_id']))
    for a in (rows(feedback_path) if feedback_path.exists() else []):
        uid=a['goal_uuid']
        feedback[uid]=max(feedback.get(uid,0),a['payload']['number_of_recoveries'])
    counts=Counter(q['status_name'] for p in e.glob('decision_*_traces.json') for q in read(p)['query_diagnostics'])
    data.update(queries=sum(counts.values()),matrix_fail=sum(counts.values())-counts['SUCCESS'],planner_logs=v['failed'],aborted=list(acts.values()).count(6),canceled=list(acts.values()).count(5),recoveries=sum(feedback.values()),missing_feedback=len(acts.keys()-feedback.keys()))
    if dyn:
        layers=read(f/'layers.json')
        for layer in ['map','global']:
            frames=read(f/(layer+'_series.json'))
            a=layers[layer]
            assert len(frames)==a['frames'] and frames[-1]==a['final'] and max(x['ghost'] for x in frames)==a['peak']['ghost']
            data.update({layer+'_'+k:x for k,x in dict(peak=a['peak']['ghost'],end=a['final']['ghost'],area=a['final']['area'],gcr=100*a['final']['ratio'] if a['final']['ratio'] is not None else None,width=a['widths']['aisle' if scene=='bookstore' else 'door'][2]).items()})
            if not a['final']['known']:
                for suffix in ['end','area','gcr']:data[layer+'_'+suffix]=None
            if not any(frame['known'] for frame in frames):data[layer+'_peak']=None
        data.update(contacts=v['contacts'],heartbeat=100*v['heartbeats'][True]/sum(v['heartbeats'].values()),gap=min(x['min_gap_m'] for k,x in v.items() if k.startswith('ch4_')))
    g=v.get('filter',{})
    for name in ['total_frames','bootstrap_tf_fallback_frames','post_bootstrap_tf_fallback_frames','core_fallback_frames','masked_beams','hz']:
        data['filter_'+name]=g.get(name)
    return data

def save(name,d):
    (base/name).write_text(json.dumps(d,indent=2,ensure_ascii=False,allow_nan=False))
def stats(a):
    return dict(n=len(a),mean=st.mean(a),sd=st.stdev(a) if len(a)>1 else None,median=st.median(a),min=min(a),max=max(a)) if a else None
if __name__=='__main__':
    assert read(base/'batch_status.json')['state']=='COMPLETE'
    results=list(map(trial,plan))
    with (base/'trials.csv').open('w') as f:
        w=csv.DictWriter(f,fieldnames=results[0].keys());w.writeheader();w.writerows(results)
    methods=list(dict.fromkeys(x['method'] for x in results))
    metrics=list(results[0])[4:]
    groups={m:{(x['scene'],x['seed']):x for x in results if x['method']==m} for m in methods}
    summary={m:{k:stats([v[k] for v in g.values() if v[k] is not None]) for k in metrics} for m,g in groups.items()}
    save('summary.json',summary)
    paired={}
    for m,g in groups.items():
        if m=='ours':continue
        paired[m]={}
        for k in metrics:
            if k.startswith('filter_') or k in ['hz','queries']:continue
            pairs=[(v[k],groups['ours'][key][k]) for key,v in g.items() if v[k] is not None and groups['ours'][key][k] is not None]
            if not pairs:continue
            sign=1 if k in ['roi','first_return','endpoint','heartbeat','gap','map_width','global_width'] else -1
            deltas=[sign*(b-a) for a,b in pairs]
            total=sum(a for a,b in pairs)
            paired[m][k]=dict(wins=sum(d>1e-9 for d in deltas),ties=sum(abs(d)<=1e-9 for d in deltas),n=len(pairs),pct=100*sum(deltas)/total if total else None)
    save('paired.json',paired)
