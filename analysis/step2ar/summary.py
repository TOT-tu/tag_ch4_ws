"""Validate masks against reported counters and pool counts, offline only."""
import csv
from pathlib import Path
from collections import defaultdict
import numpy as np
root=Path("runs/step2ar_offline_eval/final")
groups=defaultdict(list)
for p in sorted(root.glob('40300?')):
    with (p/'frames.csv').open() as f:
        data={(r['stamp'],r['method']):r for r in csv.DictReader(f)}
    with (p/'beams.csv').open() as f:
        for r in csv.DictReader(f):
            truth=np.frombuffer(r.pop('label').encode(),dtype='u1')
            ts=r.pop('stamp')
            assert len(truth)==720
            if r['ours']=='NA':
                assert set(r.values())=={'NA'}
                continue
            for method,mask in r.items():
                row=data.pop((ts,method))
                drop=np.frombuffer(mask.encode(),dtype='u1')==49
                assert len(drop)==720
                n=np.bincount(truth,minlength=128)
                m=np.bincount(truth[drop],minlength=128)
                def counts(a):
                    return [sum(a[ord(k)] for k in 'MDYP'),a[77],a[68],a[83]]
                sample=list(map(float,list(row.values())[2:]))
                assert sample[2:]==counts(n)+counts(m)+[n[85],m[85],n[73]]
                for g in [p.name,'all']:groups[g,method].append(sample)
    assert not data
with (root/'summary.csv').open('w') as f:
    w=csv.writer(f)
    w.writerow('group method n R Rmove Rdwell FDR precision F1 mean_us p95_us p99_us fallback dynamic moving dwell static TP TPmove TPdwell FP unknown drop_unknown invalid'.split())
    for (g,k),v in sorted(groups.items()):
        x=np.array(v)
        us=x[:,0]
        _,fb,d,m,h,s,t,a,b,c,u,z,i=x.sum(axis=0).astype(int)
        metrics=[t/d,a/m,b/h,c/s,t/(t+c),2*t/(d+t+c)]
        w.writerow([g,k,len(v),*[round(y*100,4) for y in metrics],round(us.mean(),2),*np.round(np.percentile(us,[95,99]),2),fb,d,m,h,s,t,a,b,c,u,z,i])
