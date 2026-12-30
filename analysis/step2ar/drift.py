"""Attribute false positives to the last promotion, with world-frame checks."""
from pathlib import Path
import csv
from collections import Counter
from math import hypot
root=Path("runs/step2ar_offline_eval")
counts=Counter()
for d in sorted((root/'drift').glob('40300?')):
    for file in ['trace.csv','beams.csv']:
        assert (d/file).read_bytes()==(root/'legacy'/d.name/file).read_bytes()
    birth={}
    last={}
    confirmed={}
    static={}
    with (d/'tracks.csv').open() as f:
        for stamp,key,why,st,n,x,y in csv.reader(f):
            t=int(stamp)
            reason=int(why)
            p=(float(x),float(y))
            if t-last.get(key,-10**10)>250000000:
                birth[key]=p
                static[key]=True
            last[key]=t
            static[key] &= st==n
            if not reason:continue
            if reason<6:
                u,v=birth[key]
                confirmed[key]=(static[key],hypot(p[0]-u,p[1]-v)>=.10,reason!=2)
            if int(st):
                counts[('speed' if reason<6 else 'memory',*confirmed[key])]+=int(st)
assert sum(counts.values())==160186
with (root/'drift.csv').open('w') as f:
    w=csv.writer(f)
    w.writerow(['source','all_static_through_confirmation','world_drift_ge_10cm','edge','false_points'])
    for k,v in sorted(counts.items()):w.writerow([*k,v])
print(counts)
print(sum(v for k,v in counts.items() if all(k[1:])))
