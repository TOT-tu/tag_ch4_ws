"""Only score recorded masks. Trace codes encode the last promotion's depth edges."""
import csv
from pathlib import Path
import numpy as np
old=Path('runs/step2a_offline_eval/final')
root=Path('runs/step2ar_offline_eval')
rows=[]
for phase in ['legacy','final']:
    folders=sorted((root/phase).glob('40300?'))
    if not folders: continue
    assert len(folders)==3
    for d in folders:
        if phase=='legacy':
            trace=dict(csv.reader((d/'trace.csv').open()))
        with (old/d.name/'beams.csv').open() as orig,(d/'beams.csv').open() as cur:
            for a,b in zip(csv.DictReader(orig),csv.DictReader(cur),strict=True):
                assert (a['stamp'],a['label'],a['ours']=='NA')==(b['stamp'],b['label'],b['ours']=='NA')
                if phase=='legacy':assert a==b
                if b['ours']=='NA':continue
                y=np.frombuffer(b['label'].encode(),'u1')
                dyn=np.isin(y,list(b'MDYP'))
                stat=y==83
                drop=np.frombuffer(b['ours'].encode(),'u1')==49
                codes=np.frombuffer(trace.pop(b['stamp']).encode(),'u1')-48 if phase=='legacy' else drop.astype(int)*10
                assert np.array_equal(codes>0,drop)
                for kind,mask in [('static',stat),('dynamic',dyn)]:
                    rows.append((phase,d.name,kind,int(not dyn.any()),int(mask.sum()),*np.bincount(codes[mask],minlength=11)))
        if phase=='legacy':assert not trace
with (root/'audit.csv').open('w') as f:
    w=csv.writer(f)
    w.writerow('phase run label quiet frames points kept free speed0 speedF speedB speedFB memory0 memoryF memoryB memoryFB final_dropped'.split())
    for p,d,k,q in sorted(set(r[:4] for r in rows)):
        counts=[r[4:] for r in rows if r[:4]==(p,d,k,q)]
        w.writerow([p,d,k,q,len(counts),*np.sum(counts,axis=0)])
for phase in ['legacy','final']:
    for k in ['static','dynamic']:
        for quiet in [False,True]:
            counts=[r[4:] for r in rows if r[0]==phase and r[2]==k and (not quiet or r[3])]
            if counts:
                z=np.sum(counts,axis=0)
                print(phase,k,quiet,len(counts),z, 'total dropped',sum(z[2:]),'speed',sum(z[3:7]),'memory',sum(z[7:11]))
