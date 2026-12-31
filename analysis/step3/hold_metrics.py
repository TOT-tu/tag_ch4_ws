"""Read-only postmortem, no acceptance or recovery."""
import sys,shutil,tempfile,re
from pathlib import Path
sys.path.insert(0,'step2b/scripts')
import batch as b,layers
from ch4_roi import coverage
from scripts.e2.v635_calibrate import grade
base=b.ROOT/'runs/step3_multiseed/batch3a'
p=base/'431020'
e=p/'episode'
r=b.read(e/'request.json')
log=b.outcome.cleanup(p,r)
out=base/'diagnostic'/p.name
out.mkdir(parents=True,exist_ok=True)
g=e/'metrics/full_map_artifacts'
R,T,d=layers.start_transform(b.read(e/'world_start_pose.json'),b.read(g/'numeric_tf_samples.json'))
start,end=[v['monotonic_ns'] for v in log if v['kind'] in ('START_ATTEMPT','END')]
begin=b.read(g/'first_after_start.json')['boundary_event_stamp_ns']
last=b.read(g/'terminal_failure_last_valid.json')['stamp_ns']
with tempfile.TemporaryDirectory(dir='.tmp') as tmp:
    dest=Path(tmp)/'episode'
    dest.mkdir()
    for key in 'map global local tf truth contacts'.split():
        shutil.copyfile(e/(key+'.jsonl'),dest/(key+'.jsonl'))
    v=layers.measure_layers(dest,r,R,T,begin,last)
    for f in dest.parent.glob('*_series.json'):shutil.copyfile(f,out/f.name)
b.write(out/'layers.json',dict(v,interval=[begin,last],counts=layers.records(e)))
b.write(out/'alignment.json',d)
f,=[x for x in (e/'filter.log').read_text().splitlines() if x.startswith('final ')]
ts=[x[0] for x in b.probe.lines(e/'filtered.jsonl')]
b.write(out/'filter.json',dict(hz=(len(ts)-1)*1e9/(ts[-1]-ts[0]),**{k:int(x) for k,x in re.findall(r'(\w+)=(\d+)',f)}))
roi=coverage(e)['frames']['terminal_failure_last_valid']
b.write(out/'hold.json',dict(request=r,state='HOLD',reason='CHILD_EXIT',endpoint='FAIL',first_return=False,roi=roi['percent'],registration=grade(roi['registration']),task_wall_s=(end-start)/1e9))
