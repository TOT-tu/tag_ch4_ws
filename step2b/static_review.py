"""Static-only postprocessing. Uses no contact inputs."""
from review import *
import re
root=Path('runs/step2b_closed_loop')

def section(f,scene):
    name='door' if scene=='corridor' else 'aisle'
    route=read(Path('scenes/routes.json'))[scene]['bodies'][name]
    a,z=map(np.array,(route['start'],route['end']))
    anchor=np.array([-5.55,2.]) if name=='door' else (a+z)/2
    axis=int(np.argmax(z-a))
    path=Path('frozen/benchmark/maps')
    m=yaml.safe_load((path/(scene+'_world.yaml')).read_text())
    im=np.asarray(Image.open(path/m['image']))[::-1]
    origin=np.array(m['origin'][:2])
    u,v=np.floor((anchor-origin)/.05).astype(int)
    line,j=(im[v,:],u) if axis else (im[:,u],v)
    lo=hi=j
    while line[lo-1]==254:lo-=1
    while line[hi+1]==254:hi+=1
    strip=np.tile([u,v],(hi-lo+1,1))
    strip[:,1-axis]=np.arange(lo,hi+1)
    align=read(f/'alignment.json')
    points=(origin+.05*(strip+.5))@rotation(align['world_to_map_yaw_rad']).T+align['world_to_map_translation_xy_m']
    out={'reference_m':len(strip)*.05}
    for layer in ['map','global']:
        t,frame,w,h,res,o,raw=rows(f/'episode'/(layer+'.jsonl'))[-1]
        assert frame=='map' and abs(o[3])<1e-6
        grid=np.frombuffer(zlib.decompress(base64.b64decode(raw)),dtype='i1').reshape(h,w)
        x,y=np.floor((points-o[:2])/res).astype(int).T
        assert min(x)>=0 and max(x)<w and min(y)>=0 and max(y)<h
        data=grid[y,x]
        out[layer]=dict(ns=t,values=data.tolist(),width_m=float((np.diff(np.flatnonzero(np.r_[True,(data==100)|(data<0),True])).max()-1)*.05))
    return out

def summarize(f):
    e=f/'episode'
    out=review(f)
    out.update(read(f/'safety_source.json'))
    tr=rows(e/'truth.jsonl')
    out['truth_hz']=(len(tr)-1)*1e9/(tr[-1][0]-tr[0][0])
    out['section']=section(f,read(e/'request.json')['scene'])
    out['monitor']=[l for l in (e/'benchmark.log').read_text().splitlines() if 'collision_monitor-' in l and re.search('stop|slow|limit|approach|error|warn',l,re.I)]
    nav=e/'nav_diagnostic'
    out['monitor_io']=[len(rows(nav/('velocity_collision_'+k+'.jsonl'))) for k in ['input','output']]
    goals=read(e/'actions.json')
    out['actions']=Counter(goals.values())
    rec={}
    for r in rows(nav/'navigate_feedback.jsonl'):
        key=r['goal_uuid']
        rec[key]=max(rec.get(key,0),r['payload']['number_of_recoveries'])
    out['recoveries']=sum(rec.values())
    out['missing_feedback']=sorted(set(goals)-rec.keys())
    out['matrix']=Counter(q['original_b3_status'] for p in e.glob('decision_*_traces.json') for q in read(p)['query_trace'] if q['submitted'])
    out["planner_errors"]=Counter(q["status_name"] for p in e.glob("decision_*_traces.json") for q in read(p)["query_diagnostics"])
    if 'filter' in out:
        sizes={len(base64.b64decode(r[-1]))//4 for r in rows(e/'scan.jsonl')}
        n,=sizes
        g=out['filter']
        g['beams']=n*g['total_frames']
        g['mask_pct']=100*g['masked_beams']/g['beams']
    return out

def supported(f):
    e=f/'episode'
    _,_,w,h,res,o,raw=rows(e/'map.jsonl')[-1]
    grid=np.frombuffer(zlib.decompress(base64.b64decode(raw)),dtype='i1').reshape(h,w)
    y,x=np.where(grid==100)
    wall=cKDTree((np.stack([x,y],1)+.5)*res+o[:2])
    tf=rows(e/'tf.jsonl')
    ts=np.array([p['tf_ns'] for p in tf])
    poses=np.array([p['map_base'] for p in tf])
    assert np.all(np.diff(ts)>=0)
    poses[:,2]=np.unwrap(poses[:,2])
    hits=Counter()
    for t,start,step,raw in rows(e/'scan.jsonl'):
        if not ts[0]<=t<=ts[-1]:continue
        x,y,a=[np.interp(t,ts,p) for p in poses.T]
        d=np.frombuffer(base64.b64decode(raw),dtype='f')
        j=np.flatnonzero(np.isfinite(d)&(d>0)&(d<5))
        z=d[j]*np.exp(1j*(a+start+step*j))+complex(x,y)
        hits.update(set(map(tuple,np.floor((np.stack([z.real,z.imag],1)-o[:2])/res).astype(int))))
    uv=np.array([p for p,n in hits.items() if n>=10 and 0<=p[0]<w and 0<=p[1]<h and grid[p[1],p[0]]>=0])
    dist=wall.query((uv+.5)*res+o[:2])[0]
    return [len(uv),int((dist>.150001).sum()),float(dist.max())]

if __name__=='__main__':
    data={str(k):summarize(root/str(k)) for k in range(421105,421109)}
    for key,v in data.items():
        v['repeat_surface_check']=supported(root/key)
    (root/'static.json').write_text(json.dumps(data,indent=2,ensure_ascii=False,allow_nan=False))

