"""Offline matched trajectory, timing and laser evidence. No ROS graph interaction."""
import json,base64,zlib
from pathlib import Path
from collections import Counter
import numpy as np
import yaml
from PIL import Image
from scipy.spatial import cKDTree

def rows(p):
    return [json.loads(l) for l in p.open() if l.startswith('{') or (p.suffix=='.jsonl' and l.startswith('['))]
def read(p):return json.loads(p.read_bytes())
def rotation(a):
    c,s=np.cos(a),np.sin(a)
    return np.array([[c,-s],[s,c]])

def static_scan(folder,scene,world,trans):
    # Count occupied surface samples with free observations and no matching wall within 15 cm.
    e=folder/'episode'
    ref=Path('frozen/benchmark/maps')/(scene+'_world.yaml')
    m=yaml.safe_load(ref.read_text())
    a=np.asarray(Image.open(ref.parent/m['image']))[::-1]
    y,x=np.where(a==0)
    xy=(np.stack((x,y),1)+.5)*.05+m['origin'][:2]
    tree=cKDTree(xy)
    # Conservative clearance from occupied pixels to collision projections.
    gaps=[]
    for X,Y,_,yaw in world:
        near=tree.query_ball_point([X,Y],1.)
        if not near:continue
        rel=(xy[near]-[X,Y])@rotation(yaw)
        for l,w,dx,dy in [(.2,.1,0,0),(.1,.025,0,.15),(.1,.025,0,-.15),(.015,.015,.225,0),(.05,.05,0,0)]:
            gaps.append(np.linalg.norm(np.maximum(abs(rel-[dx,dy])-[l,w],0),axis=1).min())
    _,_,w,h,res,o,raw=rows(e/'map.jsonl')[-1]
    grid=np.frombuffer(zlib.decompress(base64.b64decode(raw)),dtype='i1').reshape(h,w)
    pts=trans(xy)
    u,v=np.floor((pts-o[:2])/res).astype(int).T
    good=(u>=0)&(v>=0)&(u<w)&(v<h)
    y,x=np.where(grid==100)
    dist=cKDTree((np.stack((x,y),1)+.5)*res+o[:2]).query(pts[good])[0]
    loss=xy[good][(grid[v[good],u[good]]==0)&(dist>.15)]
    return dict(static_grid_gap_m=min(gaps)-.05/np.sqrt(2) if gaps else None,
                unsupported_world_pixels=len(loss),missing_cells=loss.tolist())

def review(f, source=None, receipt='receipt.json'):
    e=(source or f)/'episode'
    r=read(f/receipt)
    scene=r['request']['scene']
    tr=rows(e/'truth.jsonl')
    t=np.array([i[0]/1e9 for i in tr])
    p=np.array([i[1]['mogi_bot'] for i in tr])
    tf=rows(e/'tf.jsonl')
    ts=np.array([i['tf_ns']/1e9 for i in tf])
    a=read(f/'alignment.json')
    R=rotation(a['world_to_map_yaw_rad'])
    T=a['world_to_map_translation_xy_m']
    est=(np.array([i['map_base'][:2] for i in tf])-T)@R
    err=np.linalg.norm(est-np.column_stack([np.interp(ts,t,v) for v in p[:,:2].T]),axis=1)
    valid=(ts>=t.min())&(ts<=t.max())
    out=dict(max_tf_m=err[valid].max(),tf_samples=int(valid.sum()),world_gap_s=np.diff(t).max())
    for key in tr[0][1]:
        if key=='mogi_bot':continue
        b=np.array([i[1][key][:2] for i in tr]);delta=b-p[:,:2]
        v=(delta[:,0]+1j*delta[:,1])*np.exp(-1j*p[:,3])
        def gap(l,w,dx=0,dy=0):return np.hypot(np.maximum(abs(v.real-dx)-l,0),np.maximum(abs(v.imag-dy)-w,0))-.2
        g=np.minimum.reduce([gap(.2,.1),gap(.1,.025,0,.15),gap(.1,.025,0,-.15),gap(.015,.015,.225),gap(.05,.05)])
        out[key]=dict(min_gap_m=g.min(),time=t[g.argmin()],red=int((g<0).sum()))
    if len(tr[0][1])==1:out.update(static_scan(f,scene,p,lambda x:x@R.T+T))
    if len(tr[0][1])>1:out['heartbeats']=Counter(x['live'] for x in rows(e/'contact_health.jsonl'))
    if len(tr[0][1])>1:out['contacts']=len(rows(e/'contacts.jsonl'))
    if (e/'motion.log').exists():out['events']=Counter(i['event'] for i in rows(e/'motion.log'))
    if (f/'filter.json').exists():out['filter']=read(f/'filter.json')
    if (f/'layers.json').exists():
        layers=read(f/'layers.json')
        for k in ['map','global','local']:
            layer=layers[k]
            out[k]=[layer['peak']['ghost'],layer['final']['ghost'],layer['final']['known'],layer['final']['ratio'],layer['widths']['door' if scene=='corridor' else 'aisle']]
    log=(e/'benchmark.log').read_text()
    out['failed']=log.count('plugin failed to plan')
    out['missed']=log.lower().count('control loop missed')
    out['clean']=all(x['empty'] for x in rows(e/'timeline.jsonl') if x['kind']=='REAP')
    t=np.array([x['source_timestamp'] for x in rows(e/'command_source.log') if x['source']=='controller_server'])
    dt=np.diff(t)/1e6
    u=dt[(dt>0)&(dt<=160)]
    out['control']=[len(dt),len(u),*np.percentile(u,[50,95,99]),1000/u.mean()] if len(u) else [len(dt),0,None,None,None,None]
    for k in ['reason','endpoint','roi','explore_distance_m','explore_time_s','first_return','total_time_s','task_wall_s']:
        out[k]=r.get(k)
    return out

if __name__=='__main__':
    paths=sorted(Path('runs').glob('step1[de]_*/40300?'))+sorted(f.parent for f in Path('runs/step2b_closed_loop').glob('42*/receipt.json'))
    print(json.dumps({p.name:review(p) for p in paths},indent=2,allow_nan=False))
