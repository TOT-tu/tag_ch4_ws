"""Offline diagnostics on the frozen 5 cm world grid."""
import re,zlib,zipfile,tempfile
from PIL import Image
from probe import *
from ch4_result import evaluate
from ch4_roi import start_transform

def save(p,v):
    with p.open('x') as f:json.dump(v,f,indent=2,allow_nan=False)

def records(e):
    counts=json.loads((e/'layers.log').read_text().split('CLOSED ')[-1])
    for k,n in counts.items():
        require(sum(1 for _ in lines(e/(k+'.jsonl')))==n and (n or k=='contacts'),'STREAM_'+k)
    return counts

def measure_layers(e,r,R,T,begin,end):
    scene=r['scene']
    routes=read(ROOT/'scenes/routes.json')[scene]['bodies']
    truth=list(lines(e/'truth.jsonl'))
    times=np.array([t for t,_ in truth])
    path=np.array([[p['ch4_'+k][:2] for k in routes] for _,p in truth])
    bot=np.array([p['mogi_bot'][:2] for _,p in truth])
    tf=list(lines(e/'tf.jsonl'))
    tt=np.array([p['tf_ns'] for p in tf])
    maps=ROOT/'frozen/benchmark/maps'
    cfg=yaml.safe_load((maps/(scene+'_world.yaml')).read_text())
    static=np.array(Image.open(maps/cfg['image']))[::-1]
    origin=np.array(cfg['origin'][:2])
    points=[];sections={}
    for k,b in routes.items():
        a=np.array(b['start']);z=np.array(b['end'])
        anchor=(a+z)/2 if k!='door' else np.array([-5.55,2.])
        axis=int(np.argmax(z-a))
        u,v=np.floor((anchor-origin)/.05).astype(int)
        line=static[v,:] if axis else static[:,u]
        j=u if axis else v
        lo=hi=j
        while lo>0 and line[lo-1]==254:lo-=1
        while hi+1<len(line) and line[hi+1]==254:hi+=1
        strip=np.tile([u,v],(hi-lo+1,1))
        strip[:,1-axis]=np.arange(lo,hi+1)
        sections[k]=strip
    y,x=np.where(static==254)
    xy=origin+.05*(np.stack((x,y),1)+.5)
    mask=np.zeros(len(x),bool)
    for b in routes.values():
        mask|=np.linalg.norm(xy-np.clip(xy,b['start'],b['end']),axis=1)<=.2
    n=int(mask.sum())
    xy=np.vstack([xy[mask]]+[origin+.05*(s+.5) for s in sections.values()])
    mapped=xy@R.T+T
    output=dict(min_center_m=float(np.linalg.norm(path-bot[:,None],axis=2).min()),contacts=list(lines(e/'contacts.jsonl')))
    for layer in ('map','global','local'):
        frames=[];seen=np.zeros(n,bool);old=0
        for t,frame,w,h,res,o,raw in lines(e/(layer+'.jsonl')):
            if not begin<=t<=end:continue
            require(frame==('odom' if layer=='local' else 'map') and abs(o[3])<1e-6,'FRAME')
            i=int(np.argmin(abs(times-t)))
            if abs(times[i]-t)>6e7:continue
            grid=np.frombuffer(zlib.decompress(base64.b64decode(raw)),dtype='i1').reshape(h,w)
            p=mapped
            if frame=='odom':
                j=np.argmin(abs(tt-t))
                if abs(tt[j]-t)>250000000:continue
                x0,y0,q=tf[j]['map_odom'];c,s=math.cos(q),math.sin(q)
                p=(p-[x0,y0])@np.array([[c,-s],[s,c]])
            u,v=np.floor((p-o[:2])/res).astype(int).T
            valid=(u>=0)&(v>=0)&(u<w)&(v<h)
            data=np.full(len(xy),-1)
            data[valid]=grid[v[valid],u[valid]]
            for pos in path[old:i+1]:
                for a in pos:seen|=np.square(xy[:n]-a).sum(1)<=.04
            old=i+1
            live=np.linalg.norm(xy[:,None]-path[i],axis=2).min(1)<=.25
            eligible=seen&~live[:n]&(data[:n]>=0)
            ghost=eligible&(data[:n]==100)
            cnt=int(ghost.sum());den=int(eligible.sum())
            row=dict(ns=t,ghost=cnt,known=den,area=cnt*.0025,ratio=cnt/den if den else None)
            off=n
            for k,strip in sections.items():
                sl=slice(off,off+len(strip));off+=len(strip)
                if not live[sl].any() and min(data[sl])>=0:
                    edges=np.flatnonzero(np.r_[True,data[sl]==100,True])
                    row[k]=float((np.diff(edges).max()-1)*.05)
            frames.append(row)
        require(frames,'NO_FRAMES_'+layer)
        widths={k:[len(a),len(strip)*.05,min(a,default=None)] for k,strip in sections.items()
                for a in [[f[k] for f in frames if k in f]]}
        output[layer]=dict(final=frames[-1],peak=max(frames,key=lambda x:x['ghost']),widths=widths,frames=len(frames))
        save(e.parent/(layer+'_series.json'),frames)
    return output

def audit(folder,r):
    e=folder/'episode'
    counts=records(e)
    receipt=evaluate(folder,r)
    save(folder/'receipt.json',receipt)
    R,T,d=start_transform(read(e/'world_start_pose.json'),read(e/'metrics/full_map_artifacts/numeric_tf_samples.json'))
    save(folder/'alignment.json',d)
    events=list(lines(e/'metrics/episode_boundary_events.jsonl'))
    begin=events[0]['sim_time_ns']
    end=events[-1]['sim_time_ns']
    if not receipt['returned']:
        snap=read(e/'metrics/full_map_artifacts/terminal_failure_last_valid.json')
        require(snap['status']=='VALID' and snap['run_id']==r['episode_id'] and receipt['endpoint']=='FAIL','BAD_FAILURE_FRAME')
        end=snap['stamp_ns']
    require(end>begin,'BAD_INTERVAL')
    out=measure_layers(e,r,R,T,begin,end)
    out['interval']=[begin,end]
    out['counts']=counts
    save(folder/'layers.json',out)

def finish(base):
    files=[p for p in base.rglob('*') if p.is_file() and p.parent!=base]
    sums=base/'SHA256SUMS'
    with sums.open('x') as f:
        for p in sorted(files):print(sha(p),'',p.relative_to(base),file=f)
    with zipfile.ZipFile(base/'raw.zip','x',8) as z:
        for p in files+[sums]:z.write(p,p.relative_to(base))
    with tempfile.TemporaryDirectory(dir=base) as d,zipfile.ZipFile(base/'raw.zip') as z:
        z.extractall(d)
        for p in files+[sums]:require(sha(p)==sha(Path(d)/p.relative_to(base)),'ARCHIVE')
    print('ZIP_PASS',len(files),flush=True)
