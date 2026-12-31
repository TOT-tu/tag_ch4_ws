"""Run from repository root: python3 -B analysis/step3/audit3c.py 3C, then document3c.py OUTPUT_DIR."""
from report import *
from mesh_review import points, np, cKDTree, rotation, Image, zlib, base64, section, supported
assert batch=="3C" and read(base/"batch_status.json")["state"]=="COMPLETE"
output=Path(tempfile.mkdtemp(prefix="3c-",dir=root/".tmp"))
print(output)
names,clouds=zip(*points())
xy=np.concatenate(clouds)
tree=cKDTree(xy)
def mesh(tr):
    best=10.
    for t,d in tr:
        X,Y,_,yaw=d['mogi_bot']
        ids=tree.query_ball_point([X,Y],max(.7,min(best+.25,2.)))
        if not ids:continue
        rel=(xy[ids]-[X,Y])@rotation(yaw)
        for l,w,dx,dy in [(.2,.1,0,0),(.1,.025,0,.15),(.1,.025,0,-.15),(.015,.015,.225,0),(.05,.05,0,0)]:
            best=min(best,np.linalg.norm(np.maximum(abs(rel-[dx,dy])-[l,w],0),axis=1).min())
    return best
def widths(f,scene):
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
    for layer in ('map','global'):
        vals=[]
        for t,frame,w,h,res,o,raw in rows(f/'episode'/(layer+'.jsonl')):
            grid=np.frombuffer(zlib.decompress(base64.b64decode(raw)),dtype='i1').reshape(h,w)
            x,y=np.floor((points-o[:2])/res).astype(int).T
            if min(x)<0 or max(x)>=w or min(y)<0 or max(y)>=h:continue
            z=grid[y,x]
            if (z<0).any():continue
            vals.append((np.diff(np.flatnonzero(np.r_[True,z==100,True])).max()-1)*.05)
        out[layer+'_min']=min(vals) if vals else None
        out[layer+'_end']=section(f,scene)[layer]['width_m']
        out[layer+'_known']=len(vals)
        a,b=np.where(im==0)
        wall=cKDTree((origin+.05*(np.stack([b,a],1)+.5))@rotation(align['world_to_map_yaw_rad']).T+align['world_to_map_translation_xy_m'])
        a,b=np.where(grid==100)
        out[layer+'_outliers']=int((wall.query((np.stack([b,a],1)+.5)*res+o[:2])[0]>.15).sum())
    return out
data=[]
for row in plan:
    x=trial(row)
    f=base/str(x['run']);e=f/'episode'
    for p in [f/'receipt.json',f/'alignment.json',e/'world_start_pose.json']:assert read(p)
    sa=read(f/'safety_source.json')
    assert sa['contact_sensor']==None and sa['method']=='世界真值几何间隙复核'
    g=read(e/'graph.json')
    assert {'local_costmap','collision_monitor'}<=set(g['/scan']['sub'])
    assert {'slam_toolbox','global_costmap'}<=set(g['/scan_static' if x['method']=='ours' else '/scan']['sub'])
    tr=rows(e/'truth.jsonl')
    dt=np.diff([v[0] for v in tr])*1e-9
    assert min(dt)>=0 and max(dt)<1 and len(tr)==sa['samples']
    n,lost,far=supported(f)
    x.update(widths(f,x['scene']))
    x.update(samples=n,lost=lost,retain=100*(1-lost/n),truth_hz=1/dt.mean(),gap_s=max(dt),clearance=mesh(tr) if x['scene']=='bookstore' else review(f)['static_grid_gap_m'])
    if x['method']=='ours':
        assert {len(base64.b64decode(v[-1]))//4 for v in rows(e/'scan.jsonl')}=={720}
        x['mask_pct']=100*x['filter_masked_beams']/(720*x['filter_total_frames'])
    data.append(x)
    print(x['run'],n,lost,x['clearance'],x['map_min'],x['map_end'],x['map_outliers'],x['global_outliers'])
(output/'audit.json').write_text(json.dumps(data,ensure_ascii=False,indent=2,allow_nan=False,default=lambda x:x.item()))
