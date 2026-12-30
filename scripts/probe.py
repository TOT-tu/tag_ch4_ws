"""Geometry tests on recorded world poses and ROS laser ranges, not on commands."""
from contracts import *
import base64,math,numpy as np

def lines(p):
    with p.open() as f:
        for l in f:yield json.loads(l)

def measure(e,r):
    tracks=read(ROOT/'scenes/routes.json')[r['scene']]['bodies']
    frames=list(lines(e/'truth.jsonl'))
    t=np.array([v[0] for v in frames],dtype=np.int64)
    require(len(t)>2 and np.all(np.diff(t)>=0),'TRUTH_CLOCK')
    def track(name):return np.array([v[1][name] for v in frames])
    robot=track('mogi_bot')
    start=int(next(x.split()[-1] for x in (e/'motion.log').read_text().splitlines() if x.startswith('SCENE_CLOCK_START_NS')))
    selected=t>=start
    require(selected.any(),'EMPTY_MOTION')
    data=dict(samples=len(t),duration_s=(t[-1]-start)/1e9,
              robot_range_m=float(np.linalg.norm(np.ptp(robot[:,:2],axis=0))),
              max_gap_s=float(np.diff(t).max()/1e9),tracks={})
    poses={}
    for name,s in tracks.items():
        pts=track('ch4_'+name)[:,:2]
        poses[name]=pts
        a=np.array(s['start']);b=np.array(s['end'])
        length=np.linalg.norm(b-a)
        q=(pts[selected]-a)@((b-a)/length)
        pos=0
        for x in q:
            if (x<=.05 if pos%2==0 else x>=length-.05):pos+=1
        data['tracks'][name]=dict(roundtrips=max(0,(pos-1)//2),max_overrun_m=float(
            np.max(np.linalg.norm(pts-np.clip(pts,a,b),axis=1))),travel_m=float(np.ptp(q)),
            scan_frames=0,hits=0,clear_frames=0,clear_hits=0)
    for ts,amin,inc,encoded in lines(e/'scan.jsonl'):
        if ts<start or ts>t[-1]:continue
        j=np.searchsorted(t,ts)
        if j and ts-t[j-1]<t[j]-ts:j-=1
        if abs(ts-t[j])>60e6:continue
        ranges=np.frombuffer(base64.b64decode(encoded),dtype='<f4')
        ang=amin+np.arange(len(ranges))*inc+robot[j,3]
        for name,xy in poses.items():
            dx,dy=xy[j]-robot[j,:2]
            dist=np.hypot(dx,dy)
            if dist<.25 or dist>10:continue
            along=dx*np.cos(ang)+dy*np.sin(ang)
            perp=dx*np.sin(ang)-dy*np.cos(ang)
            rays=(along>0)&(abs(perp)<.18)
            if not rays.any():continue
            expect=along[rays]-np.sqrt(.04-perp[rays]**2)
            diff=ranges[rays]-expect
            hit=int(np.count_nonzero(abs(diff)<.07)>=2)
            z=data['tracks'][name]
            z['scan_frames']+=1
            z['hits']+=hit
            if np.count_nonzero(diff<-.07)<len(diff)/2:
                z['clear_frames']+=1
                z['clear_hits']+=hit
    return data

def validate(data):
    require(data['robot_range_m']<.05,'ROBOT_MOVED')
    require(data['duration_s']>=34 and data['max_gap_s']<.25,'TRUTH_GAP')
    for name,v in data['tracks'].items():
        require(v['max_overrun_m']<.001,'RAIL_LIMIT_'+name)
        require(v['roundtrips']>=2,'ROUNDTRIPS_'+name)
        require(v['clear_frames']>=20 and v['clear_hits']==v['clear_frames'],'LIDAR_'+name)
