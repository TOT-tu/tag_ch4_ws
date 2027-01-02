"""CH4 identities only. Loaded before the unmodified local evaluation library."""
import json, yaml, hashlib
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
if ROOT.name=='step2b':ROOT=ROOT.parent
D=Path('/src/scripts/eval49') if ROOT==Path('/ch4') else ROOT/'runs/step1b_deploy/src/scripts/eval49'
DOC=D.parents[1]/'docs/chapter2'
IMAGE='sha256:8a4fb7bc31bc7ea81893e34e5d979acd02bf8f220ed95f17c56500242c2a1e59'
def read(p):return json.loads(Path(p).read_bytes())
def require(cond,msg):
    if not cond:raise ValueError(msg)
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
CONFIG=read(D/'methods.json')
METHODS=CONFIG['methods']
def limits(r):return CONFIG['scenes'][r['scene']]
FILTERS=('cluster_kf','ours')
BATCHES=('3A','3B','3C','3A_R3','3D')
def plan(mode):
    return yaml.safe_load((ROOT/'configs/step3/plan.yaml').read_text())[mode]
def request(mode,row,k):
    n,s,start,seed,strategy,dynamic=row
    require(0<=k<=3 and row in plan(mode),'IDENTITY')
    number=n+100*k
    return dict(scene=s,start=start,block={'S0':'B0','S1':'B1'}.get(start,start)+'-CH4',method='JDA',
        seed=seed,controller='M3',status=mode,slot=n,run_id=number,episode_id=f'CH4_{number}',
        strategy=strategy,dynamic=dynamic,dynamic_sha=sha(world(s,dynamic)))
def validate_request(r):
    require(r['status'] in BATCHES and any(r==request(r['status'],x,k) for x in plan(r['status']) for k in range(4)),'NOT_AUTHORIZED')
    s=r['scene']
    cfg=read(D.parent/'e2/config'/f'{s}_multistart_starts.json')
    require(cfg['benchmark_image_id']==IMAGE and cfg['benchmark_world_sha256']==sha(ROOT/f'frozen/worlds/{s}/{s}.world'),'STATIC_WORLD')
    if r['start']=='VIEW':
        cfg['starts']['VIEW']=dict(world_x_m=1.,world_y_m=1.85,world_z_m=.11,world_yaw_rad=0.)
    cfg['benchmark_world_sha256']=r['dynamic_sha']
    return cfg

def world(scene,dynamic):
    if not dynamic:return ROOT/f'frozen/worlds/{scene}/{scene}.world'
    return ROOT/('configs/step1d/bookstore.sdf' if scene=='bookstore' else 'configs/step2b/corridor.sdf')
