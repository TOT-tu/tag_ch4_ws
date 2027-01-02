"""Shared CH4 SLAM episode transport and multiseed runner."""
from contracts import *
import subprocess as sp,sys,os,shutil,fcntl,time,traceback
sys.path.insert(1,str(D))
sys.path.insert(2,str(D.parents[1]))
sys.path.extend([str(ROOT/'step1e/scripts'),str(ROOT/'analysis/step1b')])
import transport,probe,outcome
from transport import output
base=None
def write(p,obj):
    with p.open('x') as f:json.dump(obj,f,indent=2,allow_nan=False)
def status(state,**meta):
    tmp=base/'.status'
    tmp.write_text(json.dumps(dict(state=state,pid=os.getpid(),time=time.time(),**meta),indent=2))
    tmp.replace(base/'batch_status.json')
def flags(r,ep):
    s=r['scene']
    opts=transport.flags(r,ep)
    original=transport.H/'M3.yaml'
    derived=ROOT/'configs/M3_static_global.yaml'
    expected=yaml.safe_load(original.read_text())
    params=expected['global_costmap']['global_costmap']['ros__parameters']
    params['plugins'].remove('obstacle_layer')
    del params['obstacle_layer']
    require(expected==yaml.safe_load(derived.read_text()),'CONFIG_DIFF')
    target=':/opt/benchmark_ws/install/bme_ros2_navigation/share/bme_ros2_navigation/config/navigation.yaml:ro'
    if r['strategy']=='denoise':derived=ROOT/'configs/M3_denoise.yaml'
    if (r["strategy"] == "ours" and r["status"] in ("3A_R3", "3B", "3C", "3D")):
        derived=ROOT/"configs/M3_static_global_filtered.yaml"
        ref=yaml.safe_load(original.read_text())
        scan=ref["global_costmap"]["global_costmap"]["ros__parameters"]["obstacle_layer"]["scan"]
        require(scan["topic"]=="/scan" and r["strategy"]=="ours","RAW_SOURCE")
        scan["topic"]="/scan_static"
        require(ref==yaml.safe_load(derived.read_text()),"R3_DIFF")
    if r['strategy']!='raw':opts[opts.index(str(original)+target)]=str(derived)+target
    extra=["-e","CH4_MOTION=intermittent"]
    for p,target in [('scenes','/ch4/scenes'),('configs/step3','/ch4/configs/step3'),('configs/step1d','/ch4/configs/step1d'),('configs/step2b/corridor.sdf','/ch4/configs/step2b/corridor.sdf'),('step2b/scripts','/ch4/scripts'),
        ('frozen','/ch4/frozen'),('frozen/worlds/bookstore/models','/opt/benchmark_ws/simulation/worlds/bookstore/models'),
        (world(s,r['dynamic']),f'/opt/benchmark_ws/simulation/worlds/{s}/{s}.world')]:
        extra+=['-v',str(ROOT/p)+':'+target+':ro']
    if r['strategy'] in FILTERS:
        extra+=['-v',str(ROOT/'.tmp/step3/install/tag_ch4_dynamic_filter')+':/filter:ro','-v',str(ROOT/'configs/step2b/slam.yaml')+':/opt/benchmark_ws/install/bme_ros2_navigation/share/bme_ros2_navigation/config/slam_toolbox_mapping.yaml:ro']
        extra+=['-e','CH4_FILTER=1']
    return opts[:-3]+extra+['-e','GZ_PARTITION=ch4_'+str(r['run_id'])]+opts[-3:]
setup=transport.SETUP+'''
export LD_LIBRARY_PATH=/filter/lib:$LD_LIBRARY_PATH
export SDF_PATH=/ch4/frozen/worlds/bookstore/models
export GZ_SIM_RESOURCE_PATH=$SDF_PATH:$GZ_SIM_RESOURCE_PATH
'''
def free():
    require(os.getuid()==1000 and os.environ['DISPLAY']==':0' and Path(os.environ['XAUTHORITY']).is_file(),'DISPLAY')
    require(not output('docker','ps','-q') and shutil.disk_usage(base).free>10*2**30,'BUSY_OR_DISK')
    require(output('docker','image','inspect',IMAGE,'--format','{{.Id}}')==IMAGE,'IMAGE')
    sp.run(['xdpyinfo'],stdout=sp.DEVNULL,check=True)
def verify():
    free()
    sp.run(['sha256sum','--quiet','-c','assets.sha256'],cwd=transport.H,check=True)
    for name in ('install','deployment'):
        sp.run(['sha256sum','--quiet','-c',name+'.sha256'],cwd=transport.LOCK,check=True)
    sp.run(['sha256sum','--quiet','-c','docs/STEP3.sha256'],cwd=ROOT,check=True)
def check(mode):
    verify()
    ep=base/('check_'+str(time.time_ns()))
    ep.mkdir()
    cmd=setup+transport.PROBE+'''
cd /ch4/scripts
python3 -B -c "import inside,observe,verify_layer; from gz.msgs10.double_pb2 import Double"
python3 -B -c 'from rclpy.qos import *; assert all(qos_check_compatible(p,qos_profile_sensor_data)[0]!=QoSCompatibility.ERROR for p in (qos_profile_sensor_data,QoSProfile(depth=10)))'
for f in /ch4/configs/step1d/*.sdf /ch4/configs/step2b/*.sdf;do gz sdf -k "$f";done
'''
    sp.run(['docker','run','--rm',*flags(request(mode,plan(mode)[0],0),ep),cmd],check=True)
    require(os.access(ep/'write_probe',os.W_OK),'WRITE')
    write(ep/'pass.json',dict(time=time.time(),sha=sha(ROOT/'docs/STEP3.sha256')))
    print('PREFLIGHT_PASS')
def execute(folder,r):
    free()
    validate_request(r)
    ep=folder/'episode'
    ep.mkdir(parents=True)
    write(ep/'request.json',r)
    cid=output('docker','create','--name','ch4-'+str(r['run_id']),*flags(r,ep),setup+'exec python3 -Bu /ch4/scripts/inside.py')
    write(folder/'container.json',dict(id=cid,image=IMAGE))
    try:
        with (folder/'container.log').open('xb') as log:
            proc=sp.run(['docker','start','-a',cid],stdout=log,stderr=sp.STDOUT,timeout=1250)
        rc=output('docker','inspect','-f','{{.State.ExitCode}}',cid)
    finally:
        st=output('docker','inspect','-f','{{.State.Status}}',cid)
        if st=='running':sp.run(['docker','stop','-t','45',cid],timeout=65,check=True)
        output('docker','rm',cid)
        require(not output('docker','ps','-aq','--no-trunc','--filter','id='+cid),'REMOVE')
        write(folder/'removed.json',dict(id=cid,status=st))
    return proc.returncode==0 and rc=='0'
def contact_gate(e,r):
    cfg=read(ROOT/'scenes/routes.json')[r['scene']]
    expected={f"/world/{cfg['world']}/model/ch4_{n}/link/body/sensor/contact_{n}/contact" for n in cfg['bodies']}
    links=list(probe.lines(e/'contact_health.jsonl'))
    require(len(expected)==2 and len(links)>=5,'CONTACT_COUNT')
    for v in links:
        require(set(v['links'])==expected and v['live'] and all(min(x)>0 for x in v['links'].values()),'CONTACT')
    return len(links)

def accept(folder,r,out=None):
    from session_end import EXHAUSTED
    from failure_review import archive_failure
    out=folder if out is None else out
    import layers,re
    e=folder/'episode'
    outcome.cleanup(folder,r)
    layers.records(e)
    reason=read(e/'result.json')['reason']
    special=reason==EXHAUSTED or (reason=='WALL_TIMEOUT' and read(e/'actions.json')=={})
    require(out==folder or special,'SUPPLEMENT_ONLY')
    if r['dynamic']:
        contact_gate(e,r)
    else:
        truth=list(probe.lines(e/'truth.jsonl'))
        require(len(truth)>5 and all(set(p)=={'mogi_bot'} for _,p in truth) and all(0<=b[0]-a[0]<1e9 for a,b in zip(truth,truth[1:])),'WORLD_TRUTH')
        write(out/'safety_source.json',dict(method='世界真值几何间隙复核',samples=len(truth),contact_sensor=None))
    if special:
        archive_failure(folder,r,out)
    elif r['dynamic']:
        layers.audit(folder,r)
    else:
        layers.save(out/'receipt.json',layers.evaluate(folder,r))
        _,_,d=layers.start_transform(read(e/'world_start_pose.json'),read(e/'metrics/full_map_artifacts/numeric_tf_samples.json'))
        layers.save(out/'alignment.json',d)
    if r['dynamic']:
        for name in ['map','global','local']:
            series=read(out/(name+'_series.json'))
            require(series and len(series)==read(out/'layers.json')[name]['frames'],'SERIES')
    if r['strategy'] in FILTERS:
        final,=[l for l in (e/'filter.log').read_text().splitlines() if l.startswith('final ')]
        counts={k:int(v) for k,v in re.findall(r'(\w+)=(\d+)',final)}
        require({'total_frames','bootstrap_tf_fallback_frames','post_bootstrap_tf_fallback_frames','core_fallback_frames','masked_beams'}<=counts.keys() and counts['total_frames']>0,'FILTER')
        ts=[v[0] for v in probe.lines(e/'filtered.jsonl')]
        write(out/'filter.json',dict(**counts,hz=(len(ts)-1)*1e9/(ts[-1]-ts[0])))
    write(out/'accepted.json',r)

def cold(folder,r):
    e=folder/'episode'
    log=outcome.cleanup(folder,r,cold_boot=True)
    kinds={v['kind'] for v in log}
    require(all(v['empty'] is True for v in log if v['kind']=='REAP'),'CLEANUP')
    require('COLD_BOOT' in kinds and not kinds.intersection({'READY_STACK','START_ATTEMPT','SUBMIT'}),'NOT_PRESTART')
    require(not output('docker','ps','-aq','--no-trunc','--filter','id='+read(folder/'container.json')['id']),'REMOVE')
    roles=read(e/'cleanup.json')['roles']
    if r['strategy'] in FILTERS and sorted(roles)==['benchmark','filter']:
        require(not any((e/name).exists() for name in ('prestart_start_gate_audit.json','actions.json',
                'result.json','control.json','nav_diagnostic','metrics/episode_boundary_events.jsonl'))
                and not list(e.glob('decision_*.json')),'ACTION_UNCERTAIN')
        error,=[v for v in log if v['kind']=='EXCEPTION']
        evidence=dict(request=r,state='COLD',starts=0,error=error)
    else:
        evidence=outcome.cold(folder,r)
    error=evidence['error']
    msg=error['message']
    timeout=error['error'] in ('TimeoutExpired','TimeoutError')
    if 'persistent_lifecycle_gate.py' in msg and error['error']=='CalledProcessError':
        gate=read(e/'persistent_lifecycle_gate_summary.json')
        timeout=(gate['run_id']==r['episode_id'] and gate['status']=='FAIL' and
                 gate['phase_results']=={'INITIAL_WAIT':False} and gate['rounds'] and
                 gate['ended_wall_time']-gate['rounds'][0]['recorded_wall_time']>=gate['initial_deadline_s']-3)
    require((timeout and ('persistent_lifecycle_gate.py' in msg or 'e1_runtime_readiness.py' in msg))
            or (error['error']=='ValueError' and msg=='MULTIPLE_RPC_FAILURES'),'NOT_COLD')
    text=(e/'benchmark.log').read_text(errors='replace').lower()
    require('begin navigating' not in text,'ACTION_UNCERTAIN')
    if 'filter' in roles:
        text+='\n'+(e/'filter.log').read_text(errors='replace').lower()
    text="\n".join(line for line in text.splitlines() if line!="[gazebo-1] failed to load driver: nvidia-drm")
    require(not any(x in text for x in ('failed to load','failed to parse','invalidparameter','error code',
                'invalid parameter','parameter mismatch','traceback','[fatal]','segmentation fault',
                'no space left','not found in the plugin','terminate called')),'TECHNICAL')
    free()
    return evidence

def run_slot(mode,row):
    for k in range(1 if mode=="3A_R3" else 4):
        r=request(mode,row,k)
        folder=base/str(r['run_id'])
        if folder.exists():
            require(read(folder/'episode/request.json')==r,'IDENTITY')
            if (folder/'accepted.json').exists():
                require(read(folder/'accepted.json')==r and read(folder/'receipt.json')['request']==r,'RECEIPT')
                outcome.cleanup(folder,r)
                return folder
            supplement=base/'review'/folder.name
            if (supplement/'accepted.json').exists():
                from failure_review import failure
                require(read(supplement/'accepted.json')==r and
                        read(supplement/'receipt.json')==failure(folder,r),'SUPPLEMENT')
                return folder
            record=cold(folder,r)
            path=base/(folder.name+'_cold.json')
            if (folder/'cold.json').exists():path=folder/'cold.json'
            if not path.exists():write(path,record)
            require(record==read(path),'UNRESOLVED')
        else:
            status('RUNNING',request=r)
            if execute(folder,r):
                accept(folder,r)
                return folder
            write(folder/'cold.json',cold(folder,r))
        require(mode!="3A_R3" and k<3,"COLD_LIMIT")

def preflight(selected):
    for i,mode in enumerate(BATCHES,1):
        methods=['raw','ours'] if i==3 else ['raw','static_global','denoise','cluster_kf','ours']
        scenes=[('bookstore','S0'),('corridor','C0')]
        if i in (1,2):scenes=[scenes[i-1]]
        specs=[(s,p,k,m,i!=3) for s,p in scenes for k in range(4301,4304 if i==3 else 4305) for m in methods]
        expected=[[430000+1000*i+n,*v] for n,v in enumerate(specs,1)]
        if mode=="3A_R3":
            expected=[[431200+i,"bookstore","S0",4300+i,"ours",True] for i in (1,2,3,4)]
        if mode=="3D":
            expected=[[434001+i,s,p,k,m,True] for i,(s,p,k,m) in enumerate(
                (s,p,k,m) for s,p in [("bookstore","S1"),("corridor","C1")]
                for k in (4301,4302) for m in ("raw","ours"))]
        require(plan(mode)==expected,"PLAN")
        for row in plan(mode):
            r=request(mode,row,0)
            validate_request(r)
            opts=flags(r,base)
            require(('CH4_FILTER=1' in opts)==(r['strategy'] in FILTERS),'FILTER_MOUNT')
            if r['dynamic']:
                import xml.etree.ElementTree as ET
                tree=ET.parse(world(r['scene'],True))
                cfg=read(ROOT/'scenes/routes.json')[r['scene']]
                require(len(cfg['bodies'])==2 and tree.find('world').get('name')==cfg['world'],'WORLD')
                for n in cfg['bodies']:
                    require(tree.find(f".//model[@name='ch4_{n}']//sensor[@name='contact_{n}']/contact/collision") is not None,'CONTACT_SDF')
    den=yaml.safe_load((ROOT/'configs/M3_denoise.yaml').read_text())
    p=den['global_costmap']['global_costmap']['ros__parameters']
    require(p['plugins'].pop(2)=='denoise_layer' and p.pop('denoise_layer')['plugin']=='nav2_costmap_2d::DenoiseLayer','DENOISE')
    require(den==yaml.safe_load((transport.H/'M3.yaml').read_text()),'DENOISE_DIFF')
    check(selected)

def main():
    global base
    import argparse
    parser=argparse.ArgumentParser()
    parser.add_argument('--batch',required=True,choices=BATCHES)
    parser.add_argument('--authorized',action='store_true')
    args=parser.parse_args()
    mode=args.batch
    base=ROOT/'runs/step3_multiseed'/('batch'+mode.lower())
    base.mkdir(parents=True,exist_ok=True)
    with (base.parent/'lock').open('a') as f:
        fcntl.flock(f,fcntl.LOCK_NB|fcntl.LOCK_EX)
        if not args.authorized:
            preflight(mode)
            return
        verify()
        digest=sha(ROOT/'docs/STEP3.sha256')
        require(any(time.time()-read(p)['time']<43200 and read(p)['sha']==digest for p in base.glob('check_*/pass.json')),'CHECK')
        freeze=base/'freeze.sha256'
        if freeze.exists():require(sha(freeze)==digest,'DRIFT')
        else:shutil.copyfile(ROOT/'docs/STEP3.sha256',freeze)
        if (base/'batch_status.json').exists() and read(base/'batch_status.json')['state']=='COMPLETE':return
        status('RUNNING',batch=mode)
        try:
            for row in plan(mode):
                verify()
                folder=run_slot(mode,row)
                print('ACCEPTED',folder.name,flush=True)
            verify()
            status('COMPLETE',batch=mode)
        except BaseException as exc:
            status('HOLD',error=repr(exc),prior=read(base/'batch_status.json'))
            raise

if __name__=='__main__':main()
