"""Single-container CH4 raw-scan evaluation."""
from contracts import *
import subprocess as sp,sys,os,shutil,fcntl,time,traceback
sys.path.insert(1,str(D))
sys.path.insert(2,str(D.parents[1]))
sys.path.extend([str(ROOT/'step1e/scripts'),str(ROOT/'analysis/step1b')])
import transport,probe,outcome
from transport import output
base=ROOT/'runs/step2b_closed_loop'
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
    if r['strategy']!='raw':opts[opts.index(str(original)+target)]=str(derived)+target
    extra=["-e","CH4_MOTION=intermittent"]
    for p,target in [('scenes','/ch4/scenes'),('configs','/ch4/configs'),('step2b/scripts','/ch4/scripts'),
        ('frozen','/ch4/frozen'),('frozen/worlds/bookstore/models','/opt/benchmark_ws/simulation/worlds/bookstore/models'),
        (world(s,r['dynamic']),f'/opt/benchmark_ws/simulation/worlds/{s}/{s}.world')]:
        extra+=['-v',str(ROOT/p)+':'+target+':ro']
    if r['strategy']!='raw':
        extra+=['-v',str(ROOT/'.tmp/step2b/install/tag_ch4_dynamic_filter')+':/filter:ro','-v',str(ROOT/'configs/step2b/slam.yaml')+':/opt/benchmark_ws/install/bme_ros2_navigation/share/bme_ros2_navigation/config/slam_toolbox_mapping.yaml:ro']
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
    sp.run(['sha256sum','--quiet','-c','docs/STEP2B.sha256'],cwd=ROOT,check=True)
def check():
    verify()
    ep=base/('check_'+str(time.time_ns()))
    ep.mkdir()
    cmd=setup+transport.PROBE+'''
cd /ch4/scripts
python3 -B -c "import inside,observe; from gz.msgs10.double_pb2 import Double"
for f in /ch4/configs/step1d/*.sdf /ch4/configs/step2b/*.sdf;do gz sdf -k "$f";done
'''
    sp.run(['docker','run','--rm',*flags(request('batch',plan('batch')[0],0),ep),cmd],check=True)
    require(os.access(ep/'write_probe',os.W_OK),'WRITE')
    write(ep/'pass.json',dict(time=time.time(),sha=sha(ROOT/'docs/STEP2B.sha256')))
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
def run_one(mode,row,k):
    r=request(mode,row,k)
    folder=base/str(r['run_id'])
    require(not folder.exists(),'DUPLICATE')
    status('RUNNING',request=r)
    require(execute(folder,r),'EXIT')
    log=outcome.cleanup(folder,r)
    import layers,re
    e=folder/'episode'
    layers.records(e)
    if r["dynamic"]:
        links=list(probe.lines(e/"contact_health.jsonl"))
        require(sum(v["live"] and len(v["links"])==7 for v in links)>=5 and links[-1]["live"],"CONTACT")
    else:
        truth=list(probe.lines(e/"truth.jsonl"))
        require(len(truth)>5 and all(set(p)=={"mogi_bot"} for _,p in truth) and all(0<=b[0]-a[0]<1e9 for a,b in zip(truth,truth[1:])),"WORLD_TRUTH")
        write(folder/"safety_source.json",dict(method="世界真值几何间隙复核",samples=len(truth),contact_sensor=None))
    if mode=='probe':
        require(not read(e/'actions.json') and not any(v['kind']=='START_ATTEMPT' for v in log),'START')
        require(all(v['code']==0 for v in log if v['kind']=='REAP'),'EXIT')
        return
    layers.save(folder/'receipt.json',layers.evaluate(folder,r))
    _,_,d=layers.start_transform(read(e/'world_start_pose.json'),read(e/'metrics/full_map_artifacts/numeric_tf_samples.json'))
    layers.save(folder/'alignment.json',d)
    if r['strategy']=='ours':
        final,=[l for l in (e/'filter.log').read_text().splitlines() if l.startswith('final ')]
        counts={k:int(v) for k,v in re.findall(r'(\w+)=(\d+)',final)}
        ts=[v[0] for v in probe.lines(e/'filtered.jsonl')]
        write(folder/'filter.json',dict(**counts,hz=(len(ts)-1)*1e9/(ts[-1]-ts[0])))
    write(folder/'accepted.json',r)

if __name__=='__main__':
    mode=sys.argv[1]
    if mode=='check':check();sys.exit()
    with (base/'lock').open('a') as f:
        fcntl.flock(f,fcntl.LOCK_NB|fcntl.LOCK_EX)
        try:
            verify()
            require(any(time.time()-read(p)['time']<43200 and read(p)['sha']==sha(ROOT/'docs/STEP2B.sha256') for p in base.glob('check_*/pass.json')),'CHECK')
            require(sys.argv[2:]==['--authorized'],'AUTH')
            require(mode=="static","MODE")
            rows=plan("batch")[4:]
            require([x[0]+100 for x in rows]==list(range(421105,421109)) and all(not x[-1] for x in rows),"STATIC")
            for row in rows:run_one("batch",row,1)
            status('COMPLETE',mode=mode)
        except BaseException as exc:
            status('HOLD',error=repr(exc),prior=read(base/'batch_status.json'))
            raise
