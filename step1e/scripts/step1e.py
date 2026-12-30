"""Single-container CH4 raw-scan evaluation."""
from contracts import *
import subprocess as sp,sys,os,shutil,fcntl,time,traceback
sys.path.insert(1,str(D))
sys.path.insert(2,str(D.parents[1]))
import transport,probe,outcome
from transport import output
base=ROOT/'runs/step1e_denoise_baseline'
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
    derived=ROOT/'configs/M3_denoise.yaml'
    expected=yaml.safe_load(original.read_text())
    params=expected['global_costmap']['global_costmap']['ros__parameters']
    params['plugins'].insert(2,'denoise_layer')
    params['denoise_layer']=dict(plugin='nav2_costmap_2d::DenoiseLayer',enabled=True,minimal_group_size=2,group_connectivity_type=8)
    require(expected==yaml.safe_load(derived.read_text()),'CONFIG_DIFF')
    target=':/opt/benchmark_ws/install/bme_ros2_navigation/share/bme_ros2_navigation/config/navigation.yaml:ro'
    require(r['slot']==403003,'SLOT')
    opts[opts.index(str(original)+target)]=str(derived)+target
    extra=["-e","CH4_MOTION=intermittent"]
    for p,target in [('scenes','/ch4/scenes'),('configs','/ch4/configs'),('step1e/scripts','/ch4/scripts'),
        ('frozen','/ch4/frozen'),('frozen/worlds/bookstore/models','/opt/benchmark_ws/simulation/worlds/bookstore/models'),
        ('configs/step1d/'+s+'.sdf',f'/opt/benchmark_ws/simulation/worlds/{s}/{s}.world')]:
        extra+=['-v',str(ROOT/p)+':'+target+':ro']
    return opts[:-3]+extra+['-e','GZ_PARTITION=ch4_'+str(r['run_id'])]+opts[-3:]
setup=transport.SETUP+'''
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
    sp.run(['sha256sum','--quiet','-c','docs/STEP1E.sha256'],cwd=ROOT,check=True)
def check():
    verify()
    ep=base/('check_'+str(time.time_ns()))
    ep.mkdir()
    cmd=setup+transport.PROBE+'''
cd /ch4/scripts
python3 -B -c "import inside,observe; from gz.msgs10.double_pb2 import Double"
for f in /ch4/configs/step1d/*.sdf;do gz sdf -k "$f";done
'''
    sp.run(['docker','run','--rm',*flags(request('batch',plan('batch')[0],0),ep),cmd],check=True)
    require(os.access(ep/'write_probe',os.W_OK),'WRITE')
    write(ep/'pass.json',dict(time=time.time(),sha=sha(ROOT/'docs/STEP1E.sha256')))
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
def one(mode,row):
    for k in range(4):
        r=request(mode,row,k)
        folder=base/str(r['run_id'])
        status('RUNNING',request=r)
        e=folder/'episode'
        if not execute(folder,r):
            cold=outcome.cold(folder,r)
            msg=cold['error']['message']
            require('persistent_lifecycle_gate.py' in msg or 'e1_runtime_readiness.py' in msg or msg=='MULTIPLE_RPC_FAILURES','NOT_COLD')
            text=(e/'benchmark.log').read_text(errors='replace')
            require(not any(x in text for x in ('Failed to load','Failed to parse','InvalidParameter','Error Code','failed to parse')),'TECHNICAL')
            free()
            write(folder/'cold.json',cold)
            require(k<3,'COLD_LIMIT')
            continue
        log=outcome.cleanup(folder,r)
        report=probe.measure(e,r)
        write(folder/'truth_stats.json',report)
        if mode=='probe':
            require(not any(x['kind']=='START_ATTEMPT' for x in log) and not read(e/'actions.json'),'START')
            probe.validate(report)
        else:
            from layers import audit
            audit(folder,r)
        write(folder/'accepted.json',r)
        print('PASS',r,report,flush=True)
        return

def run(mode):
    verify()
    lock=sha(ROOT/'docs/STEP1E.sha256')
    require(any(time.time()-read(p)['time']<43200 and read(p)['sha']==lock for p in base.glob('check_*/pass.json')),'CHECK')
    if mode=='batch':
        require(all(read(ROOT/'runs/step1b_raw'/str(n)/'accepted.json')['status']=='probe' for n in (400005,400006)),'PROBES')
        import layers
    for row in plan(mode):
        one(mode,row)
    if mode=='probe':write(base/'probes.json',dict(sha=lock))
    else:layers.finish(base)
    status('COMPLETE',mode=mode)
if __name__=='__main__':
    with (base/'lock').open('a') as f:
        fcntl.flock(f,fcntl.LOCK_NB|fcntl.LOCK_EX)
        if sys.argv[1:]==['check']:check()
        else:
            require(sys.argv[1:] in (['batch','--authorized'],),'SCOPE')
            try:run(sys.argv[1])
            except BaseException as exc:
                status('HOLD',error=repr(exc),prior=read(base/'batch_status.json') if (base/'batch_status.json').exists() else None)
                raise
