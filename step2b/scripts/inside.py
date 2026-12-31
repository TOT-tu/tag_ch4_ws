"""Step 1B in-container entry. Reuse V5B without editing the deployment."""
from contracts import *
import sys,os,shutil,time,subprocess
sys.path.insert(1,str(D))
import rclpy
from rclpy.utilities import get_rmw_implementation_identifier
from runtime import E,save,trace,guards,collectors,Processes,benchmark,E2
from adapters import Native
from session_end import ExhaustionMonitor
from response import lifecycle
from scripts.e2 import read_gazebo_entity_pose as gp

class MonitoredNative(ExhaustionMonitor, Native):
    explorer_log = E / "explorer.log"

    def record_exhaustion(self, event):
        trace("EXPLORER_TERMINAL", evidence=event)

def pose(r,cfg,alg):
    s=r['scene']
    ref=E2/'config'/f'{s}_multistart_starts.json'
    p=cfg['starts'][r['start']]
    values=[p['world_'+k+'_m'] for k in 'xyz']+[p['world_yaw_rad']]
    meta=dict(scene_id=s,start_name=r['start'],start_alias=r['block'][:2],start_pose_sha256=gp.canonical_sha256(values),
              start_config_sha256=sha(ref),world_sha256=r['dynamic_sha'],scene_sha256=r['dynamic_sha'],
              static_reference_sha256=read(ref)['benchmark_world_sha256'],episode_id=r['episode_id'],algorithm_runtime_sha=alg)
    got=gp.read('corridor' if s=='corridor' else 'default','mogi_bot',p,E/'gazebo_initial_entity_pose.json',meta)
    require(got['status']=='PASS','WORLD_START')
    save('world_start_pose.json',got)

def main():
    r=read(E/'request.json')
    cfg=validate_request(r)
    probe=r['status']=='probe'
    shutil.copyfile(E/'request.json',E/'episode_request.json')
    lock=read(DOC/'v647/release.json')
    a,x=lock['algorithm'],lock['explorer']
    manifest=guards.validate_manifest(Path('/validation/deployment_manifest.json'),a,x)
    actual=get_rmw_implementation_identifier()
    trace('ENV',actual_rmw=actual,configured_rmw='default',algorithm=a,explorer=x)
    require(actual=='rmw_fastrtps_cpp','RMW')
    stack=Processes()
    try:
        trace('COLD_BOOT')
        benchmark(stack,r,cfg)
        trace('READY_STACK')
        rclpy.init()
        os.environ.update(TAG_CH2_ALGORITHM_RUNTIME_SHA=a,TAG_CH2_EXPLORER_RUNTIME_SHA=x)
        collectors(stack,r['episode_id'],a)
        stack.launch('layers','python3','/ch4/scripts/observe.py')
        adapter=MonitoredNative(stack,r)
        adapter.prepare(manifest)
        pose(r,cfg,a)
        trace('READINESS_RPC',warnings=lifecycle(E))
        from verify_layer import verify
        verify(r)
        adapter.wait(lambda:(E/'layers_ready.json').exists(),25)
        if r['dynamic']:
            stack.launch('motion','python3','-u','/ch4/scenes/motion.py',r['scene'])
            adapter.wait(lambda:'SCENE_CLOCK_START_NS' in (E/'motion.log').read_text(),15)
        adapter.gate(probe_only=probe)
        if probe:
            trace('PROBE_ONLY')
            t=adapter.node.get_clock().now().nanoseconds
            adapter.wait(lambda:adapter.node.get_clock().now().nanoseconds-t>=16e9,110)
            require(not adapter.goals and not adapter.events,'UNEXPECTED_MOTION')
            reason='PROBE_DONE'
        else:
            try:
                trace('START_ATTEMPT')
                adapter.running=True
                try:reason=adapter.run()
                except ValueError as exc:
                    if str(exc) not in ('WALL_TIMEOUT','RETURN_FAILED','NAV_SUBMISSION_LIMIT'):raise
                    reason=str(exc)
                trace('END',reason=reason)
            finally:
                adapter.stopping=True
                adapter.deadline=time.monotonic()+30
                adapter.stop()
                trace('STOP_CONFIRMED')
            adapter.wait(adapter.idle,5)
        save('actions.json',adapter.goals)
        adapter.node.destroy_node()
        stack.check()
        trace('FINAL_RPC',warnings=lifecycle(E))
    except Exception as exc:
        trace('EXCEPTION',error=type(exc).__name__,message=str(exc)[:500])
        raise
    finally:
        if rclpy.ok():rclpy.shutdown()
        stack.close()
    save('result.json',dict(reason=reason,episode_id=r['episode_id']))
if __name__=='__main__':main()
