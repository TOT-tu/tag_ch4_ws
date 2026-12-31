"""Strict supplemental audit for confirmed exploration exhaustion."""
import re
from contracts import read, require, limits, CONFIG
from session_end import ExplorerEvents, EXHAUSTED
from outcome import cleanup, verify_map_identity
from audit import rows, terminals
from shutdown import exits


def zero_check(e, log, obs):
    nav = e/'nav_diagnostic'
    shutdown = read(nav/'observer_shutdown.json')
    require(shutdown['flush_complete'] and shutdown['shutdown_observed'] and not shutdown['truncated']
            and obs['shutdown_observed'] and obs['invalid_message_count']==0
            and obs['record_counts'].get('odom_pose.jsonl',0)>0,'OBSERVER_CLOSE')
    require(read(e/'actions.json')=={} and not any(x['kind']=='SUBMIT' for x in log),'ACTIONS')
    for name in ['navigate_status.jsonl','navigate_feedback.jsonl']:
        p=nav/name
        require(not obs['record_counts'].get(name,0) and (not p.exists() or not p.read_bytes().strip()),'NAV_EVIDENCE')
    require(not (e/'commands.jsonl').read_bytes().strip(),'CONTROL_OUTPUT')
    decisions=list(e.glob('decision_[0-9]*.json'))
    decisions=[read(p) for p in decisions if not p.name.endswith('_traces.json')]
    require(decisions and all(not d['selected_sequence_source_indices'] and d['query_cleanup_confirmed']
                              and d['submission_uncertain_query_count']==0 for d in decisions),'DISPATCH_UNCERTAIN')
    groups=[v for v in log if v['kind']=='REAP']
    require(all(v['empty'] and v['code']==0 for v in groups) and
            {'observer','collector','explorer','benchmark'} <= {v['role'] for v in groups},'REAP')
    text=(e/'benchmark.log').read_text(errors='replace')
    require(not any(s in text for s in ['Begin navigating','[navigate_to_pose]','Caught exception in launch',
            'Cannot shutdown a ROS adapter']) and not (e/'early_gazebo_exit').exists(),'LAUNCH_OR_GOAL')
    # Restrict the exceptional path to clean shutdown or a proven group SIGINT.
    def one(kind):
        v,=[x for x in log if x['kind']==kind and x.get('role')=='benchmark']
        return v
    b=one('BRIDGE_SIGINT')
    after=one('AFTER')
    require(b['sent_ns']<after['monotonic_ns'] and after['action']=='SIGINT' and after['result']=='SENT'
            and one('BRIDGE_EXITED')['monotonic_ns']>b['sent_ns']
            and any(v['kind']=='STOP_CONFIRMED' and v['monotonic_ns']<b['sent_ns'] for v in log),'SIGNAL')
    warnings=[]
    for line in text.splitlines():
        if 'process has died' not in line:continue
        m=re.search(r'\[gazebo-\d+\]: process has died \[pid (\d+), exit code -2,',line)
        require(m,'CHILD_EXIT')
        pid=int(m[1])
        pgid=read(e/'benchmark.identity.json')['pgid']
        ticks=[{x['start_ticks'] for x in v['members'] if x['pid']==pid and x['pgid']==pgid and x['state']!='Z'} for v in (b,after)]
        require(pid!=pgid and len(ticks[0])==1 and ticks[0]==ticks[1],'RUNTIME_DEATH')
        warnings.append(dict(node='gazebo',pid=pid,code=-2))
    files=['actions.json','metrics/episode_boundary_events.jsonl','metrics/episode_interval_metrics.json',
           'metrics/collector_status.json','metrics/episode_timeseries.csv','nav_diagnostic/observer_shutdown.json',
           'nav_diagnostic/observer_status.json','nav_diagnostic/odom_pose.jsonl','metrics/full_map_artifacts/artifact_manifest.json']
    files += ['metrics/full_map_artifacts/'+f+s for f in ['first_after_start','terminal_failure_last_valid','cleanup_final']
              for s in ['.json','.int8.gz']]
    require(all((e/f).stat().st_size>0 and (e/f).stat().st_mtime_ns<b['wall_ns'] for f in files)
            and all(p.stat().st_mtime_ns<b['wall_ns'] for d in ['metrics','nav_diagnostic']
                    for p in (e/d).rglob('*') if p.is_file()),'LATE_FILE')
    return warnings


def failure(folder,r):
    from ch4_roi import coverage
    from scripts.e2.v635_calibrate import grade
    e=folder/'episode'
    ep=r['episode_id']
    log=cleanup(folder,r)
    result=read(e/'result.json')
    why=result['reason']
    require(why in (EXHAUSTED,'WALL_TIMEOUT') and result['episode_id']==ep,'RESULT')
    seq=[x for x in log if x['kind'] in ('START_ATTEMPT','END','STOP_CONFIRMED')]
    require([x['kind'] for x in seq]==['START_ATTEMPT','END','STOP_CONFIRMED'],'START_STOP')
    start,end,stop=[x['monotonic_ns'] for x in seq]
    require(start<end<=stop and seq[1]['reason']==why,'ORDER')
    with (e/'explorer.log').open(errors='replace') as stream:
        event=ExplorerEvents(stream,ep,start).poll()
    require(event and event['event_ns']<=end,'EXHAUSTION')
    if why==EXHAUSTED:
        require([v['evidence'] for v in log if v['kind']=='EXPLORER_TERMINAL']==[event],'TERMINAL')
    else:
        require(end-start>=limits(r)['wall_s']*10**9,'EARLY_TIMEOUT')
    seed=read(e/'gazebo_seed.json')
    args=' '.join(seed['cmd']).split()
    require(seed['episode_id']==ep and args.count('--seed')==1 and args[args.index('--seed')+1]==str(r['seed']),'SEED')
    env,=[v for v in log if v['kind']=='ENV']
    verify_map_identity(e,r,env,read(e/'metrics/full_map_artifacts/artifact_manifest.json'))
    gate=read(e/'prestart_start_gate_audit.json')
    params=read(e/'prestart_parameter_readback.json')
    require(gate['episode_id']==params['episode_id']==ep and params['status']=='PASS'
            and gate['readback_completed_monotonic_ns']<=gate['start_attempted_monotonic_ns']<=start,'GATE')
    obs=read(e/'nav_diagnostic/observer_status.json')
    require(obs['episode_id']==ep and obs['status']=='PASS' and obs['flush_complete'] and obs['output_complete']
            and not obs['truncated'] and not obs['costmap_truncated'] and not obs['dropped_count'],'OBSERVER')
    actions=read(e/'actions.json')
    if actions:
        warnings=exits(e,incomplete=True)
        require(terminals(e,ep,limits(r)['nav_limit'])==actions,'TERMINALS')
    else:
        warnings=zero_check(e,log,obs)
    boundaries=rows(e/'metrics/episode_boundary_events.jsonl')
    require([x['event'] for x in boundaries]==['EXPLORATION_STARTED'] and boundaries[0]['episode_id']==ep,'BOUNDARY')
    require(read(e/'oracle_cleanup_status.json')['status']=='ORACLE_IDLE_CONFIRMED','ORACLE')
    collector=read(e/'metrics/collector_status.json')
    require(collector['status']=='PASS','COLLECTOR')
    frame='terminal_failure_last_valid'
    v=coverage(e)['frames'][frame]
    return dict(request=r,state='RECORDED',starts=1,reason=why,terminal=event,actions=len(actions),warning=warnings,
                frame=frame,registration=grade(v['registration'],CONFIG['p95_m']),roi=v['percent'],returned=False,
                first_return=False,endpoint='FAIL',algorithm_outcome='FAIL',task_wall_s=(end-start)/1e9,
                exhaustion_wall_s=(event['event_ns']-start)/1e9,observed_distance_m=collector['distance_m'])


def archive_failure(folder,r,out):
    import layers
    import shutil
    import tempfile
    from contracts import ROOT
    e=folder/'episode'
    receipt=failure(folder,r)
    counts=layers.records(e)
    R,T,alignment=layers.start_transform(read(e/'world_start_pose.json'),
                                       read(e/'metrics/full_map_artifacts/numeric_tf_samples.json'))
    begin=rows(e/'metrics/episode_boundary_events.jsonl')[0]['sim_time_ns']
    end=read(e/'metrics/full_map_artifacts/terminal_failure_last_valid.json')['stamp_ns']
    require(end>begin,'BAD_INTERVAL')
    if r['dynamic']:
        # The legacy evaluator writes next to its input. Stage only its read set.
        with tempfile.TemporaryDirectory(dir=ROOT/'.tmp') as tmp:
            from pathlib import Path
            scratch=Path(tmp)/'episode'
            scratch.mkdir()
            for key in ['map','global','local','tf','truth','contacts']:
                shutil.copyfile(e/(key+'.jsonl'),scratch/(key+'.jsonl'))
            result=layers.measure_layers(scratch,r,R,T,begin,end)
            for series in scratch.parent.glob('*_series.json'):
                layers.save(out/series.name,read(series))
            layers.save(out/'layers.json',dict(result,interval=[begin,end],counts=counts))
    layers.save(out/'alignment.json',alignment)
    layers.save(out/'receipt.json',receipt)
