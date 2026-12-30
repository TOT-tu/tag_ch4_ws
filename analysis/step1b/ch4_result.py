from outcome import *
def evaluate(folder,r):
    from audit import audit,rows,terminals
    from shutdown import exits
    from ch4_roi import coverage
    from scripts.e2.v635_calibrate import grade
    e = folder/'episode'
    log = cleanup(folder,r)
    ep = r['episode_id']
    historical=original_limit(e,r,log)
    if historical:
        why=LIMIT
        start,stop=[x for x in log if x['kind'] in ('START_ATTEMPT','STOP_CONFIRMED')]
        require(start['kind']=='START_ATTEMPT' and start['monotonic_ns']<stop['monotonic_ns'],'START_STOP')
    else:
        result = read(e/'result.json')
        ep = r['episode_id']
        why = result['reason']
        require(result['episode_id']==ep and why in ('EMPTY_VALID','ALL_BLACKLISTED','WALL_TIMEOUT','RETURN_FAILED',LIMIT),'RESULT')
        start,end,stop = [x for x in log if x['kind'] in ('START_ATTEMPT','END','STOP_CONFIRMED')]
        require([start['kind'],end['kind'],stop['kind']]==['START_ATTEMPT','END','STOP_CONFIRMED'] and
                end['reason']==why and start['monotonic_ns']<=end['monotonic_ns']<=stop['monotonic_ns'],'START_STOP')
    seed = read(e/'gazebo_seed.json')
    cmd = ' '.join(seed['cmd']).split()
    require(seed['episode_id']==ep and cmd.count('--seed')==1 and cmd[cmd.index('--seed')+1]==str(r['seed']),'SEED')
    gate = read(e/'prestart_start_gate_audit.json')
    params = read(e/'prestart_parameter_readback.json')
    obs = read(e/'nav_diagnostic/observer_status.json')
    require(obs['episode_id']==ep and obs['output_complete'] and not obs['truncated']
            and not obs['costmap_truncated'] and not obs['dropped_count'],'OBSERVER')
    identity = read(e/"metrics/full_map_artifacts/artifact_manifest.json")
    env, = [x for x in log if x["kind"]=="ENV"]
    verify_map_identity(e,r,env,identity)
    require(gate['episode_id']==params['episode_id']==ep and params['status']=='PASS' and
            gate['readback_completed_monotonic_ns']<=gate['start_attempted_monotonic_ns']<=start['monotonic_ns'],'GATE')
    incomplete = why in ('WALL_TIMEOUT','RETURN_FAILED',LIMIT)
    warnings = exits(e,incomplete=incomplete,observer_only=historical)
    if r['method']=='ME':
        from external import me_evidence
        _,_,ends=me_evidence((e/'me.log').read_text())
        if len(ends)>1:
            warnings.append(dict(node='me',reason='DUPLICATE_ME_END',count=len(ends),end=ends[0]))
    extra={}
    if not incomplete:
        data = audit(e,r,warnings)
    else:
        require(obs['status']=='PASS' and obs['flush_complete'] and not obs['truncated'] and
                not obs['costmap_truncated'] and obs['dropped_count']==0,'OBSERVER')
        actions = terminals(e,ep,None if why==LIMIT else limits(r)['nav_limit'])
        if why==LIMIT:
            extra=budget_details(e,r,log,actions)
        if not historical:
            require(actions==read(e/'actions.json'),'TERMINALS')
        events = rows(e/'metrics/episode_boundary_events.jsonl')
        require([x['event'] for x in events] in (['EXPLORATION_STARTED'],
                ['EXPLORATION_STARTED','FRONTIER_EXHAUSTED'],['EXPLORATION_STARTED','ALL_BLACKLISTED'])
                and all(x['episode_id']==ep for x in events),'BOUNDARY')
        require(read(e/'metrics/collector_status.json')['status']=='PASS','COLLECTOR')
        if 'online' in METHODS[r['method']]:
            require(read(e/'oracle_cleanup_status.json')['status']=='ORACLE_IDLE_CONFIRMED','ORACLE')
        if why=='WALL_TIMEOUT':
            require(end['monotonic_ns']-gate['gate_completed_monotonic_ns']>=limits(r)['wall_s']*10**9,'EARLY_TIMEOUT')
        elif why=='RETURN_FAILED':
            results=[x for x in log if x['kind']=='RESULT']
            last=results[-3:]
            require(len(events)==2 and METHODS[r['method']]['adapter'] in ('me','wfd')
                    and len({x['uid'] for x in last})==3
                    and all(x['status'] in (5,6) and actions.get(x['uid'])==x['status']
                            for x in last),'RETURN_FAILED')
        data = dict(request=r,reason=why,actions=len(actions),starts=1)
    roi = coverage(e)
    frame = 'exploration_end' if 'exploration_end' in roi['frames'] else 'terminal_failure_last_valid'
    require(incomplete or frame=='exploration_end','END_MAP')
    v = roi['frames'][frame]
    original = v['registration']
    primary = grade(original,CONFIG['p95_m'])
    black = any(x['event']=='ALL_BLACKLISTED' for x in rows(e/'metrics/episode_boundary_events.jsonl'))
    attempts = None
    if METHODS[r['method']]['adapter']=='native':
        attempts = (e/'explorer.log').read_text().count('Return-to-start goal accepted')
    elif why!='WALL_TIMEOUT':
        attempts = sum(x['kind']=='SUBMIT' for x in log)-sum(
            x['kind']=='WFD_SELECTION' and x['state']=='DISPATCH' for x in log)
    if not incomplete:
        require(attempts and attempts>0,'RETURN_ATTEMPTS')
    return dict(data,**extra,state='RECORDED',warning=warnings,frame=frame,registration=primary,
                return_attempts=attempts,returned=not incomplete,
                first_return=not incomplete and attempts==1,
                task_wall_s=None if historical else (end['monotonic_ns']-start['monotonic_ns'])/1e9,
                wfd_selection_s=sum(x['elapsed_ns'] for x in log if x['kind']=='WFD_SELECTION')/1e9
                    if r['method']=='WFD' else None,
                sensitivity=original['status'],roi=v['percent'],blacklisted=black,
                algorithm_outcome='FAIL' if incomplete or black else 'COMPLETED',
                endpoint=endpoint(primary['status'],v['percent'],not incomplete))
