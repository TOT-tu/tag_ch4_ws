"""Sim-time pedestrian motion on Gazebo rails; no ROS control inputs."""
import json
import math
import os
from pathlib import Path
import signal
import sys
import threading
import time


class Rail:
    def __init__(self, spec, intermittent=True):
        self.axis = next(i for i in range(2) if spec['end'][i] != spec['start'][i])
        self.lo = spec['start'][self.axis]
        self.hi = spec['end'][self.axis]
        self.speed = spec['speed_mps']
        self.direction = 1
        self.intermittent = intermittent
        self.blocked = None
        self.pause_until = None
        self.passed = False
        self.ramp = None

    def step(self, t, body, robot, emit):
        x = body[self.axis]
        distance = math.dist(robot, body)
        def event(reason):
            emit(reason, t, distance, x, self.direction)
        if not self.lo-.001 <= x <= self.hi+.001:
            raise ValueError('RAIL_LIMIT')
        if (self.direction > 0 and x >= self.hi-.006 or
                self.direction < 0 and x <= self.lo+.006):
            self.direction *= -1
            self.passed = False
            event('ENDPOINT')
        ahead = (robot[self.axis]-x)*self.direction > 0
        if ahead and distance < .85:
            if self.blocked is None:
                self.blocked = t
                event('YIELD')
            if t-self.blocked < 2.5:
                return 0.
            self.direction *= -1
            self.blocked = None
            self.pause_until = None
            self.passed = (x-(self.hi+self.lo)/2)*self.direction >= 0
            self.ramp = t
            event('REVERSE_BLOCKED')
            return 0.
        if self.blocked is not None:
            self.blocked = None
            event('CLEAR')
        if self.intermittent and not self.passed and (x-(self.hi+self.lo)/2)*self.direction >= 0:
            self.pause_until = t+4.
            self.passed = True
            event('DWELL')
        if self.pause_until is not None:
            if t < self.pause_until:
                return 0.
            self.pause_until = None
            event('RESUME')
        scale = 1 if self.ramp is None else min(1.,(t-self.ramp)/.5)
        return self.speed*self.direction*scale


def main(scene):
    from gz.transport13 import Node
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.msgs10.double_pb2 import Double
    spec=json.loads(Path(__file__).with_name('routes.json').read_text())[scene]
    mode=os.getenv('CH4_MOTION','continuous')
    if mode not in ('continuous','intermittent'):
        raise ValueError(mode)
    rails={k:Rail(v,mode=='intermittent') for k,v in spec['bodies'].items()}
    gz=Node()
    pubs={k:gz.advertise('/ch4/'+k+'/speed',Double) for k in rails}
    topic='/world/'+spec['world']+'/pose/info'
    lock=threading.Lock()
    done=threading.Event()
    errors=[]
    last=None
    heartbeat=time.monotonic()
    def tick(msg):
        nonlocal last,heartbeat
        with lock:
            if done.is_set():
                return
            try:
                if not all(p.has_connections() for p in pubs.values()):
                    if last is not None:
                        raise ValueError('JOINT_LOST')
                    return
                now=msg.header.stamp.sec*10**9+msg.header.stamp.nsec
                pts={p.name:(p.position.x,p.position.y) for p in msg.pose}
                if last is None:
                    if not all(x in pts for x in ['mogi_bot']+['ch4_'+k for k in rails]):
                        return
                    print('SCENE_CLOCK_START_NS',now,flush=True)
                elif not 0 <= now-last < 250000000:
                    raise ValueError('CLOCK_GAP')
                last=now
                heartbeat=time.monotonic()
                for k,rail in rails.items():
                    def emit(reason,t,d,x,direction):
                        print(json.dumps(dict(body=k,event=reason,sim_s=t,distance=d,axis_m=x,direction=direction)),flush=True)
                    v=rail.step(now/1e9,pts['ch4_'+k],pts['mogi_bot'],emit)
                    pubs[k].publish(Double(data=v))
            except Exception as exc:
                errors.append(exc)
                done.set()
    for sig in (signal.SIGINT,signal.SIGTERM):
        signal.signal(sig,lambda *_:done.set())
    if not gz.subscribe(Pose_V,topic,tick):
        raise RuntimeError('POSE_SUBSCRIBE')
    while not done.wait(.2):
        if time.monotonic()-heartbeat > (15 if last is None else 1):
            errors.append(RuntimeError('POSE_TIMEOUT'))
            done.set()
    if not gz.unsubscribe(topic):
        raise RuntimeError('UNSUBSCRIBE')
    with lock:
        for p in pubs.values():
            p.publish(Double(data=0.))
    if errors:
        raise errors[0]
    os._exit(0)


if __name__=='__main__':
    main(sys.argv[1])
