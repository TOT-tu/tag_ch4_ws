"""Passive Gazebo and ROS records. Ground truth never enters the navigation graph."""
import threading,os
import base64,json,math,signal,time,zlib
from pathlib import Path
from gz.transport13 import Node
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.contacts_pb2 import Contacts
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import qos_profile_sensor_data,QoSProfile,DurabilityPolicy
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan

E=Path('/episode')
def pose(p):
    q=p.orientation
    return [p.position.x,p.position.y,p.position.z,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))]
def stamp(m):
    x=m.header.stamp
    return x.sec*1000000000 + (x.nanosec if hasattr(x, "nanosec") else x.nsec)
def main():
    cfg=json.loads(Path('/ch4/scenes/routes.json').read_text())[json.loads((E/'request.json').read_text())['scene']]
    dynamic=json.loads((E/'request.json').read_text())['dynamic']
    if not dynamic: cfg['bodies']={}
    names={'ch4_'+n for n in cfg['bodies']}|{'mogi_bot'}
    files={k:(E/(k+'.jsonl')).open('x',buffering=1) for k in ['truth','contacts','scan','map','global','local']}
    counts=dict.fromkeys(files,0)
    def log(k,msg):
        print(json.dumps(msg,separators=(',',':'),allow_nan=False),file=files[k])
        counts[k]+=1
    last_stamp=0
    def truth(msg):
        nonlocal last_stamp
        last_stamp=stamp(msg)
        pts={p.name:pose(p) for p in msg.pose if p.name in names}
        if pts.keys()==names:log('truth',[stamp(msg),pts])
    def contacts(msg):
        for c in msg.contact:
            log('contacts',[stamp(msg),c.collision1.name,c.collision2.name])
    def scan(msg):
        log('scan',[stamp(msg),msg.angle_min,msg.angle_increment,base64.b64encode(msg.ranges.tobytes()).decode()])
    def grid(k):
        def cb(msg):
            i=msg.info
            log(k,[stamp(msg),msg.header.frame_id,i.width,i.height,i.resolution,pose(i.origin),
                   base64.b64encode(zlib.compress(msg.data.tobytes(),1)).decode()])
        return cb
    gate=threading.Lock()
    stopping=threading.Event()
    errors=[]
    def guarded(callback):
        def handle(msg):
            with gate:
                if stopping.is_set():
                    return
                try:
                    callback(msg)
                except Exception as exc:
                    errors.append(exc)
        return handle
    gz=Node()
    topics=[(Pose_V,'/world/'+cfg['world']+'/pose/info',truth)]
    contact_topics=[f"/world/{cfg['world']}/model/ch4_{n}/link/body/sensor/contact_{n}/contact" for n in cfg['bodies']]
    topics.extend((Contacts,t,contacts) for t in contact_topics)
    health=(E/("contact_health.jsonl" if dynamic else "world_health.jsonl")).open('x',buffering=1)
    matched=False
    for typ,topic,callback in topics:
        if not gz.subscribe(typ,topic,guarded(callback)):
            raise RuntimeError(topic)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node=rclpy.create_node('ch4_evidence')
    node.create_subscription(LaserScan,'/scan',scan,qos_profile_sensor_data)
    for k,t in [('map','/map'),('global','/global_costmap/costmap'),('local','/local_costmap/costmap')]:
        node.create_subscription(OccupancyGrid,t,grid(k),QoSProfile(depth=3,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    if json.loads((E/'request.json').read_text())['strategy'] in ('cluster_kf','ours'):
        def filtered(msg):
            log('filtered', [stamp(msg),base64.b64encode(msg.ranges.tobytes()).decode()])
        files['filtered']=(E/'filtered.jsonl').open('x',buffering=1)
        counts['filtered']=0
        node.create_subscription(LaserScan,'/scan_static',filtered,qos_profile_sensor_data)
    running=True
    def stop(*_):
        nonlocal running
        running=False
    for sig in [signal.SIGINT,signal.SIGTERM]:signal.signal(sig,stop)
    tick=time.monotonic()
    try:
        while running and not errors:
            rclpy.spin_once(node,timeout_sec=.1)
            if time.monotonic()>tick:
                links={}
                for t in contact_topics:
                    pubs,subs=gz.topic_info(t)
                    links[t]=[sum(p.msg_type_name=='gz.msgs.Contacts' for p in group) for group in (pubs,subs)]
                live=all(min(v)>0 for v in links.values())
                print(json.dumps(dict(ns=last_stamp,links=links,live=live,contacts=counts['contacts'] ) if dynamic else dict(ns=last_stamp,method="世界真值几何间隙复核",samples=counts["truth"])),file=health)
                if dynamic and matched and not live:
                    errors.append(RuntimeError('CONTACT_LINK_LOST'))
                matched=live if dynamic else counts["truth"]>0
                print(counts,flush=True)
                if matched and not (E/'layers_ready.json').exists() and all(counts[k] for k in files if k!='contacts'):
                    (E/'layers_ready.json').write_text(json.dumps(counts))
                tick=time.monotonic()+1
    finally:
        stopping.set()
        failed=[topic for _,topic,_ in topics if not gz.unsubscribe(topic)]
        with gate:
            for f in [health,*files.values()]:
                f.flush()
                os.fsync(f.fileno())
                f.close()
        node.destroy_node()
        rclpy.shutdown()
        if failed or gz.subscribed_topics():
            raise RuntimeError(('UNSUBSCRIBE',failed))
        del gz
        if errors:
            raise errors[0]
        print('CLOSED',json.dumps(counts),flush=True)
    # gz.transport13 can abort in static destructors even after CLOSED.
    # Only the successful, fully synced path may bypass interpreter teardown.
    os._exit(0)
if __name__=='__main__':main()
