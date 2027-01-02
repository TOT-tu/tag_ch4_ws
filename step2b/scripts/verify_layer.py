"""Passive ROS graph and parameter checks. No control or scan publication."""
import rclpy,subprocess,yaml
from rcl_interfaces.srv import GetParameters
from rclpy.parameter import parameter_value_to_python
from rclpy.qos import qos_check_compatible,QoSCompatibility
from runtime import E,save,trace,require
from readback import verify_values

def verify(r):
    filtered=r['strategy'] in ('cluster_kf','ours')
    global_filtered=(r["strategy"] == "ours" and r["status"] in ("3A_R3", "3B", "3C", "3D"))
    source='/scan_static' if filtered else '/scan'
    node=rclpy.create_node('ch4_graph_audit')
    def check(name,expected):
        client=node.create_client(GetParameters,name+'/get_parameters')
        require(client.wait_for_service(timeout_sec=10.),'RPC:'+name)
        verify_values(client,GetParameters.Request(names=list(expected)),
             lambda f:rclpy.spin_until_future_complete(node,f,timeout_sec=5.),
             parameter_value_to_python,expected,lambda row:trace('GRAPH_RPC',node=name,**row),
             lambda _,data:save(name.split('/')[-1]+'_params.json',data))
    try:
        check('/slam_toolbox',dict(scan_topic=source,use_sim_time=True))
        path='/opt/benchmark_ws/install/bme_ros2_navigation/share/bme_ros2_navigation/config/navigation.yaml'
        plugins=yaml.safe_load(open(path))['global_costmap']['global_costmap']['ros__parameters']['plugins']
        expected=dict(plugins=plugins)
        if global_filtered:
            expected["obstacle_layer.scan.topic"]=source
        if r['strategy']=='denoise':
            layer=yaml.safe_load(open(path))['global_costmap']['global_costmap']['ros__parameters']['denoise_layer']
            expected.update({'denoise_layer.'+k:v for k,v in layer.items()})
        check('/global_costmap/global_costmap',expected)
        if filtered:
            check('/tag_ch4_dynamic_filter',dict(use_sim_time=True,strategy=r['strategy'],input_topic='/scan',
                                                output_topic=source,target_frame='map',tf_timeout_sec=.05))
        graph={}
        for topic in ['/scan']+(['/scan_static'] if filtered else []):
            if r["status"]=="probe":
                with (E/(topic[1:]+'.info')).open('w') as out:
                    subprocess.run(['ros2','topic','info','-v',topic,'--no-daemon','--spin-time','3'],stdout=out,check=True,timeout=15)
            pubs=node.get_publishers_info_by_topic(topic)
            subs=node.get_subscriptions_info_by_topic(topic)
            graph[topic]=dict(pub=[x.node_name for x in pubs],sub=[x.node_name for x in subs])
            require(len(pubs)==1 and subs,'DISCOVERY:'+str(graph))
            for sub in subs:
                verdict,reason=qos_check_compatible(pubs[0].qos_profile,sub.qos_profile)
                require(verdict!=QoSCompatibility.ERROR,reason)
                if global_filtered:
                    require(verdict==QoSCompatibility.OK,"QOS:"+reason)
        save('graph.json',graph)
        raw=set(graph['/scan']['sub'])
        require({'local_costmap','collision_monitor'}<=raw,'LOCAL')
        require(('global_costmap' in raw)==(r['strategy'] in ('raw','denoise')),'GLOBAL_SCAN')
        require('slam_toolbox' in graph[source]['sub'],'SLAM')
        if filtered:
            require('tag_ch4_dynamic_filter' in raw and not {'slam_toolbox','global_costmap'}&raw,'SPLIT')
            require(graph[source]['pub']==['tag_ch4_dynamic_filter'] and not set(graph[source]['sub'])&
                    {"local_costmap","collision_monitor"},"OUTPUT")
            require(("global_costmap" in graph[source]["sub"])==global_filtered,"GLOBAL_FILTERED")
        if r["status"]=="probe":
            with (E/'gazebo_topics.txt').open('w') as f:subprocess.run(['gz','topic','-l'],stdout=f,timeout=10,check=True)
    finally:node.destroy_node()
