"""Read only; use existing persistent parameter check before permitting Start."""
import rclpy
from rcl_interfaces.srv import GetParameters
from rclpy.parameter import parameter_value_to_python
from readback import verify_values
from runtime import E, save, trace, require
import yaml

def verify():
    config=yaml.safe_load((E.parent/'ch4/configs/M3_denoise.yaml').read_text())
    params=config['global_costmap']['global_costmap']['ros__parameters']
    expected={'plugins':params['plugins']}
    expected.update({'denoise_layer.'+k:v for k,v in params['denoise_layer'].items()})
    node=rclpy.create_node('ch4_layer_readback')
    try:
        client=node.create_client(GetParameters,'/global_costmap/global_costmap/get_parameters')
        require(client.wait_for_service(timeout_sec=10.),'GLOBAL_COSTMAP_RPC')
        verify_values(client,GetParameters.Request(names=list(expected)),
                      lambda f:rclpy.spin_until_future_complete(node,f,timeout_sec=5.),
                      parameter_value_to_python,expected,lambda row:trace('LAYER_RPC',**row),
                      lambda _,data:save('denoise_readback.json',data))
    finally:
        node.destroy_node()
