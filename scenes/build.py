"""Construct separate rail-constrained moving obstacles from intact static SDFs."""
import json
from pathlib import Path
from xml.etree import ElementTree as ET
from PIL import Image
import numpy as np
import yaml

here = Path(__file__).resolve().parent
base = here.parent/'frozen'
routes = {
    'corridor': [('hall', (1, .3), (6, .3)), ('door', (-5.55, .6), (-5.55, 3.6))],
    'bookstore': [('aisle', (-4.25, 1.55), (-.5, 1.55)), ('cross', (1, -4), (1, 1))],
}

def obstacle(name, start, axis, length):
    shape = '<geometry><cylinder><radius>0.20</radius><length>1.60</length></cylinder></geometry>'
    return f'''    <model name="ch4_{name}">
      <pose>{start[0]} {start[1]} 0.82 0 0 0</pose>
      <static>false</static>
      <link name="body">
        <gravity>false</gravity>
        <inertial><mass>30</mass><inertia><ixx>6.7</ixx><iyy>6.7</iyy><izz>0.6</izz></inertia></inertial>
        <collision name="solid">{shape}</collision>
        <visual name="visible">{shape}
          <material><ambient>0.9 0.2 0.1 1</ambient><diffuse>0.9 0.2 0.1 1</diffuse></material>
        </visual>
      </link>
      <joint name="rail" type="prismatic">
        <parent>world</parent><child>body</child>
        <axis><xyz>{axis[0]} {axis[1]} 0</xyz>
          <limit><lower>0</lower><upper>{length}</upper><velocity>0.60</velocity></limit>
        </axis>
      </joint>
      <plugin filename="gz-sim-joint-controller-system" name="gz::sim::systems::JointController">
        <joint_name>rail</joint_name><topic>/ch4/{name}/speed</topic><initial_velocity>0</initial_velocity>
      </plugin>
    </model>
'''

def build(scene):
    path = base/'worlds'/scene/(scene+'.world')
    maps = base/'benchmark/maps'
    meta = yaml.safe_load((maps/(scene+'_world.yaml')).read_text())
    image = np.asarray(Image.open(maps/meta['image']))[::-1]
    y,x = np.where(image!=254)
    h = meta['resolution']
    xy = (np.stack((x,y),1)+.5)*h + meta['origin'][:2]
    starts = json.loads((base/'src/scripts/e2/config'/(scene+'_multistart_starts.json')).read_text())['starts']
    poses = np.array([[s['world_x_m'],s['world_y_m']] for s in starts.values()])
    bodies = []
    audit = {}
    for name,start,end in routes[scene]:
        direction = np.subtract(end,start)
        assert (direction>0).sum()==1 and min(direction)==0
        length = float(max(direction))
        distance = lambda points: float(np.linalg.norm(points-np.clip(points,start,end),axis=1).min())
        free = distance(xy)-.2-h/np.sqrt(2)
        spawn = distance(poses)-.2-np.hypot(.23,.20)
        assert min(free,spawn)>0
        bodies.append(obstacle(name,start,(direction/length).astype(int),length))
        audit[name]=dict(start=start,end=end,speed_mps=.60,period_s=2*length/.60,
                         map_margin_m=free,spawn_margin_m=spawn)
    (_,a,b),(_,c,d)=routes[scene]
    assert np.linalg.norm(np.maximum(0,np.maximum(np.subtract(a,d),np.subtract(c,b))))>.4
    before,after = path.read_text().split('  </world>')
    text=before+''.join(bodies)+'  </world>'+after
    world=ET.fromstring(text).find('world')
    for model in world.findall('model')[-2:]:
        link=model.find('link')
        assert ET.tostring(link.find('collision/geometry')).strip()==ET.tostring(link.find('visual/geometry')).strip()
    (here/(scene+'_dynamic.sdf')).write_text(text)
    return dict(world=world.get('name'),bodies=audit)

if __name__=='__main__':
    (here/'routes.json').write_text(json.dumps({s:build(s) for s in routes},indent=2)+'\n')
