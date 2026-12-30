from contracts import *
from xml.etree import ElementTree as ET
import math
for scene,config in read(ROOT/'scenes/routes.json').items():
    doc=ET.parse(ROOT/'scenes'/f'{scene}_dynamic.sdf')
    for key,route in config['bodies'].items():
        m=doc.find(f"./world/model[@name='ch4_{key}']")
        j=m.find('joint')
        axis=j.find('axis')
        length=math.dist(route['start'],route['end'])
        require(j.get('type')=='prismatic' and float(axis.findtext('limit/lower'))==0 and
            float(axis.findtext('limit/upper'))==length and
            all(abs(x*length+b-c)<1e-6 for x,b,c in zip(map(float,axis.findtext('xyz').split()),route['start'],route['end'])),'RAIL')
        require(m.find("link/collision[@name='solid']") is not None,'SOLID')
        m.find('link').append(ET.fromstring(f"""<sensor name="contact_{key}" type="contact">
          <always_on>true</always_on><update_rate>0</update_rate>
          <contact><collision>solid</collision></contact><topic>/ch4/{key}/contacts</topic></sensor>"""))
    doc.write(ROOT/'configs'/f'{scene}.sdf',encoding='utf-8',xml_declaration=True)
