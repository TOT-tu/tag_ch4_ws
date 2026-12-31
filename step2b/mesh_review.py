from static_review import *
from scipy.spatial.transform import Rotation
import xml.etree.ElementTree as ET

def points():
    base=Path('frozen/worlds/bookstore')
    for model in ET.parse(base/'bookstore.world').findall('./world/model'):
        name=model.get('name')
        if 'ShopFloor' in name:continue
        pose=np.fromstring(model.findtext('pose'),sep=' ')
        folder=base/'models'/model.findtext('include/uri').split('/')[-1]
        mesh=ET.parse(folder/'model.sdf').find('.//collision/geometry/mesh')
        tree=ET.parse(base/'models'/mesh.findtext('uri')[8:])
        mat=np.fromstring(tree.findtext('.//{*}matrix'),sep=' ').reshape(4,4)
        xyz=np.fromstring(tree.find('.//{*}float_array').text,sep=' ').reshape(-1,3)
        xyz=(xyz@mat[:3,:3].T+mat[:3,3])*.01*np.fromstring(mesh.findtext('scale'),sep=' ')
        xyz=Rotation.from_euler('xyz',pose[3:]).apply(xyz)+pose[:3]
        for face in tree.findall('.//{*}triangles'):
            stride=1+max(int(i.get('offset')) for i in face.findall('{*}input'))
            tri=xyz[np.fromstring(face.findtext('{*}p'),sep=' ',dtype=int)[::stride].reshape(-1,3)]
            for poly in tri:
                for z,sign in [(.005,1),(.315,-1)]:
                    result=[]
                    for a,b in zip(poly,np.roll(poly,-1,axis=0)):
                        if sign*(a[2]-z)>=0:result.append(a)
                        if (a[2]-z)*(b[2]-z)<0:result.append(a+(b-a)*(z-a[2])/(b[2]-a[2]))
                    poly=np.array(result)
                for a,b in zip(poly,np.roll(poly,-1,axis=0)):
                    yield name,np.linspace(a[:2],b[:2],int(np.linalg.norm(a-b)/.005)+2)
if __name__=='__main__':
    names,clouds=zip(*points())
    labels=np.repeat(names,list(map(len,clouds)))
    xy=np.concatenate(clouds)
    tree=cKDTree(xy)
    for k in [421105,421106]:
        best=(1.,)
        for t,d in rows(root/str(k)/'episode/truth.jsonl'):
            X,Y,_,yaw=d['mogi_bot']
            ids=tree.query_ball_point([X,Y],.65)
            if not ids:continue
            rel=(xy[ids]-[X,Y])@rotation(yaw)
            for l,w,dx,dy in [(.2,.1,0,0),(.1,.025,0,.15),(.1,.025,0,-.15),(.015,.015,.225,0),(.05,.05,0,0)]:
                gaps=np.linalg.norm(np.maximum(abs(rel-[dx,dy])-[l,w],0),axis=1)
                i=gaps.argmin()
                if gaps[i]<best[0]:best=(gaps[i],t,X,Y,labels[ids[i]])
        print(k,best)
