import xml.etree.ElementTree as ET
import numpy as np
from pathlib import Path
def fmt(a):return ' '.join(map(str,a))
for name in ['gates','lsy']:
    world=ET.parse('px4/Tools/simulation/gz/worlds/default.sdf')
    root=world.find('world')
    root.set('name',name)
    start=np.loadtxt('out/'+name+'.txt')[0,:3]
    for ob in ET.parse('inputs/'+name+'.sdf').findall('world/model'):
        if ob.get('name')=='ground_plane': continue
        pose=np.fromstring(ob.findtext('pose'),sep=' ')
        pose[:3]*=5
        pose[:2]-=start[:2]
        ob.find('pose').text=fmt(pose)
        for shape in ob.findall('.//geometry'):
            for tag in ['box/size','cylinder/radius','cylinder/length']:
                elem=shape.find(tag)
                if elem is not None:elem.text=fmt(5*np.fromstring(elem.text,sep=' '))
        root.append(ob)
    world.write(f'out/{name}.sdf',encoding='utf-8',xml_declaration=True)
    print(name,len(root.findall('model'))-1,'obstacles')
