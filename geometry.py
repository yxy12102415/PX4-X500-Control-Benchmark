"""Offline centre-to-surface clearance, fixed order, 5x scaled maps."""
import json
import xml.etree.ElementTree as ET
import numpy as np
from pathlib import Path

def local(xyz,origin,yaw):
    c,s=np.cos(yaw),np.sin(yaw)
    return (xyz-np.array(origin))@np.array([[c,-s,0],[s,c,0],[0,0,1]])
def check(name,xyz):
    p=xyz/5
    gap=p[:,2].min()
    for item in ET.parse(f'inputs/{name}.sdf').findall('world/model'):
        if item.get('name')=='ground_plane': continue
        pose=np.fromstring(item.findtext('pose'),sep=' ')
        x=local(p,pose[:3],pose[5])
        sh=item.find('link/collision/geometry')
        if sh.find('box') is not None:
            b=np.fromstring(sh.findtext('box/size'),sep=' ')/2
            dist=np.linalg.norm(np.maximum(0,abs(x)-b),axis=1)
        else:
            radius=float(sh.findtext('cylinder/radius'))
            height=float(sh.findtext('cylinder/length'))
            dist=np.hypot(np.maximum(0,np.linalg.norm(x[:,:2],axis=1)-radius),np.maximum(0,abs(x[:,2])-height/2))
        gap=min(gap,dist.min())
    if name=='lsy':
        track=json.loads(Path('inputs/lsy.json').read_text())
        gates=[(g['pos'],g['rpy'][2],.2,.2) for g in track['gates']]
        goal=track['gate_order']
    else:
        gates=[((-.45,.32,.97),0,.365,.29),((.45,-.32,.385),0,.365,.31)]
        goal=[1,2]
    crosses=[]
    for n,(origin,yaw,w,h) in enumerate(gates,1):
        x=local(p,origin,yaw)
        for i in np.flatnonzero((x[:-1,0]<0)&(x[1:,0]>=0)):
            u=x[i]-x[i,0]*(x[i+1]-x[i])/(x[i+1,0]-x[i,0])
            if abs(u[1])<w and abs(u[2])<h: crosses.append((i,n))
    ids=[n for i,n in sorted(crosses)]
    return float(gap*5),bool(gap*5>=.5 and ids==goal),'-'.join(map(str,ids))
