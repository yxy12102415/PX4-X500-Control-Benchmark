from pathlib import Path
from itertools import product
import csv,json,sys,os
folder=Path(os.environ.get("REPORT_DIR","."))
import numpy as np
import xml.etree.ElementTree as ET

def write(file,rows):
    with open(file,'w',newline='') as f:
        out=csv.DictWriter(f,fieldnames=rows[0])
        out.writeheader();out.writerows(rows)

def obstacles(scene):
    out=[]
    for ob in ET.parse('inputs/'+scene+'.sdf').findall('world/model'):
        if ob.get('name')=='ground_plane':continue
        x,y,z,_,_,yaw=map(float,ob.findtext('pose').split())
        sh=ob.find('link/collision/geometry')
        if sh.find('box') is not None:dim=list(map(float,sh.findtext('box/size').split()))
        else:dim=[2*float(sh.findtext('cylinder/radius')),0,float(sh.findtext('cylinder/length'))]
        out.append([x,y,z,yaw]+dim)
    return out

scenes=['gates','lsy']
modes=['PID','NMPC','INDI','GP-NMPC']
data=dict(runs={},ref={},obs={s:obstacles(s) for s in scenes})
rows=[]
def mm(x):return np.rint(x*200).astype(int).tolist() # viewer geometry is in original 1:5 coordinates
for group in sys.argv[1:]:
    root=Path('runs',group)
    audit={(r['scene'],r['controller']):r for r in csv.DictReader(open(root/'audit.csv'))}
    for r in csv.DictReader(open(root/'results.csv')):
        flightlog=(root/(r['scene']+'_'+r['controller'])/'flight.log').read_text()
        r['clock']='sim' if 'clock=1' in flightlog else 'agent'
        scene=r['scene'];ctrl=r['controller']
        r.update(audit[scene,ctrl])
        rows.append(r)
        idx=sum(x['scene']==scene and x['controller']==ctrl for x in rows)
        track=np.loadtxt(root/(scene+'_'+ctrl)/'track.csv',delimiter=',',skiprows=1)
        ref=np.loadtxt('out/'+scene+'.txt')[::5,:3]
        data['ref'][scene]=mm(ref)
        t=np.arange(len(ref))*.1
        actual=np.stack([np.interp(t,track[:,0],col) for col in track[:,1:4].T],axis=1)
        data['runs'][f'{scene}_{idx}_{ctrl}']=dict(x=mm(actual),clock=r['clock'],
            e=np.interp(t,track[:,0],track[:,7]).round(2).tolist(),
            scores=[float(r['p95_cm']),100*float(r['min_gap_m']),float(r['end_cm'])],
            why='' if r['passed']=='True' and r['verified']=='True' else '复核')
data['count']=len(rows)//8
assert all(f'{s}_{i}_{m}' in data['runs'] for s,i,m in product(scenes,range(1,data['count']+1),modes))
assert len(rows)==data['count']*8
write(folder/'results.csv',rows)
groups=[]
for clock,s,method in product(['sim','agent','both'],['all',*scenes],modes):
    sub=[r for r in rows if (clock=='both' or clock==r['clock']) and (s=='all' or s==r['scene']) and method==r['controller']]
    if not sub:continue
    vals=lambda k:[float(r[k]) for r in sub]
    groups.append(dict(clock=clock,scene=s,controller=method,n=len(sub),
        passed=sum(r['passed']=='True' and r['verified']=='True' for r in sub),
        **{'mean_'+k:round(np.mean(vals(k)),4) for k in ['p95_cm','rmse_cm','estimate_rmse_cm','end_cm','rate_hz','solve_p95_us']},
        min_gap_m=round(min(vals('min_gap_m')),4),worst_interval_ms=round(max(vals('max_interval_ms')),3),
        sync_resets=int(sum(vals('sync_resets'))),dropouts=int(sum(vals('dropouts')))))
write(folder/'summary.csv',groups)
data['stats']=groups
html=Path('viewer.html.in').read_text().replace('__PAYLOAD__',json.dumps(data,separators=(',',':')))
(folder/'index.html').write_text(html)
print((folder/'summary.csv').read_text())
