"""Assess SITL truth and estimator separately. No drop of missing / failed flights."""
import csv,json,sys
from pathlib import Path
import numpy as np
from geometry import check

def score(folder):
    scene,mode=folder.name.split('_')
    r=dict(group=folder.parent.name,scene=scene,controller=mode,status='incomplete',passed=False)
    if not (folder/'trial.json').exists(): return r
    info=json.loads((folder/'trial.json').read_text())
    r['status']=info['events'][-1][1]
    if (folder/'commands.csv').stat().st_size<160: return r
    c=np.loadtxt(folder/'commands.csv',delimiter=',',skiprows=1,ndmin=2)
    truth=np.loadtxt(folder/'truth.csv',delimiter=',',skiprows=1,ndmin=2)
    ref=np.loadtxt('out/'+scene+'.txt')
    if len(c)<2 or len(truth)<2:return r
    assert np.isfinite(c).all() and np.isfinite(truth).all()
    t=c[:,0];k=c[:,1].astype(int)
    assert np.all(np.diff(t)>0) and np.allclose(c[:,8:11],ref[k,:3])
    truth=truth[np.argsort(truth[:,0])]
    shift=ref[0,:3].copy();shift[2]=0.
    inside=(truth[:,0]>=t[0])&(truth[:,0]<=t[-1])
    xyz=truth[inside,1:4]+shift
    gap,route,seq=check(scene,xyz)
    p=np.stack([np.interp(t,truth[:,0],x) for x in truth[:,1:4].T],axis=1)+shift
    e=100*np.linalg.norm(p-ref[k,:3],axis=1)
    est=100*np.linalg.norm(c[:,2:5]-p,axis=1)
    # Also check error at every Gazebo observation over the entire tracking segment.
    rt=(truth[inside,0]-t[0])+.02*k[0]
    target=np.stack([np.interp(rt,np.arange(len(ref))*.02,x) for x in ref[:,:3].T],axis=1)
    dense=100*np.linalg.norm(xyz-target,axis=1)
    full=k[0]<=3 and k[-1]>=len(ref)-4 and max(np.diff(t))<.16
    off=bool(np.all(c[:,16]==14) and np.all(c[:,17]==2))
    passed=bool(info['finished'] and route and full and off and max(dense)<75 and dense[-1]<25)
    r.update(passed=passed,complete=bool(full),offboard=off,gate_sequence=seq,route_ok=bool(route),
             rmse_cm=float(np.mean(dense**2)**.5),p95_cm=float(np.percentile(dense,95)),peak_cm=float(max(dense)),end_cm=float(dense[-1]),
             estimate_rmse_cm=float(np.mean(est**2)**.5),min_gap_m=gap,
             commands=len(c),duration_s=t[-1]-t[0],rate_hz=(len(c)-1)/(t[-1]-t[0]),max_interval_ms=max(np.diff(t))*1000,
             truth_samples=len(dense),solve_p95_us=np.percentile(c[:,15],95),
             max_throttle=max(c[:,14]),min_throttle=min(c[:,14]),truth_max_gap_ms=max(np.diff(rt))*1e3)
    np.savetxt(folder/'track.csv',np.c_[rt,xyz,target,dense],delimiter=',',comments='',fmt='%.7g',
               header='time_s,x,y,z,rx,ry,rz,error_cm')
    return r
for name in sys.argv[1:]:
    root=Path('runs')/name
    rows=[score(f) for f in sorted(root.glob('*_*')) if f.is_dir()]
    assert rows
    with (root/'results.csv').open('w') as file:
        w=csv.DictWriter(file,fieldnames=list(dict.fromkeys(k for r in rows for k in r)))
        w.writeheader();w.writerows(rows)
    for r in rows:print(*(r.get(k,'-') for k in ['scene','controller','status','passed','gate_sequence','p95_cm','end_cm','min_gap_m','rate_hz']))
