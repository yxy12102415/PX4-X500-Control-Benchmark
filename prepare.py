"""Rescale the two existing minimum-snap paths and fit a frozen GP mean table."""
import math, csv, json
from pathlib import Path
import numpy as np
from scipy.linalg import solve
from geometry import check

d=Path('out')
d.mkdir(exist_ok=True)
dt=.02
summary={}
for name in ['lsy','gates']:
    mat=np.loadtxt('inputs/'+name+'_Snap_segments.csv',delimiter=',',skiprows=1)
    T=mat[:,0]
    C=mat[:,1:].reshape(-1,8,3)
    # Spatial scale 5, time scale 1.10. Stop for one second at the goal.
    edges=np.r_[0,T.cumsum()]*1.1
    t=np.arange(0,edges[-1]+1,dt)
    s=np.searchsorted(edges[1:],t).clip(max=len(T)-1)
    localT=T[s]*1.1
    a=((t-edges[s])/localT).clip(0,1)
    def at(k):
        power=np.stack([np.zeros_like(a) if j<k else math.perm(j,k)*a**(j-k) for j in range(8)],axis=1)
        return 5*np.einsum("ij,ijk->ik",power,C[s])/localT[:,None]**k
    p,v,acc=[at(k) for k in range(3)]
    assert np.max(abs(v[-1]))<1e-7
    gap,ok,sequence=check(name,p)
    assert ok
    summary[name]=dict(ticks=len(t),seconds=float(t[-1]),peak_speed=float(np.linalg.norm(v,axis=1).max()),
                       peak_acceleration=float(np.linalg.norm(acc,axis=1).max()),min_gap_m=gap,gates=sequence)
    np.savetxt(d/(name+'.txt'),np.c_[p,v,acc],fmt='%.13g')

# Offline system ID on separate synthetic velocity sweeps. No track or test seed labels.
# The synthetic air model is known only to the measurement generator and plant.
K=np.array([.074,.064,.043])
L=np.array([.12,.14,.17])
prior=np.array([.17,.17,.19])
def observed(v,rng):
    return (prior-L)*v-K*abs(v)*v+rng.normal(0,.04,v.shape)
rng=np.random.default_rng(95713)
x=rng.uniform(-4.5,4.5,size=(160,3))
y=observed(x,rng)
np.savetxt(d/'id.csv',np.c_[x,y],delimiter=',',header='vx,vy,vz,resx,resy,resz',comments='')
grid=np.linspace(-6.,6.,1201)
pred=[]
scores=[]
for j in range(3):
    def kernel(a,b):
        return .7**2*np.exp(-.5*((a[:,None]-b[None,:])/1.6)**2)
    u=x[:,j]
    alpha=solve(kernel(u,u)+np.eye(len(u))*.04**2,y[:,j],assume_a='pos')
    def gp(z):
        # Odd projection for the symmetric drag residual.
        return (kernel(z,u)-kernel(-z,u))@alpha/2
    pred.append(gp(grid))
    z=rng.uniform(-4.5,4.5,1024)
    target=observed(np.tile(z[:,None],(1,3)),rng)[:,j]
    scores.append(dict(prior_rmse=float(np.mean(target**2)**.5),
                       corrected_rmse=float(np.mean((target-gp(z))**2)**.5)))
np.savetxt(d/'gp.txt',np.stack(pred,axis=1),fmt='%.14g')
summary['gp_validation_mps2']=scores
(d/'setup.json').write_text(json.dumps(summary,indent=2))
print(summary)
