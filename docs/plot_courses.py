"""Rebuild the README figure with Python, NumPy and Matplotlib."""
from pathlib import Path
import json
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

root = Path(__file__).resolve().parents[1]
ink = "#172e47"
plt.rcParams.update({"font.size": 11, "text.color": ink, "axes.labelcolor": ink,
                     "xtick.color": ink, "ytick.color": ink, "axes.edgecolor": "#b4c4ce"})
fig, (left, right) = plt.subplots(1, 2, figsize=(12, 5.1))
fig.subplots_adjust(left=.065, right=.977, top=.85, bottom=.22, wspace=.25)
for ax, name, i, title in [(left, "gates", 2, "High–low gates  /  side view"),
                           (right, "lsy", 1, "LSY circuit  /  top view")]:
    ax.set_title(title, loc="left", color=ink, weight="bold", pad=14)
    ax.set_axisbelow(True)
    ax.grid(color="#e6edf0", lw=.8)
    ax.set_xlabel("East (m)")
    ax.set_ylabel("Altitude (m)" if i==2 else "North (m)")
    ax.spines[['top','right']].set_visible(False)
    ref = np.loadtxt(root / f'out/{name}.txt')
    actual = np.loadtxt(root / f'runs/runB/{name}_INDI/track.csv',skiprows=1,delimiter=",")
    ax.plot(ref[:,0],ref[:,i],color="#ad521e",lw=2.2,label="Minimum-snap reference")
    ax.plot(actual[:,1],actual[:,i+1],color="#066881",lw=1.9,ls="--",label="Gazebo ground truth  /  INDI, runB")
    ax.scatter(*ref[0,[0,i]],c="#116a50",s=50,zorder=5,label="Start")
    ax.scatter(*ref[-1,[0,i]],c=ink,marker="s",s=46,zorder=5,label="Finish")
left.set(xlim=(-5.2,5.2),ylim=(0,7.4))
for x,z1,z2 in [(-2.25,3.4,6.3),(2.25,.375,3.475)]:
    left.vlines([x,x],[0,z2],[z1,6.9],colors="#788e9a",lw=5)
left.text(-1.91,6.45,"Gate 1")
left.text(2.58,3.65,"Gate 2")
right.set(xlim=(-9,9),ylim=(-6.6,7.2),aspect='equal')
gates=json.loads((root/'inputs/lsy.json').read_text())['gates']
for j,gate in enumerate(gates,1):
    x,y,_=5*np.array(gate['pos'])
    a=gate['rpy'][2]
    u=np.array([-np.sin(a),np.cos(a)])
    for sign in (-1,1):
        pts=np.array([np.array([x,y])+sign*d*u for d in (1,1.8)])
        right.plot(*pts.T,color="#788e9a",lw=4)
    right.annotate(str(j),(x,y),xytext=[(9,4),(8,6),(6,5),(5,6)][j-1],textcoords='offset points',weight='bold')
fig.legend(*left.get_legend_handles_labels(), loc="lower center",ncol=4,frameon=False,bbox_to_anchor=(.5,.015))
fig.savefig(root/'docs/courses.png',dpi=160)
