#!/usr/bin/env python3
"""Visualize launch connectivity and isolate S1 without modifying the SDF."""
from pathlib import Path
import sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'src/airmouse_navigation'))
from airmouse_navigation.world_map import load_world
from airmouse_navigation.planner import clearance,reachable
world=root/'src/airmouse_sim/worlds/nidar_airmouse_arena.sdf'
fig,axs=plt.subplots(1,2,figsize=(12,7))
fig.subplots_adjust(top=.85,bottom=.16,wspace=.2)
for ax,omit,title in zip(axs,[(),('survivor_S1',)],['Original SDF','Diagnostic: ignore S1 collision only']):
    g,mask,spawn=load_world(world,omit=omit)
    safe,_=clearance(g,.33,mask)
    reach=reachable(safe,g.cell(*spawn[:2]))
    d=np.zeros_like(g.data); d[safe]=1; d[reach]=2; d[g.data==100]=3
    ext=[g.origin[0],g.origin[0]+g.resolution*g.data.shape[1],g.origin[1],g.origin[1]+g.resolution*g.data.shape[0]]
    ax.imshow(d,origin='lower',extent=ext,cmap=ListedColormap(['#eff2f5','#94a3b8','#16a34a','#26384b']),vmin=0,vmax=3)
    ax.set_title(f'{title}\n{100*reach.sum()/safe.sum():.2f}% of safe centres reachable',fontsize=11)
    ax.scatter(*spawn[:2],c='#2563eb',s=35,zorder=4)
    ax.set_xlabel('World X (m)'); ax.set_ylabel('World Y (m)')
    ax.annotate('S1 bottleneck',xy=(-5,-4),xytext=(-2,-4.8),arrowprops=dict(arrowstyle='->',color='#dc2626'),color='#dc2626',fontsize=10)
fig.suptitle('Launch connectivity: conservative 0.33 m planning radius',fontsize=15,fontweight='bold',y=.96)
from matplotlib.patches import Patch
fig.legend(handles=[Patch(color='#16a34a',label='Reachable safe centres'),Patch(color='#94a3b8',label='Disconnected safe centres'),Patch(color='#eff2f5',label='Inflated clearance'),Patch(color='#26384b',label='Obstacle')],loc='lower center',ncol=4,fontsize=9)
out=root/'results'
out.mkdir(parents=True,exist_ok=True)
fig.savefig(out/'reachability.png',dpi=150)
