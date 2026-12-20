#!/usr/bin/env python3
"""Deterministic offline geometry and exploration test; not Gazebo/SITL."""
import argparse
import json
import math
from pathlib import Path
import sys
import numpy as np
from scipy import ndimage
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap, BoundaryNorm

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/airmouse_navigation'))
from airmouse_navigation.world_map import load_world
from airmouse_navigation.planner import Grid, clearance, reachable, astar, smooth, frontier_goal, line_safe
from arena_reporting import frontier_stop_reason

WORLD=ROOT/'src/airmouse_sim/worlds/nidar_airmouse_arena.sdf'
args=argparse.ArgumentParser()
args.add_argument('--interior',action='store_true',help='Independent test from an interior position; original SDF unchanged')
interior=args.parse_args().interior
truth,allowed,spawn=load_world(WORLD)
start=truth.cell(.525,.525) if interior else truth.cell(*spawn[:2])
safe,dist=clearance(truth,.33,allowed)
reach=reachable(safe,start)
assert reach[start], 'Spawn not safe'
yy,xx=np.indices(safe.shape)
far=(yy-start[0])**2+(xx-start[1])**2
far[~reach]=-1
goal=tuple(map(int,np.unravel_index(np.argmax(far),far.shape)))
path=astar(safe,start,goal,dist,truth.resolution)
assert path and path[-1]==goal
short=smooth(safe,path)
assert all(line_safe(safe,a,b) for a,b in zip(short,short[1:]))
route=np.array([truth.xy(p) for p in short])
length=float(np.linalg.norm(np.diff(route,axis=0),axis=1).sum())

# Synthetic LiDAR: line of sight into the real rasterized SDF geometry.
# 3 m effective range for conservative offline test; 360 rays like the model.
known=Grid(np.full(truth.data.shape,-1,dtype=np.int8),truth.resolution,truth.origin)
angles=np.arange(360)*2*np.pi/360
steps=np.arange(0,3.0+.0125,.025)
dx=np.cos(angles)[:,None]*steps
dy=np.sin(angles)[:,None]*steps

def scan(p):
    x,y=truth.xy(p)
    col=np.floor((x+dx-truth.origin[0])/truth.resolution).astype(int)
    row=np.floor((y+dy-truth.origin[1])/truth.resolution).astype(int)
    in_bounds=(row>=0)&(row<truth.data.shape[0])&(col>=0)&(col<truth.data.shape[1])
    rr=np.clip(row,0,truth.data.shape[0]-1); cc=np.clip(col,0,truth.data.shape[1]-1)
    hit=(~in_bounds)|(truth.data[rr,cc]==100)
    first=np.where(hit.any(axis=1),hit.argmax(axis=1),len(steps)-1)
    seen=(np.arange(len(steps))[None,:]<=first[:,None])&in_bounds
    known.data[rr[seen],cc[seen]]=truth.data[rr[seen],cc[seen]]

pos=start; trace=[pos]; goals=[]; banned=[]
scan(pos)
initial=known.data.copy()
stop_reason=None
for n in range(300):
    ks,kd=clearance(known,.33,allowed)
    target=frontier_goal(known,ks,pos,banned,allowed)
    if target is None:
        stop_reason=frontier_stop_reason(False,n+1)
        break
    p=astar(ks,pos,target,kd,truth.resolution)
    if not p:
        banned.append(known.xy(target)); continue
    assert all(safe[cell] for cell in p), 'Unsafe exploration route in ground truth'
    goals.append(target)
    for i,cell in enumerate(p[1:],1):
        trace.append(cell)
        if i%3==0 or i==len(p)-1:
            scan(cell)
    pos=target
    banned.append(known.xy(target))
    if len(banned)>80: banned.pop(0)
else:
    stop_reason=frontier_stop_reason(True,300)

observed=(known.data!=-1)&allowed
free=(truth.data==0)&allowed
known_reachable_fraction=float((observed&reach).sum()/reach.sum())
full_free_fraction=float((observed&free).sum()/free.sum())
tr=np.array([truth.xy(p) for p in trace])
explored_length=float(np.linalg.norm(np.diff(tr,axis=0),axis=1).sum())
stats=dict(world='nidar_airmouse_arena.sdf',
           grid_shape=list(truth.data.shape),resolution_m=truth.resolution,
           start_xy_m=list(truth.xy(start)),
           safe_centres_reachable_pct=round(float(reach.sum()/safe.sum())*100,2),
           clearance_radius_m=.33,known_route_m=round(length,2),
           known_route_valid=True,known_route_goal_xy_m=list(truth.xy(goal)),
           offline_frontier_goals=len(goals),offline_distance_m=round(explored_length,2),
           observed_reachable_safe_centres_pct=round(known_reachable_fraction*100,2),
           observed_all_free_cells_pct=round(full_free_fraction*100,2),
           offline_collision_checks='passed',stop_reason=stop_reason,
           note='Grid raycasting only; 360 rays, 3 m range; no physics, ROS, drift, latency or actuator dynamics.')
if not interior:
    # Diagnostic only: preserve the original SDF while isolating the bottleneck.
    without,mask,launch=load_world(WORLD,omit=('survivor_S1',))
    ss,_=clearance(without,.33,mask)
    stats['diagnostic_no_S1_reachable_safe_centres_pct']=round(float(reachable(ss,without.cell(*launch[:2])).sum()/ss.sum()*100),2)
print(json.dumps(stats,indent=2),flush=True)
out=ROOT/'results'; out.mkdir(exist_ok=True)
(out/('interior_test.json' if interior else 'arena_test.json')).write_text(json.dumps(stats,indent=2)+'\n')
extent=[truth.origin[0],truth.origin[0]+truth.data.shape[1]*truth.resolution,
        truth.origin[1],truth.origin[1]+truth.data.shape[0]*truth.resolution]
cmap=ListedColormap(['#a6b3c4','#f8fafc','#26384b'])
norm=BoundaryNorm([-2,-.5,50,101],3)
fig,axs=plt.subplots(1,2,figsize=(12,7.5))
fig.subplots_adjust(top=.86,bottom=.20,wspace=.25)
for ax,title,data in zip(axs,['Known-map A* test','Unknown-map frontier test'],[truth.data,known.data]):
    ax.imshow(data,origin='lower',extent=extent,cmap=cmap,norm=norm,interpolation='nearest')
    ax.set_title(title,fontweight='bold'); ax.set_xlabel('World X (m)'); ax.set_ylabel('World Y (m)')
    ax.scatter(*truth.xy(start),c='#10b981',s=55,zorder=4,label='Interior test start' if interior else 'Launch')
    ax.set_aspect('equal')
axs[0].plot(route[:,0],route[:,1],c='#2563eb',lw=1.7,label=f'A* route: {length:.1f} m')
axs[0].scatter(*truth.xy(goal),c='#e11d48',marker='*',s=90,label='Test goal')
axs[1].plot(tr[:,0],tr[:,1],c='#0891b2',lw=.85,label=f'Exploration: {explored_length:.1f} m')
if goals:
    gc=np.array([truth.xy(p) for p in goals]); axs[1].scatter(gc[:,0],gc[:,1],s=9,c='#f59e0b',label='Frontier viewpoints')
for ax in axs: ax.legend(loc='upper center',bbox_to_anchor=(.5,-.08),fontsize=8)
fig.suptitle('AirMouse: original NIDAR arena — '+('interior start' if interior else 'original launch'),fontsize=15,fontweight='bold',y=.96)
fig.savefig(out/('interior_navigation.png' if interior else 'arena_navigation.png'),dpi=150)
