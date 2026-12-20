#!/usr/bin/env python3
"""Compare A* and D* Lite after a synthetic map update on the actual SDF grid."""
import sys, time, math, json
from pathlib import Path
import numpy as np
root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'src/airmouse_navigation'))
from airmouse_navigation.world_map import load_world
from airmouse_navigation.planner import astar,clearance,line_safe,reachable
from airmouse_navigation.dstar_lite import DStarLite
g,allowed,_=load_world(root/'src/airmouse_sim/worlds/nidar_airmouse_arena.sdf')
safe,_=clearance(g,.33,allowed)
# Interior start because the original launch-side safe component is disconnected.
start=g.cell(.525,.525); target=g.cell(4.5,3.0)
choices=np.argwhere(reachable(safe,start))
goal=tuple(map(int,choices[np.argmin(np.sum((choices-np.array(target))**2,axis=1))]))
assert safe[start] and safe[goal]
def route_cost(p):
    return round(sum(math.hypot(b[0]-a[0],b[1]-a[1])*g.resolution for a,b in zip(p,p[1:])),4) if p else None
def timed(fn):
    t=time.perf_counter(); p=fn(); return p,round(time.perf_counter()-t,4)
a,ta=timed(lambda:astar(safe,start,goal))
d=DStarLite(safe,start,goal)
b,tb=timed(d.compute)
assert a and b and abs(route_cost(a)-route_cost(b))<.001
initial_expanded=d.expanded
# Block one previously traversable region (synthetic changed costmap only).
newstart=b[min(8,len(b)//4)]
updated=safe.copy()
y,x=b[len(b)//2]
updated[max(0,y-3):y+4,max(0,x-3):x+4]=False
assert updated[newstart] and updated[goal]
a2,ta2=timed(lambda:astar(updated,newstart,goal))
def repair():
    d.repair(updated,newstart)
    return d.compute()
b2,tb2=timed(repair)
assert bool(a2)==bool(b2)
if a2:
    assert abs(route_cost(a2)-route_cost(b2))<.001
    assert all(line_safe(updated,u,v) for u,v in zip(b2,b2[1:]))
stats={'initial_route_m':route_cost(a),'updated_route_m':route_cost(a2),
       'a_star_initial_s':ta,'d_star_initial_s':tb,'a_star_replan_s':ta2,'d_star_repair_s':tb2,
       'd_star_initial_expanded':initial_expanded,'d_star_repair_expanded':d.expanded,
       'synthetic_update_xy_m':list(g.xy((y,x))),
       'same_geometric_cost':True,
       'note':'Single offline run on SDF raster, geometric edge costs for both. Timing depends on machine and map update; not a general performance claim.'}
out=root/'results'
out.mkdir(parents=True,exist_ok=True)
(out/'planner_comparison.json').write_text(json.dumps(stats,indent=2)+'\n')
print(json.dumps(stats,indent=2))
