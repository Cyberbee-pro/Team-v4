import math
import numpy as np
from airmouse_navigation.planner import (
    Grid, clearance, reachable, astar, smooth, line_safe, frontier_goal,
    body_velocity, guard_velocity
)


def test_grid_round_trip_rotated():
    grid=Grid(np.zeros((20,20),dtype=np.int8),.05,(-2,3),.8)
    assert grid.cell(*grid.xy((8,11)))==(8,11)


def test_no_diagonal_corner_cut():
    safe=np.array([[True,False],[False,True]])
    assert astar(safe,(0,0),(1,1))==[]
    assert not line_safe(safe,(0,0),(1,1))


def test_obstacle_and_unknown_inflated():
    a=np.zeros((60,60),dtype=np.int8)
    a[30,30]=100
    a[10,10]=-1
    safe,_=clearance(Grid(a,.05,(0,0)))
    assert not safe[30,35] and not safe[10,15]
    assert safe[30,40]
    assert not safe[0,5]


def test_astar_route_and_shortcuts():
    safe=np.ones((20,20),dtype=bool)
    safe[1:19,10]=False
    path=astar(safe,(10,2),(10,17))
    assert path[0]==(10,2) and path[-1]==(10,17)
    sm=smooth(safe,path)
    assert all(line_safe(safe,a,b) for a,b in zip(sm,sm[1:]))
    assert not line_safe(safe,path[0],path[-1])


def test_disconnected_goal():
    safe=np.ones((25,25),dtype=bool); safe[:,12]=False
    assert not reachable(safe,(4,4))[4,20]
    assert not astar(safe,(4,4),(4,20))


def test_frontier_is_safe_not_unknown():
    a=np.full((100,100),-1,dtype=np.int8)
    a[10:70,10:70]=0
    grid=Grid(a,.05,(0,0))
    safe,_=clearance(grid)
    p=frontier_goal(grid,safe,(40,40))
    assert p is not None and safe[p] and a[p]==0
    assert astar(safe,(40,40),p)


def test_body_frame_rotation():
    vx,vy=body_velocity(0,1,math.pi/2)
    assert abs(vx-.22)<1e-8 and abs(vy)<1e-8


def scan_guard(obstacle=None, invalid=False):
    ranges=np.full(360,np.inf)
    if obstacle is not None: ranges[obstacle[0]]=obstacle[1]
    if invalid: ranges[0]=np.nan
    return guard_velocity(.22,0,ranges,-math.pi,2*math.pi/359,.12,12)


def test_lidar_stops_for_front_obstacle():
    assert scan_guard((180,.38))==(0.,0.,True)


def test_lidar_allows_clear_and_distant_rear():
    assert scan_guard()==(.22,0,False)
    assert scan_guard((0,.55))==(.22,0,False)


def test_lidar_fails_closed_for_invalid_data():
    assert scan_guard(invalid=True)==(0.,0.,True)
    assert guard_velocity(.22,0,[math.inf],0,.02,.12,12)==(0.,0.,True)


def test_dstar_repairs_and_moves_start():
    from airmouse_navigation.dstar_lite import DStarLite
    a=np.ones((30,30),dtype=bool)
    start,goal=(15,2),(15,27)
    d=DStarLite(a,start,goal)
    p=d.compute()
    assert p[0]==start and p[-1]==goal
    a[5:25,15]=False
    newstart=p[5]
    d.repair(a,newstart)
    q=d.compute()
    assert q[0]==newstart and q[-1]==goal
    assert all(a[cell] for cell in q)
    assert all(line_safe(a,u,v) for u,v in zip(q,q[1:]))
    baseline=astar(a,newstart,goal)
    def cost(path): return sum(math.hypot(v[0]-u[0],v[1]-u[1]) for u,v in zip(path,path[1:]))
    assert abs(cost(q)-cost(baseline))<1e-7
    a[:,15]=False
    d.repair(a,newstart)
    assert not d.compute()
    a[15,15]=True
    d.repair(a,newstart)
    assert d.compute()


def test_dstar_blocked_goal():
    from airmouse_navigation.dstar_lite import DStarLite
    a=np.ones((15,15),dtype=bool); start=(3,3); goal=(10,10)
    d=DStarLite(a,start,goal); assert d.compute()
    a[goal]=False; d.repair(a,start); assert not d.compute()
    a[goal]=True; d.repair(a,start); assert d.compute()
