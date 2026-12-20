"""ROS-independent grid navigation. Grid rows increase with world Y."""
from dataclasses import dataclass
import heapq
import math
import numpy as np
from scipy import ndimage

FREE, OCCUPIED, UNKNOWN = 0, 100, -1
CROSS = ndimage.generate_binary_structure(2, 1)


@dataclass
class Grid:
    data: np.ndarray
    resolution: float
    origin: tuple
    yaw: float = 0.0

    def cell(self, x, y):
        dx, dy = x - self.origin[0], y - self.origin[1]
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return (math.floor((-s*dx+c*dy)/self.resolution),
                math.floor((c*dx+s*dy)/self.resolution))

    def xy(self, cell):
        y, x = cell
        dx, dy = (x+.5)*self.resolution, (y+.5)*self.resolution
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return (self.origin[0]+c*dx-s*dy, self.origin[1]+s*dx+c*dy)

    def contains(self, p):
        return 0 <= p[0] < self.data.shape[0] and 0 <= p[1] < self.data.shape[1]


def clearance(grid, radius=.33, allowed=None):
    """Inflate occupied AND unknown cells; no path relies on unseen space.
    radius includes the 0.269 m circumscribed drone radius + safety margin.
    The half-cell diagonal accounts for discretization of obstacles.
    """
    known_free = (grid.data >= 0) & (grid.data <= 20)
    if allowed is not None:
        known_free &= allowed
    d = ndimage.distance_transform_edt(np.pad(known_free, 1))[1:-1, 1:-1]
    meters = d * grid.resolution
    return meters >= radius + grid.resolution/math.sqrt(2), meters


def reachable(safe, start):
    if not (0 <= start[0] < safe.shape[0] and 0 <= start[1] < safe.shape[1]) or not safe[start]:
        return np.zeros_like(safe)
    labels, _ = ndimage.label(safe, structure=CROSS)
    return labels == labels[start]


def astar(safe, start, goal, distance=None, resolution=.05):
    """8-connected A*, no diagonal corner cutting; soft clearance penalty."""
    def valid(p):
        return 0 <= p[0] < safe.shape[0] and 0 <= p[1] < safe.shape[1] and safe[p]
    if not valid(start) or not valid(goal):
        return []
    def h(p):
        return math.hypot(p[0]-goal[0], p[1]-goal[1])
    q = [(h(start), 0., start)]
    costs = {start: 0.}
    parents = {}
    while q:
        _, cost, p = heapq.heappop(q)
        if cost > costs[p] + 1e-9:
            continue
        if p == goal:
            path = [p]
            while p in parents:
                p = parents[p]
                path.append(p)
            return path[::-1]
        for dy, dx in ((0,1),(0,-1),(1,0),(-1,0),(1,1),(1,-1),(-1,1),(-1,-1)):
            v = p[0]+dy, p[1]+dx
            if not valid(v) or (dy and dx and not (safe[p[0]+dy,p[1]] and safe[p[0],p[1]+dx])):
                continue
            # Prefer clearance, without sacrificing heuristic admissibility.
            penalty = 0 if distance is None else .30*math.exp(-max(0.,distance[v]-.33)/.15)
            new = cost + math.hypot(dx,dy)*(1+penalty)
            if new + 1e-9 < costs.get(v, math.inf):
                costs[v] = new
                parents[v] = p
                heapq.heappush(q, (new+h(v), new, v))
    return []


def line_safe(safe, a, b):
    """Conservative supercover traversal between cell centres."""
    y, x = a
    ty, tx = b
    if not safe[a]:
        return False
    dy, dx = ty-y, tx-x
    ny, nx = abs(dy), abs(dx)
    sy, sx = (1 if dy > 0 else -1), (1 if dx > 0 else -1)
    iy = ix = 0
    while ix < nx or iy < ny:
        decision = (1+2*ix)*ny - (1+2*iy)*nx
        if decision == 0:
            if not (safe[y, x+sx] and safe[y+sy, x]):
                return False
            y += sy; x += sx; iy += 1; ix += 1
        elif decision < 0:
            x += sx; ix += 1
        else:
            y += sy; iy += 1
        if not safe[y, x]:
            return False
    return True


def smooth(safe, path, max_jump=25):
    """Shortcuts only through valid inflated cells; keeps bounded segments."""
    if not path:
        return []
    out = [path[0]]
    i = 0
    while i < len(path)-1:
        j = min(i+max_jump, len(path)-1)
        while j > i+1 and not line_safe(safe, path[i], path[j]):
            j -= 1
        out.append(path[j])
        i = j
    return out


def frontier_goal(grid, safe, start, banned=(), allowed=None):
    """Choose a reachable safe viewpoint near a free/unknown boundary.
    Frontier cells themselves usually fail footprint inflation. Use a nearby
    free viewpoint instead; never make the unknown cell the destination.
    """
    unknown = grid.data == UNKNOWN
    if allowed is not None:
        unknown &= allowed
    frontier = (grid.data >= 0) & (grid.data <= 20) & ndimage.binary_dilation(unknown, structure=CROSS)
    if allowed is not None:
        frontier &= allowed
    if not frontier.any():
        return None
    r = reachable(safe,start)
    d = ndimage.distance_transform_edt(~frontier)*grid.resolution
    candidates = r & (d <= .85)
    yy, xx = np.indices(grid.data.shape)
    # Ignore trivial nearby goals and temporarily rejected viewpoints.
    candidates &= np.hypot(yy-start[0],xx-start[1])*grid.resolution >= .25
    for bx, by in banned:
        br, bc = grid.cell(bx, by)
        candidates &= np.hypot(yy-br,xx-bc)*grid.resolution >= .45
    if not candidates.any():
        return None
    # Score proximity to start and frontier, and local frontier density.
    density = ndimage.uniform_filter(frontier.astype(float), size=max(3, round(.8/grid.resolution)))
    score = np.hypot(yy-start[0],xx-start[1])*grid.resolution + 2*d - 2*density
    score[~candidates] = np.inf
    return tuple(map(int, np.unravel_index(np.argmin(score), score.shape)))


def body_velocity(dx, dy, yaw, max_speed=.22):
    """Map-frame displacement -> ROS body-frame velocity."""
    k = min(1.0, max_speed/max(math.hypot(dx,dy),1e-9))
    c,s = math.cos(yaw),math.sin(yaw)
    return (k*(c*dx+s*dy), k*(-s*dx+c*dy))


def guard_velocity(vx, vy, ranges, angle_min, increment, range_min, range_max,
                   radius=.33, reaction=.25, decel=.5):
    """Stop if a measured obstacle is within the swept stopping corridor.
    Scan frame is assumed aligned/centred in XY with base_link (see model).
    Infinite readings indicate no return; NaN/invalid coverage fails closed.
    """
    speed = math.hypot(vx, vy)
    if speed < 1e-8:
        return 0., 0., False
    if not len(ranges) or not np.isfinite(increment) or increment == 0:
        return 0., 0., True
    a = angle_min + np.arange(len(ranges))*increment
    r = np.asarray(ranges, dtype=float)
    u = np.array([vx,vy])/speed
    direction = np.cos(a)*u[0]+np.sin(a)*u[1]
    # Require valid coverage in forward half-plane, including close contacts.
    if abs(increment)*(len(r)-1) < 2*math.pi-.12 or np.any(np.isnan(r)) or np.any(np.isneginf(r)) or np.any((r < range_min) & np.isfinite(r)):
        return 0., 0., True
    valid = np.isfinite(r) & (r <= range_max)
    along = r[valid]*direction[valid]
    lateral = r[valid]*(-np.cos(a[valid])*u[1]+np.sin(a[valid])*u[0])
    stop = speed*reaction + speed*speed/(2*decel)
    # Distance to the segment from current position to predicted stopping point.
    dist = np.hypot(along-np.clip(along,0,stop),lateral)
    if np.any(dist <= radius):
        return 0., 0., True
    return vx,vy,False
