"""Incremental D* Lite on an inflated 8-connected grid.
Based on g/rhs consistency, reverse search, and a moving-start key modifier.
Uses geometric edge costs (no extra clearance preference beyond inflation).
"""
import heapq
import itertools
import math
import numpy as np

INF=math.inf
OFFSETS=((-1,0),(1,0),(0,-1),(0,1),(-1,-1),(-1,1),(1,-1),(1,1))


def heuristic(a,b):
    return math.hypot(a[0]-b[0],a[1]-b[1])


class DStarLite:
    def __init__(self,safe,start,goal):
        self.safe=np.array(safe,dtype=bool,copy=True)
        self.start=start; self.goal=goal
        self.g=np.full(safe.shape,INF)
        self.rhs=np.full(safe.shape,INF)
        self.km=0.
        self.heap=[]; self.active={}; self.counter=itertools.count()
        self.expanded=0
        if self.valid(self.goal):
            self.rhs[self.goal]=0.
            self.push(self.goal)

    def in_bounds(self,p):
        return 0<=p[0]<self.safe.shape[0] and 0<=p[1]<self.safe.shape[1]

    def valid(self,p):
        return self.in_bounds(p) and self.safe[p]

    def neighbors(self,p):
        y,x=p
        for dy,dx in OFFSETS:
            q=y+dy,x+dx
            if self.in_bounds(q):
                yield q

    def cost(self,a,b):
        if not self.valid(a) or not self.valid(b):
            return INF
        dy,dx=b[0]-a[0],b[1]-a[1]
        if dy and dx and not (self.safe[a[0]+dy,a[1]] and self.safe[a[0],a[1]+dx]):
            return INF
        return math.hypot(dy,dx)

    def key(self,u):
        val=min(self.g[u],self.rhs[u])
        return val+heuristic(self.start,u)+self.km,val

    def push(self,u):
        k=self.key(u); n=next(self.counter)
        self.active[u]=n
        heapq.heappush(self.heap,(k[0],k[1],n,u))

    def clean(self):
        while self.heap and self.active.get(self.heap[0][3])!=self.heap[0][2]:
            heapq.heappop(self.heap)

    def update_vertex(self,u):
        if u==self.goal:
            self.rhs[u]=0. if self.valid(u) else INF
        else:
            self.rhs[u]=min((self.cost(u,v)+self.g[v] for v in self.neighbors(u)),default=INF)
        self.active.pop(u,None)
        if not math.isclose(self.g[u],self.rhs[u],rel_tol=1e-10,abs_tol=1e-10):
            self.push(u)

    def repair(self,safe,start):
        """Update a moving start and every edge affected by changed cells."""
        if safe.shape!=self.safe.shape:
            raise ValueError('Grid resized: initialize a new D* Lite search')
        self.km+=heuristic(self.start,start)
        self.start=start
        changed=np.argwhere(self.safe!=safe)
        self.safe=np.array(safe,dtype=bool,copy=True)
        impacted=set()
        for y,x in changed:
            p=(int(y),int(x))
            impacted.add(p)
            impacted.update(self.neighbors(p))
        for u in impacted:
            self.update_vertex(u)

    def compute(self):
        if not self.valid(self.start) or not self.valid(self.goal):
            return []
        self.expanded=0
        while True:
            self.clean()
            top=self.heap[0][:2] if self.heap else (INF,INF)
            if not (top<self.key(self.start) or not math.isclose(self.rhs[self.start],self.g[self.start],rel_tol=1e-10,abs_tol=1e-10)):
                break
            if not self.heap:
                break
            a,b,_,u=heapq.heappop(self.heap)
            self.active.pop(u,None)
            old=(a,b)
            if old<self.key(u):
                self.push(u)
            elif self.g[u]>self.rhs[u]:
                self.g[u]=self.rhs[u]
                self.expanded+=1
                for v in self.neighbors(u):
                    self.update_vertex(v)
            else:
                self.g[u]=INF
                self.expanded+=1
                self.update_vertex(u)
                for v in self.neighbors(u):
                    self.update_vertex(v)
        if not math.isfinite(self.g[self.start]):
            return []
        path=[self.start]; seen={self.start}
        while path[-1]!=self.goal:
            u=path[-1]
            choices=[(self.cost(u,v)+self.g[v],heuristic(v,self.goal),v) for v in self.neighbors(u)]
            value,_,v=min(choices,default=(INF,INF,u))
            if not math.isfinite(value) or v in seen:
                return []
            path.append(v); seen.add(v)
        return path
