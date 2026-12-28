"""Local RGB-D target detection and lidar obstacle planning in a relative frame."""
from heapq import heappop, heappush
import math
import numpy as np
from scipy.ndimage import distance_transform_edt, label
from scipy.optimize import least_squares

def angle_wrap(value):
    return math.atan2(math.sin(value),math.cos(value))

def green_observations(rgb,depth,K,rotation,origin,floor,expected_radius):
    r,g,b=rgb.astype(np.float32).transpose(2,0,1)
    mask=(g>42)&(g>1.28*r)&(g>1.17*b)&np.isfinite(depth)&(depth>.12)&(depth<9.)
    ids,n=label(mask)
    count=np.bincount(ids.ravel()); count[0]=0
    disks=[]; signs=[]
    for index in np.argsort(count)[-5:][::-1]:
        if count[index]<15:
            break
        y,x=np.where(ids==index)
        z=depth[y,x]
        local=np.column_stack(((x-K[0,2])*z/K[0,0],(y-K[1,2])*z/K[1,1],z))
        world=local@rotation.T+origin
        flat=np.abs(world[:,2]-floor)<.14
        if np.count_nonzero(flat)>.78*len(flat):
            points=world[flat,:2]
            span=np.ptp(points,axis=0)
            if min(span)<.32 or max(span)>2.0:
                continue
            from scipy.spatial import ConvexHull, QhullError
            try:
                hull=points[ConvexHull(points).vertices]
            except QhullError:
                continue
            initial=np.median(points,axis=0)
            fit=least_squares(lambda c: np.linalg.norm(hull-c,axis=1)-expected_radius,
                              initial,loss="soft_l1",f_scale=.09,max_nfev=15)
            residual=float(np.median(np.abs(fit.fun)))
            if residual<.18 and np.linalg.norm(fit.x-initial)<.57:
                disks.append((fit.x,len(points),residual))
        elif np.median(world[:,2])-floor>.20:
            signs.append((np.median(world[:,:2],axis=0),len(world)))
    return disks,signs

class LocalPlanner:
    def __init__(self,resolution=.14,clearance=.47,extent=8.4):
        self.step=resolution
        self.clearance=clearance
        self.span=int(math.ceil(extent/resolution))
        self.width=2*self.span+1
        self.origin=None
        self.distance=None

    def cell(self,points):
        return np.rint((points-self.origin)/self.step).astype(int)+self.span

    def point(self,cell):
        return self.origin+(np.asarray(cell)-self.span)*self.step

    def plan(self, start, goal, obstacle_xy):
        self.origin=np.asarray(start).copy()
        occ=np.zeros((self.width,self.width),dtype=bool)
        cells=self.cell(obstacle_xy)
        cells=cells[np.all((cells>=0)&(cells<self.width),axis=1)]
        occ[cells[:,0],cells[:,1]]=True
        if not occ.any():
            self.distance=np.full(occ.shape,99.)
        else:
            self.distance=distance_transform_edt(~occ)*self.step
        source=(self.span,self.span)
        target=tuple(np.clip(self.cell(goal),1,self.width-2))
        traversable=self.distance>=self.clearance
        if not traversable[target]:
            choices=np.column_stack(np.where(traversable))
            if not len(choices): return None
            target=tuple(choices[np.argmin(np.sum((choices-np.array(target))**2,axis=1))])
        cost={source:0.}; parents={}; queue=[(0.,0.,source)]
        moves=[(i,j,math.hypot(i,j)) for i in (-1,0,1) for j in (-1,0,1) if i or j]
        while queue:
            _,g,pos=heappop(queue)
            if g>cost[pos]+1e-8: continue
            if pos==target: break
            for dx,dy,step in moves:
                q=(pos[0]+dx,pos[1]+dy)
                if not (0<=q[0]<self.width and 0<=q[1]<self.width): continue
                if not traversable[q] and self.distance[q]<=self.distance[pos]+.01: continue
                if dx and dy and traversable[pos] and not (traversable[q[0],pos[1]] and traversable[pos[0],q[1]]): continue
                penalty=max(0.,.90-self.distance[q])*2.8
                next_cost=g+step*(1+penalty)
                if next_cost+1e-8<cost.get(q,1e12):
                    cost[q]=next_cost; parents[q]=pos
                    heappush(queue,(next_cost+math.hypot(q[0]-target[0],q[1]-target[1]),next_cost,q))
        if target not in parents: return None
        path=[target]
        while path[-1] in parents: path.append(parents[path[-1]])
        path=np.asarray(path[::-1])
        # Follow the earliest locally visible route segment without cutting obstacle corners.
        best=path[1]
        for cell in path[1:12]:
            length=float(np.linalg.norm(cell-path[0]))*self.step
            if length>1.15: break
            segment=np.rint(np.linspace(path[0],cell,22)).astype(int)
            distances=self.distance[segment[:,0],segment[:,1]]
            if min(distances) < min(self.clearance,self.distance[source])-.015: break
            best=cell
        return self.point(best),np.array([self.point(cell) for cell in path])
