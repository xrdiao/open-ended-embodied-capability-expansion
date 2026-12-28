"""Build local traversability from public point clouds and plan an observed route."""
from heapq import heappop, heappush

import numpy as np
from scipy.ndimage import distance_transform_edt, maximum_filter

CELL = .09
ORIGIN = np.array([-10.,-10.])
SIZE = 223
DELTAS = [(1,0),(-1,0),(0,1),(0,-1),(1,1),(-1,1),(1,-1),(-1,-1)]


class Terrain:
    def __init__(self):
        self.low = np.full((SIZE,SIZE), np.inf)
        self.high = np.full_like(self.low,-np.inf)
        self.hazards = np.zeros_like(self.low,dtype=bool)
        self.inferred = np.full_like(self.low,np.nan)
        self.distance = np.full_like(self.low,np.inf)
        self.free = np.zeros_like(self.low,dtype=bool)
        self.surface_level = 0.

    def grid(self, xy):
        return (np.floor((np.asarray(xy)-ORIGIN)/CELL).astype(int)).clip(0,SIZE-1)

    def world(self, xy):
        return (np.asarray(xy)+.5)*CELL + ORIGIN

    def add(self, points, ground_height, *, camera=False):
        good = np.isfinite(points).all(axis=1)
        points = points[good]
        if not len(points):
            return
        x,y = self.grid(points[:,:2]).T
        z = points[:,2]
        # Surface estimates come from low points plus measured sole height.
        # Keep observations of elevated returns separately as obstacles.
        np.minimum.at(self.low, (x,y), z)
        np.maximum.at(self.high, (x,y), z)

    def mark_feet(self, state):
        loaded = state["odom"].loaded
        xyz = state["odom"].soles_world[loaded]
        x,y = self.grid(xyz[:,:2]).T
        np.minimum.at(self.low,(x,y),xyz[:,2])

    def align_level(self, level, anchor):
        i,j = self.grid(anchor)
        window = self.low[max(0,i-5):i+6,max(0,j-5):j+6]
        points = window[np.isfinite(window) & (np.abs(window - level) < .14)]
        if len(points) < 16:
            return level
        groups = np.round(points/.026).astype(int)
        bins, counts = np.unique(groups,return_counts=True)
        mode = bins[np.argmax(counts)]
        if counts.max() < max(9, .36*len(points)):
            return level
        return float(np.median(points[groups == mode]))

    def update(self, level, *, anchor=None, max_change=.08):
        if anchor is not None:
            level = self.align_level(level,anchor)
        self.surface_level = level
        support = (self.low >= level-max_change) & (self.low <= level+max_change)
        if not support.any():
            self.free.fill(False)
            return
        difference = self.high - np.where(support,self.low,level)
        block = (difference>.14) | (self.low < level-max_change)
        footprint = distance_transform_edt(~block)*CELL if block.any() else np.full_like(self.low,10)
        distance, inds = distance_transform_edt(~support,return_indices=True)
        self.distance = distance*CELL
        self.inferred = self.low[tuple(inds)]
        self.hazards = block
        # Estimate only gaps between nearby observations and require a clear
        # footprint. Longer unobserved patches remain unavailable to planning.
        self.free = (self.distance < .215) & (footprint > .30)
        window = maximum_filter(self.distance,size=5)
        self.free &= window < .37

    def height(self, xy, fallback):
        x,y = self.grid(xy).T
        samples = self.inferred[x,y]
        return np.where(np.isfinite(samples)&(self.distance[x,y]<.28),samples,fallback)

    def clear(self, xy):
        indices = self.grid(xy)
        return self.free[tuple(indices.T)]

    def nearby_obstacles(self, xy):
        i,j = self.grid(xy)
        low = np.maximum([i-5,j-5],0)
        high = np.minimum([i+6,j+6],SIZE)
        cells = np.argwhere(self.hazards[low[0]:high[0],low[1]:high[1]])+low
        return np.round(self.world(cells[:24]),3)

    def clearance(self, xy, goal):
        count = max(2,int(np.linalg.norm(goal-xy)/.045)+1)
        samples = np.linspace(xy,goal,count)
        i,j = self.grid(samples).T
        support = self.inferred[i,j]
        return bool(np.all(self.free[i,j]) and np.max(np.abs(np.diff(support))) <= .115)

    def route(self, xy, target, desired_distance):
        start = tuple(self.grid(xy))
        candidates = np.argwhere(self.free)
        if not len(candidates):
            return [], None
        local = self.world(candidates)
        dist = np.linalg.norm(local-target,axis=1)
        current_distance = np.linalg.norm(xy-target)
        final = (dist>=desired_distance-.12)&(dist<=desired_distance+.17)
        corridor = dist < current_distance-.075
        rank = np.where(final,0.,1.)+np.abs(dist-desired_distance)+.16*np.linalg.norm(local-xy,axis=1)
        destinations = candidates[np.argsort(np.where(corridor | final, rank, np.inf))[:60]]
        destinations = [tuple(p) for p in destinations if tuple(p)!=start and
                        (np.linalg.norm(self.world(p)-target)<current_distance-.07 or
                         abs(np.linalg.norm(self.world(p)-target)-desired_distance)<.18)]
        if not destinations:
            return [], None
        for end in destinations[:28]:
            dest = self.world(end)
            if self.clearance(xy,dest):
                return [dest],dest
        goal0 = np.asarray(destinations[0])
        ready = [(0.,0.,start)]
        cost, parent = {start:0.}, {}
        goal_set = set(destinations)
        for _ in range(5000):
            if not ready:
                break
            _, c, at = heappop(ready)
            if c > cost[at]:
                continue
            if at in goal_set:
                end = at
                nodes = [at]
                while at != start:
                    at = parent[at]
                    nodes.append(at)
                nodes.reverse()
                look = self.world(nodes[1])
                for node in nodes[2:]:
                    next_xy = self.world(node)
                    if not self.clearance(xy,next_xy):
                        break
                    look = next_xy
                return [look], self.world(end)
            for dx,dy in DELTAS:
                node = at[0]+dx, at[1]+dy
                if not (0 <= node[0] < SIZE and 0 <= node[1] < SIZE and self.free[node]):
                    continue
                if dx and dy and not (self.free[at[0]+dx,at[1]] and self.free[at[0],at[1]+dy]):
                    continue
                next_cost = c + np.hypot(dx,dy) + 3*self.distance[node]
                if next_cost >= cost.get(node,np.inf):
                    continue
                parent[node],cost[node]=at,next_cost
                heappush(ready,(next_cost+.60*np.linalg.norm(np.asarray(node)-goal0),next_cost,node))
        return [],None
