"""Recent onboard support surfaces and height-limited local routes."""
from heapq import heappop, heappush
import numpy as np
from scipy.ndimage import distance_transform_edt
from navigation import CELL, DELTAS, Terrain


def horizontal_samples(sample, stride=4):
    _, _, depth, k, (offset, camera), (position, rotation) = sample
    y, x = np.mgrid[:depth.shape[0]:stride, :depth.shape[1]:stride]
    z = depth[::stride, ::stride]
    optics = np.stack(((x-k[0, 2])*z/k[0, 0], (y-k[1, 2])*z/k[1, 1], z), axis=-1)
    body = optics @ camera.T + offset
    points = body @ rotation.T + position
    with np.errstate(invalid="ignore"):
        dx = points[1:-1, 2:] - points[1:-1, :-2]
        dy = points[2:, 1:-1] - points[:-2, 1:-1]
        nx, ny = np.linalg.norm(dx, axis=-1), np.linalg.norm(dy, axis=-1)
        normal_z = np.abs(dx[..., 0]*dy[..., 1] - dx[..., 1]*dy[..., 0])
        horizontal = (normal_z > .87*nx*ny) & (np.maximum(nx, ny) < .40) & (nx*ny > 1e-8)
    x, y, _ = np.moveaxis(body[1:-1, 1:-1], -1, 0)
    outside = (x < -.37) | (x > .44) | (np.abs(y) > .25)
    good = horizontal & outside & (z[1:-1, 1:-1] > .14) & (z[1:-1, 1:-1] < 5.0)
    return points[1:-1, 1:-1][good]


class TieredTerrain(Terrain):
    max_step = .125

    def update_observations(self, support, returns, feet, level, anchor):
        self.surface_level = level
        self.low.fill(np.inf)
        self.high.fill(-np.inf)
        top = np.full(self.low.shape, -np.inf)
        use = support[np.abs(support[:, 2]-level) < .43]
        xi, yi = self.grid(use[:, :2]).T
        np.maximum.at(top, (xi, yi), use[:, 2])
        near_floor = returns[np.abs(returns[:, 2]-level) < .24]
        xi, yi = self.grid(near_floor[:, :2]).T
        np.minimum.at(self.low, (xi, yi), near_floor[:, 2])
        xi, yi = self.grid(returns[:, :2]).T
        np.maximum.at(self.high, (xi, yi), returns[:, 2])
        observed = np.where(np.isfinite(top), top, self.low)
        contacts = np.concatenate((feet, [[*anchor, level]]))
        xi, yi = self.grid(contacts[:, :2]).T
        observed[xi, yi] = contacts[:, 2]
        distance, ids = distance_transform_edt(~np.isfinite(observed), return_indices=True)
        self.distance = distance*CELL
        self.inferred = observed[tuple(ids)]
        self.hazards = self.high > self.inferred + .195
        clearance = distance_transform_edt(~self.hazards)*CELL if self.hazards.any() else np.full_like(self.distance, 10.)
        self.free = (self.distance < .17) & (clearance > .255)
        self.low = observed

    def update(self, level, *, anchor=None):
        # The controller rebuilds layers when new observations arrive.
        pass

    def height(self, xy, fallback):
        x, y = self.grid(xy).T
        return np.where(self.distance[x, y] < .20, self.inferred[x, y], self.surface_level)

    def route(self, xy, target, desired_distance):
        start = tuple(self.grid(xy))
        if not self.free[start]:
            return [], None
        current = np.linalg.norm(xy-target)
        target_cells = self.world(np.indices(self.free.shape).transpose(1, 2, 0))
        delta = np.linalg.norm(target_cells-target, axis=-1)
        ready = [(0., start)]
        cost = {start: 0.}
        parent = {}
        best, end = np.inf, None
        for _ in range(2800):
            if not ready:
                break
            score, at = heappop(ready)
            if score != cost.get(at):
                continue
            if score*.15 > best:
                break
            gap = delta[at]
            if at != start and gap >= desired_distance-.12 and (gap < current-.055 or abs(gap-desired_distance)<.14):
                merit = abs(gap-desired_distance)*2.3 + .15*score
                if merit < best:
                    best, end = merit, at
            for di, dj in DELTAS:
                i, j = at
                node = i+di, j+dj
                if min(node) < 0 or node[0] >= self.free.shape[0] or node[1] >= self.free.shape[1]:
                    continue
                if not self.free[node] or (di and dj and not (self.free[i+di, j] and self.free[i, j+dj])):
                    continue
                step = abs(self.inferred[node]-self.inferred[at])
                if step > self.max_step:
                    continue
                new = score + CELL*(1.414 if di and dj else 1.) + 1.9*step + .22*self.distance[node]
                if new < cost.get(node, np.inf):
                    cost[node] = new
                    parent[node] = at
                    heappush(ready, (new, node))
        if end is None:
            return [], None
        path = [end]
        while path[-1] != start:
            path.append(parent[path[-1]])
        waypoint = self.world(path[-2])
        for point in reversed(path[:-2]):
            p = self.world(point)
            if np.linalg.norm(p-xy) > 1.20 or not self.clearance(xy, p):
                break
            waypoint = p
        return [waypoint], self.world(end)
