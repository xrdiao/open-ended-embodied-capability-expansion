"""OMPL SE(2) route adapter for an observed terrain support grid."""
from dataclasses import dataclass
from math import atan2, cos, sin

import numpy as np
from ompl import base, geometric, util


@dataclass
class SupportGrid:
    x: np.ndarray
    y: np.ndarray
    height: np.ndarray
    obstacle: np.ndarray

    @classmethod
    def from_fastdem(cls, path, *, max_vertical_spread=.19):
        if not np.isfinite(max_vertical_spread) or max_vertical_spread <= 0:
            raise ValueError("Expected a positive vertical obstacle threshold")
        data = np.atleast_1d(np.genfromtxt(path, names=True, delimiter=","))
        x = np.sort(np.unique(data["x"]))
        y = np.sort(np.unique(data["y"]))
        rows = np.searchsorted(x, data["x"])
        cols = np.searchsorted(y, data["y"])
        h = np.full((len(x), len(y)), np.nan)
        h[rows, cols] = data["height"]
        # FastDEM height is a support hypothesis; large in-cell vertical
        # extent is a hard obstacle for this conservative 2.5-D adapter.
        blocked = np.zeros(h.shape, dtype=bool)
        blocked[rows, cols] = (data["high"]-data["low"]) > max_vertical_spread
        return cls(x, y, h, blocked)

    def __post_init__(self):
        self.x, self.y = np.asarray(self.x, dtype=float), np.asarray(self.y, dtype=float)
        self.height = np.asarray(self.height, dtype=float)
        self.obstacle = np.asarray(self.obstacle, dtype=bool)
        if any(axis.ndim != 1 or axis.size < 2 or not np.isfinite(axis).all() for axis in (self.x,self.y)):
            raise ValueError("Expected two finite regular grid axes with at least two cells each")
        if self.height.shape != (self.x.size,self.y.size) or self.obstacle.shape != self.height.shape:
            raise ValueError("Support and obstacle layers must match the grid axes")
        self.cell = float(np.median(np.diff(self.x)))
        if self.cell <= 0 or any(not np.allclose(np.diff(axis),self.cell,rtol=1e-4,atol=1e-7)
                                 for axis in (self.x,self.y)):
            raise ValueError("Expected regularly spaced ascending square-grid axes")
        self.origin = np.array([self.x[0], self.y[0]])-self.cell*.5

    def footprint(self, half_x=.37, half_y=.235, max_span=.125):
        if not (half_x > 0 and half_y > 0 and max_span >= 0):
            raise ValueError("Expected a positive footprint and a nonnegative span")
        # Bounds include head and stance swept margin from the public body
        # model. They are screening bounds, calibrated only in fixtures.
        dx = np.linspace(-half_x, half_x, int(np.ceil(2*half_x/.066))+1)
        dy = np.linspace(-half_y, half_y, int(np.ceil(2*half_y/.066))+1)
        ox, oy = np.meshgrid(dx, dy, indexing="ij")
        return Footprint(self, np.column_stack((ox.ravel(), oy.ravel())), max_span)


@dataclass
class Footprint:
    grid: SupportGrid
    offsets: np.ndarray
    max_span: float

    def cells(self, pose):
        x, y, yaw = pose
        c, s = cos(yaw), sin(yaw)
        offset = self.offsets
        world = np.column_stack((offset[:,0]*c-offset[:,1]*s+x,
                                 offset[:,0]*s+offset[:,1]*c+y))
        return np.floor((world-self.grid.origin)/self.grid.cell).astype(int)

    def valid(self, pose):
        if len(pose) != 3 or not np.isfinite(pose).all():
            return False
        indices = self.cells(pose)
        if np.any(indices < 0) or np.any(indices >= self.grid.height.shape):
            return False
        i, j = indices.T
        z = self.grid.height[i, j]
        return bool(np.isfinite(z).all() and not self.grid.obstacle[i, j].any()
                    and np.ptp(z) <= self.max_span)

    def segment(self, p, q):
        p, q = np.asarray(p), np.asarray(q)
        delta = q-p
        delta[2] = atan2(sin(delta[2]),cos(delta[2]))
        n = max(1, int(np.ceil(max(np.linalg.norm(delta[:2])/.018, abs(delta[2])/.042))))
        return all(self.valid(p+u*delta) for u in np.linspace(0., 1., n+1))


def tuple_pose(state):
    return state.getX(),state.getY(),state.getYaw()


def ompl_route(footprint, start, goal, seconds=2.):
    """Return exact, independently swept-checked geometric path or failure."""
    if not np.isfinite(seconds) or seconds <= 0:
        raise ValueError("Expected a positive planner time budget")
    if not footprint.valid(start):
        return dict(status="invalid_start",path=[])
    if not footprint.valid(goal):
        return dict(status="invalid_goal",path=[])
    util.setLogLevel(util.LOG_NONE)
    grid = footprint.grid
    space = base.SE2StateSpace()
    bounds = base.RealVectorBounds(2)
    bounds.setLow(0, float(grid.x[0]))
    bounds.setLow(1, float(grid.y[0]))
    bounds.setHigh(0, float(grid.x[-1]))
    bounds.setHigh(1, float(grid.y[-1]))
    space.setBounds(bounds)
    setup = geometric.SimpleSetup(space)
    setup.setStateValidityChecker(lambda state: footprint.valid(tuple_pose(state)))
    si = setup.getSpaceInformation()
    si.setStateValidityCheckingResolution(.0008)
    states = []
    for x, y, yaw in (start,goal):
        state = space.allocState()
        state.setXY(float(x),float(y))
        state.setYaw(float(yaw))
        states.append(state)
    setup.setStartAndGoalStates(*states)
    planner = geometric.RRTConnect(si)
    planner.setRange(.40)
    setup.setPlanner(planner)
    setup.solve(seconds)
    if not setup.haveExactSolutionPath():
        return dict(status="no_exact_path",path=[])
    solution = setup.getSolutionPath()
    path = [list(tuple_pose(solution.getState(i))) for i in range(solution.getStateCount())]
    if not all(footprint.segment(a,b) for a,b in zip(path,path[1:])):
        return dict(status="independent_sweep_rejected",path=[])
    return dict(status="exact",path=path)
