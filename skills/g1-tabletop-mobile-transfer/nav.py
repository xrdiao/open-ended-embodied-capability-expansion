import math
import time

import numpy as np
from scipy.spatial import cKDTree
from scipy.optimize import least_squares
from navigation import LocalPlanner, angle_wrap

STEP = .075


def yaw_at(rotation):
    return math.atan2(rotation[1,0], rotation[0,0])


def basis(heading):
    return np.array([[math.cos(heading),-math.sin(heading)],
                     [math.sin(heading), math.cos(heading)]])


class Perception:
    def __init__(self, vision):
        self.vision = vision
        self.rgb_stamp = {}
        self.found = {}
        self.scan_stamp = -1
        self.occupied = {}
        self.known = set()
        self.planner = LocalPlanner(resolution=.12,clearance=.35,extent=7.5)
        self.phase_observation = {}
        self.last_objects = {}

    def frame_features(self,camera,now,colors,*,support=True):
        frame = self.vision.frame(camera)
        if frame is None or not 0 <= now-frame[0] <= 520_000_000:
            return None
        if self.rgb_stamp.get(camera) == frame[0]:
            return None
        self.rgb_stamp[camera] = frame[0]
        output = {}
        for color in colors:
            rec = self.vision.detect(frame,color)
            if rec is None:
                continue
            cloud,center,_ = rec
            if len(cloud)<20:
                continue
            plane = self.vision.tabletop(frame,center[:2],center[2]) if support else None
            value = dict(stamp=frame[0], cloud=cloud, center=center, plane=plane, camera=camera)
            output[color] = value
            self.last_objects[color] = value
        return output

    def scan(self, now, xy):
        sample = self.vision.scan_cloud(now)
        if sample is None:
            return None
        stamp,origin,cloud = sample
        if stamp == self.scan_stamp:
            return stamp
        self.scan_stamp = stamp
        dist = np.linalg.norm(cloud[:,:2]-origin[:2],axis=1)
        human_height = (cloud[:,2]>.09)&(cloud[:,2]<1.49)&(dist>.34)&(dist<9)
        obstacles = cloud[human_height,:2]
        coords = np.rint(obstacles/STEP).astype(int)
        for ix,iy in np.unique(coords,axis=0).tolist():
            self.occupied[(ix,iy)] = stamp
        # Each near-horizontal ray certifies only the cells it traversed.
        good = (cloud[:,2]>-.09)&(cloud[:,2]<1.65)&(dist>.34)&(dist<11.9)
        rays = cloud[good,:2]-origin[:2]
        length = np.linalg.norm(rays,axis=1)
        if len(rays):
            f = np.arange(.11,4.9,.065)
            rows,cols = np.where(f[None,:]<length[:,None]-.07)
            sample_xy = origin[:2]+rays[rows]*(f[cols]/length[rows])[:,None]
            cells = np.unique(np.rint(sample_xy/STEP).astype(int),axis=0)
            self.known.update(map(tuple,cells.tolist()))
        own = np.rint(xy/STEP).astype(int)
        self.known.add(tuple(own))
        # Obstacles beyond the current planning horizon cannot affect the next sweep.
        if len(self.occupied)>14000:
            self.occupied = {p:t for p,t in self.occupied.items()
                             if np.linalg.norm(np.asarray(p)*STEP-xy)<8}
        return stamp

    def free(self,a,b,head,clearance,near_table=False):
        if not self.known:
            return False
        dist = np.linalg.norm(b-a)
        center = np.linspace(a,b,max(3,int(dist/.055)+1))
        angles = np.linspace(-math.pi,math.pi,20,endpoint=False)
        unit = np.column_stack((np.cos(angles),np.sin(angles)))
        if near_table:
            forward = np.where(unit[:,0]>=0,.24,.20)
            span = np.minimum(forward/np.maximum(abs(unit[:,0]),1e-6),
                              .255/np.maximum(abs(unit[:,1]),1e-6))
            perimeter = (unit*span[:,None])@basis(head).T
        else:
            perimeter = unit*clearance
        samples = center[:,None,:]+perimeter[None,:,:]
        close_known = np.rint(samples/STEP).astype(int).reshape(-1,2)
        for p in close_known:
            if not any((p[0]+x,p[1]+y) in self.known
                       for x in range(-1,2) for y in range(-1,2)):
                self.free_failure = ('unknown',tuple(p))
                return False
        obs = np.array(list(self.occupied),dtype=float).reshape(-1,2)*STEP
        if not len(obs):
            return True
        near = obs[np.linalg.norm(obs-a,axis=1)<dist+clearance+.30]
        if not len(near):
            return True
        if not near_table:
            current = float(np.min(np.linalg.norm(near-a,axis=1)))
            limit = min(clearance, max(.205,current-.013))
            minimum = float(np.min(cKDTree(near).query(center)[0]))
            self.free_failure = ('occupied_distance',minimum,current,limit)
            return minimum>=limit
        sweep = (near[:,None,:]-center[None,:,:])@basis(head)
        inside = ((sweep[...,0] > -.20)&(sweep[...,0]<.24)&(np.abs(sweep[...,1])<.255))
        self.free_failure = ('table_body_overlap',int(inside.sum()))
        return not bool(inside.any())

    def waypoint(self, xy, goal, head, clearance, near_table, actual_heading=None):
        def clear(point):
            if not self.free(xy, point, head, clearance, near_table):
                return False
            if not near_table or actual_heading is None:
                return True
            turn = angle_wrap(head - actual_heading)
            if abs(turn) < .23:
                return True
            return all(self.free(xy, point, heading, clearance, True)
                       for heading in (actual_heading, actual_heading + .5 * turn))

        delta = goal - xy
        distance = np.linalg.norm(delta)
        probe = xy + delta * min(1., .60 / max(distance, 1e-6))
        if clear(probe):
            return probe
        obstacles = np.array(list(self.occupied), dtype=float).reshape(-1, 2) * STEP
        if len(obstacles):
            self.planner.clearance = max(.31, clearance - .02) if near_table else clearance
            plan = self.planner.plan(xy, goal, obstacles)
            if plan is not None:
                for target in [plan[0], *plan[1][1:7]]:
                    offset = target - xy
                    point = xy + offset * min(1., .46 / max(np.linalg.norm(offset), 1e-6))
                    if np.linalg.norm(point - xy) > .04 and clear(point):
                        return point
        if near_table:
            for length in (.27, .16, .085):
                if distance > length + .015:
                    point = xy + delta * (length / distance)
                    if clear(point):
                        return point
        return None


def table_stand(record,xy,distance,side_offset):
    center = record['center']
    fwd = center[:2]-xy
    norm = np.linalg.norm(fwd)
    if norm<.07:
        return None
    fwd /= norm
    cross = np.array([-fwd[1],fwd[0]])
    surface = None if record['plane'] is None else record['plane'][1]
    inset = 0.
    if surface is not None:
        rel = surface[:,:2]-center[:2]
        close = rel[abs(rel@cross)<.24]
        if len(close)>12:
            inset = max(0.,-float(np.quantile(close@fwd,.055)))
    stand = center[:2]-fwd*max(distance,inset+.245)+side_offset*cross
    return stand, math.atan2(fwd[1],fwd[0]), inset


def nearby_stances(perception, record, xy, actual_heading, clearance, tick=None):
    """Rank approach stances using observed footprint clearance and grasp reach."""
    center = np.asarray(record['center'][:2])
    bearing = math.atan2(center[1] - xy[1], center[0] - xy[0])
    candidates = []
    for angle in (0., -.28, .28, -.56, .56, -.85, .85, -1.15, 1.15):
        if tick is not None:
            tick()
        heading = bearing + angle
        forward, lateral = basis(heading).T
        for distance in (.36, .42, .47, .52):
            for offset in (.10, -.10, 0.):
                point = center - distance * forward + offset * lateral
                # The full existing near-table footprint must fit at the target.
                if not perception.free(point, point, heading, clearance, True):
                    continue
                if not perception.free(point, point, heading + .12, clearance, True):
                    continue
                if not perception.free(point, point, heading - .12, clearance, True):
                    continue
                reach = np.linalg.norm(point - center)
                score = (2.5 * abs(reach - .41) + .20 * np.linalg.norm(point - xy)
                         + .14 * abs(angle) + .06 * abs(angle_wrap(heading - actual_heading)))
                candidates.append((score, point, heading))
    candidates.sort(key=lambda row: row[0])
    return [(point, heading) for _, point, heading in candidates]


def refine_cylinder(cloud, plane, initial):
    center, radius, height = initial
    fraction = (cloud[:,2]-plane)/height
    sides = cloud[(fraction>.18)&(fraction<.76),:2]
    if len(sides)<50:
        return initial
    sides = sides[::max(1,len(sides)//1200)]
    origin = np.asarray(center[:2],dtype=float)
    spread = min(.034,max(.014,radius*.70))
    def residual(value):
        delta = sides-value[:2]
        return np.r_[np.linalg.norm(delta,axis=1)-value[2], (value[2]-radius)*1.2]
    bounds = (np.r_[origin-spread,max(.012,radius*.77)],
              np.r_[origin+spread,min(.078,radius*1.30)])
    fitted = least_squares(residual,np.r_[origin,radius],bounds=bounds,
                           loss='soft_l1',f_scale=.0018,max_nfev=22).x
    centered = sides-fitted[:2]
    radial_error = np.abs(np.linalg.norm(centered,axis=1)-fitted[2])
    if np.median(radial_error)>.004 or np.linalg.eigvalsh(np.cov(centered.T))[0]<1.6e-5:
        return initial
    return np.r_[fitted[:2],center[2]],float(fitted[2]),height
