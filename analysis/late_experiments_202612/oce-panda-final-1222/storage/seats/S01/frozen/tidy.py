"""Camera-guided pick, place, and lid control for the public simulator."""

import base64
import io
import json
import math
import subprocess
from dataclasses import dataclass

import numpy as np
from PIL import Image
from scipy.ndimage import binary_closing, binary_dilation, binary_fill_holes, convolve, find_objects, label
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

ROBOT = '/run/public/robot'
HOME_YAW = math.pi / 2

def down(yaw):
    return Rotation.from_euler('z', yaw) * Rotation.from_euler('x', math.pi)

class Robot:
    def __init__(self):
        self.gripper = -1
        self.last_loss = None
        self.call()

    def call(self, actions=None):
        request = {'operation': 'observe'} if actions is None else {'operation': 'step', 'actions': actions}
        result = subprocess.run([ROBOT], input=json.dumps(request), capture_output=True,
                                text=True, check=True)
        self.obs = json.loads(result.stdout)
        self.state = np.array(self.obs['state'])
        return self.state

    def image(self, name='overhead'):
        return np.asarray(Image.open(io.BytesIO(base64.b64decode(self.obs['images'][name]))).convert('RGB'))

    def report(self, label):
        print(label, self.state.round(5), 'rejected', self.obs['rejected_actions'],
              'steps left', self.obs['remaining_control_steps'], flush=True)

    def wait(self, n=8, gripper=None):
        if gripper is not None:
            self.gripper = gripper
        self.call([[0., 0., 0., 0., 0., 0., self.gripper]] * n)

    def go(self, xyz, rotation=None, tolerance=.003, attempts=5, speed=.011):
        xyz = np.array(xyz, dtype=float)
        rotation = Rotation.from_rotvec(self.state[3:6]) if rotation is None else rotation
        for _ in range(attempts):
            delta = xyz - self.state[:3]
            turn = (rotation * Rotation.from_rotvec(self.state[3:6]).inv()).as_rotvec()
            if np.linalg.norm(delta) < tolerance and np.linalg.norm(turn) < .045:
                return True
            n = max(1, math.ceil(np.linalg.norm(delta) / speed), math.ceil(np.linalg.norm(turn) / .10))
            weights = np.ones(n + 3 if n > 15 else n)
            if n > 15:
                weights[:3] = [.25, .50, .75]
                weights[-3:] = [.75, .50, .25]
            command = np.r_[delta / .0125, turn / .15] / weights.sum()
            actions = [np.r_[np.clip(weight * command, -1, 1), self.gripper].tolist()
                       for weight in weights]
            before = self.state.copy()
            self.call(actions + [[0., 0., 0., 0., 0., 0., self.gripper]] * 4)
            if np.linalg.norm(self.state[:3] - before[:3]) < .0005 and np.linalg.norm(delta) > .01:
                break
        return np.linalg.norm(xyz - self.state[:3]) < .008


CAMERA_FOCAL = 298.6
CAMERA_CENTER = np.array([.438, -.0005])
CAMERA_HEIGHT = 1.230
BOX_RIM = .110
BOX_DEPTH = .222
TRANSIT = .480
LOADED_TRANSIT = .547
PARK = (.242, -.265, TRANSIT)

def world(pixel, z):
    return CAMERA_CENTER + (np.asarray(pixel) - 127.5) * [1, -1] * ((CAMERA_HEIGHT-z)/CAMERA_FOCAL)

def pixel(xy, z):
    return 127.5 + (np.asarray(xy) - CAMERA_CENTER) * [1, -1] * (CAMERA_FOCAL/(CAMERA_HEIGHT-z))

def disk(radius):
    y, x = np.ogrid[-radius:radius+1, -radius:radius+1]
    return x*x + y*y <= radius*radius

def parts(mask, minimum=1, maximum=65536):
    labs, _ = label(mask, np.ones((3, 3)))
    for key, region in enumerate(find_objects(labs), 1):
        subset = labs[region] == key
        count = np.count_nonzero(subset)
        if minimum <= count <= maximum:
            y, x = np.nonzero(subset)
            yield np.column_stack((x + region[1].start, y + region[0].start))

@dataclass
class Box:
    front: np.ndarray
    lateral: np.ndarray
    toward_front: np.ndarray
    width: float
    opened: bool
    mask: np.ndarray
    lid_top: np.ndarray
    lid_z: float

    @property
    def hinge(self):
        return self.front - BOX_DEPTH * self.toward_front

    def spot(self, side, depth):
        return self.front + side * self.lateral - depth * self.toward_front

    def contains(self, xy, margin=.011):
        delta = xy - self.front
        return (abs(delta @ self.lateral) < self.width*.5-margin
                and margin < -delta @ self.toward_front < BOX_DEPTH-margin)

def find_box(img):
    r, g, b = img.astype(np.int16).transpose(2, 0, 1)
    colored = (g-r > 11) & (b-r > 28)
    components = list(parts(colored, 1300))
    if not components:
        return None
    pts = max(components, key=len)
    hull = pts[ConvexHull(pts).vertices]
    edges = np.roll(hull, -1, axis=0) - hull
    lengths = np.linalg.norm(edges, axis=1)
    # Fit a rectangle to the hull. Its front edge remains visible with the lid up.
    directions = edges / lengths[:, None]
    directions = directions[np.abs(directions[:, 0]) >= .707]
    perpendiculars = directions[:, ::-1] * [-1, 1]
    areas = np.ptp(hull @ directions.T, axis=0) * np.ptp(hull @ perpendiculars.T, axis=0)
    lateral = directions[np.argmin(areas)]
    if lateral[0] < 0:
        lateral = -lateral
    normal = np.array([-lateral[1], lateral[0]])
    h = pts @ normal
    w = pts @ lateral
    front_h = np.quantile(h, .997)
    front_band = (h >= front_h - 5)
    lo, hi = np.quantile(w[front_band], [.025, .975])
    width = (hi-lo) * (CAMERA_HEIGHT-BOX_RIM) / CAMERA_FOCAL
    center_w = .5*(lo+hi)
    front_px = center_w*lateral + front_h*normal
    mask = np.zeros(colored.shape, bool)
    mask[pts[:, 1], pts[:, 0]] = True
    mask = binary_fill_holes(mask)
    core = (h < front_h-14) & (h > front_h-48) & (np.abs(w-center_w) < .35*(hi-lo))
    red, green, blue = img[pts[:,1], pts[:,0]].T
    bright_floor = (green>=246) & (blue>=248) & (red>=177)
    opened = np.mean(bright_floor[core]) > .30 if core.any() else False
    top_h = np.quantile(h, .009)
    top_band = h < top_h+5
    top_lo, top_hi = np.quantile(w[top_band], [.02, .98])
    top_px = .5*(top_lo+top_hi)*lateral + top_h*normal
    ratio = (top_hi-top_lo) / max(1, hi-lo)
    opened = opened or ratio > 1.13
    lid_z = np.clip(CAMERA_HEIGHT-(CAMERA_HEIGHT-BOX_RIM)/max(.1, ratio), .22, .39)
    return Box(world(front_px, BOX_RIM), lateral*[1,-1], normal*[1,-1],
               width, bool(opened), mask, world(top_px, lid_z), lid_z)

@dataclass
class Item:
    name: str
    uv: np.ndarray
    xy: np.ndarray
    z: float
    yaw: float
    score: float

ITEM_CONFIG = {
    'mint packet': (.048, .140),
    'coral packet': (.024, .117),
    'blue carton': (.031, .124),
    'yellow packet': (.029, .121),
    'metal mug': (.050, .131),
    'blue tin': (.033, .118),
    'small bottle': (.040, .120),
}

def grasp_yaw(pts):
    major = np.linalg.eigh(np.cov(pts.T))[1][:, -1]
    angle = math.atan2(-major[1], major[0])
    return angle % math.pi

def dimensions(pts):
    eigenvalues, eigenvectors = np.linalg.eigh(np.cov(pts.T))
    spans = np.ptp(pts @ eigenvectors, axis=0)
    return spans, eigenvalues[-1] / max(1, eigenvalues[0])

def detect_items(img, box, mug_hint=None, expanded=True):
    r, g, b = img.astype(np.int16).transpose(2, 0, 1)
    y, x = np.indices(r.shape)
    region = (x >= 56) & (x <= 227) & (y >= 23) & (y <= 230)
    if box:
        region &= ~binary_dilation(box.mask, disk(2))
    found = {}

    def add(name, uv, yaw, score):
        if name not in found or found[name].score < score:
            image_height, grasp_height = ITEM_CONFIG[name]
            xy = world(uv, image_height)
            if box and box.opened:
                relative = xy - box.hinge
                if abs(relative @ box.lateral) < box.width*.5+.021 and -.107 < relative @ box.toward_front < .011:
                    return
            found[name] = Item(name, np.array(uv), xy, grasp_height, yaw, score)

    # Mint wrapper and blue carton have distinct hue distributions.
    mint = (g-r>20) & (b-r>20) & (np.abs(b-g)<24)
    blue = (b-g>15) & (b-r>39) & (g-r>4)
    for pts in parts(region & binary_closing(mint, disk(2)), 135, 650):
        spans, elongation = dimensions(pts)
        if 11 < spans[0] < 27 and 16 < spans[1] < 38:
            uu, vv = pts.T
            score = len(pts) - 3*np.mean(np.maximum(b[vv,uu]-g[vv,uu],0))
            add('mint packet', pts.mean(0), grasp_yaw(pts), score)
    for pts in parts(region & binary_closing(blue, disk(5)), 75, 440):
        spans, elongation = dimensions(pts)
        if 7 < spans[0] < 20 and 13 < spans[1] < 34 and elongation > 1.6:
            axes = np.linalg.eigh(np.cov(pts.T))[1]
            coordinates = pts @ axes
            center = .5*(coordinates.min(0)+coordinates.max(0)) @ axes.T
            add('blue carton', center, grasp_yaw(pts), len(pts))
    if 'mint packet' in found and 'blue carton' in found:
        if np.linalg.norm(found['mint packet'].uv-found['blue carton'].uv) < 12:
            del found['mint packet']

    coral = (r-g>30) & (r-b>43) & (r>163) & (g>84) & (b>61)
    for pts in parts(region & binary_closing(coral, disk(2)), 142, 680):
        spans, elongation = dimensions(pts)
        if 11 < spans[0] < 27 and 17 < spans[1] < 38 and elongation > 1.2:
            add('coral packet', pts.mean(0), grasp_yaw(pts), len(pts))

    if 'mint packet' in found and 'coral packet' in found:
        found['mint packet'].z = .122

    # The narrow green or coral edge stays visible if a packet tips over.
    if expanded:
        edge_colors = {
            'mint packet': (g-r>12) & (b-r>8) & (g-b>3),
            'coral packet': (r-g>20) & (r-b>28) & (r>150) & (g>80) & (b>53),
        }
        for name, mask in edge_colors.items():
            if name in found:
                continue
            radius = 4 if name == 'coral packet' else 3
            for pts in parts(region & binary_closing(mask, disk(radius)), 32, 208):
                spans, elongation = dimensions(pts)
                if 3 < spans[0] < 11 and 17 < spans[1] < 34 and elongation > 2.7:
                    center = pts.mean(0)
                    add(name, center, grasp_yaw(pts), len(pts))
                    if name in found:
                        found[name].z = .151
                        found[name].xy = world(center, .072)

    # The label on the orange packet divides the yellow surface in half.
    warm = (r>140) & (r-b>45) & (g-b>25) & (r-g<87)
    orange_region = region.copy()
    for name in ('coral packet', 'mint packet'):
        if name in found:
            center = found[name].uv
            orange_region &= (x-center[0])**2+(y-center[1])**2 > 17**2
    for pts in parts(orange_region & binary_closing(warm, disk(3)), 70, 500):
        spans, elongation = dimensions(pts)
        if 6 < spans[0] < 18 and 11 < spans[1] < 30 and elongation > 1.3:
            u,v = pts.T
            strength = np.mean(r[v,u]-b[v,u])
            if strength > 55 and np.median(r[v,u]-g[v,u]) < 49:
                add('yellow packet', pts.mean(0), grasp_yaw(pts), len(pts)+strength)

    # Find the hollow rim of the mug, so the handle does not bias its center.
    dark = (r<162) & (g<162) & (b<162) & (np.maximum.reduce([r,g,b])-np.minimum.reduce([r,g,b])<24)
    rr, cc = np.ogrid[-9:10, -9:10]
    radii = np.hypot(rr, cc)
    mug_score = np.zeros(r.shape, dtype=float)
    for radius in (5., 5.7, 6.4):
        rim = (abs(radii-radius) < 1.25).astype(float)
        inside = (radii < radius-2.25).astype(float)
        score = convolve(dark.astype(float), rim/rim.sum() - .95*inside/inside.sum())
        mug_score = np.maximum(score, mug_score)
    allowed = region.copy()
    for item in found.values():
        allowed &= (x-item.uv[0])**2+(y-item.uv[1])**2 > 13**2
    mug_allowed = allowed & (x > 56) & ((y < 157) | (x > 102))
    if mug_hint is not None:
        center = pixel(mug_hint, .036)
        mug_allowed &= (x-center[0])**2+(y-center[1])**2 < 43**2
    else:
        mug_allowed &= (x > 64) | (y < 109)
    v,u = np.unravel_index(np.argmax(np.where(mug_allowed, mug_score, -1)), r.shape)
    if mug_score[v,u] > .36:
        add('metal mug', [u,v], .22, mug_score[v,u])
    if 'metal mug' not in found and mug_hint is not None:
        # A cup on its side shows the body and one narrow rim edge from above.
        gray = (np.abs(r-g)<16) & (np.abs(g-b)<16) & (g<243)
        nearby = mug_allowed & ((x-center[0])**2+(y-center[1])**2 < 32**2)
        ink = gray & nearby
        for component in parts(binary_dilation(ink, disk(2)), 50, 410):
            uu, vv = component.T
            points = component[ink[vv,uu]]
            if len(points) < 7:
                continue
            spans, _ = dimensions(points)
            if not (3 < spans[0] < 17 and 6 < spans[1] < 25):
                continue
            uv = points.mean(0)
            score = len(points)-.7*np.linalg.norm(uv-center)
            if score > 0:
                add('metal mug', uv, grasp_yaw(points), score)
                if 'metal mug' in found:
                    found['metal mug'].z = .121

    # The small blue tin has a blue rim and a lightly patterned pale circular top.
    blue_rim = (b-r > 12) & (b-g > 6) & (r < 215)
    cyan_trace = (g-r > 5) & (b-r > 6)
    tin_allowed = allowed & ((y<160) | (x>112)) if expanded else allowed
    for pts in parts(tin_allowed & binary_closing(cyan_trace | blue_rim, disk(2)), 12, 190):
        u,v = pts.T
        if not (5<=np.ptp(u)<=16 and 4<=np.ptp(v)<=16):
            continue
        count = np.count_nonzero(blue_rim[v,u])
        if count < 4:
            continue
        uv = .5 * np.array([u.min()+u.max(), v.min()+v.max()])
        if np.ptp(v) < 9 and count < 22:
            uv[1] -= 2.
        add('blue tin', uv, .23, min(len(pts),125) + count*.4)

    # At some angles the tin's cap is bright cyan and its rim is washed out.
    if expanded:
        pale_blue = (r>=172) & (r<251) & (g>=241) & (b>=242) & (g-r>6) & (b-r>7)
        tin_region = region & ((y<160) | (x>112))
        for pts in parts(tin_region & binary_closing(pale_blue, disk(2)), 25, 189):
            u, v = pts.T
            w, h = np.ptp(u), np.ptp(v)
            if not (6 <= w <= 16 and 6 <= h <= 16 and min(w,h) > .60*max(w,h)):
                continue
            uv = .5*np.array([u.min()+u.max(), v.min()+v.max()])
            if any(np.linalg.norm(item.uv-uv) < 11 for item in found.values() if item.name != 'blue tin'):
                continue
            add('blue tin', uv, .23, 93+len(pts)*.66)

    # A pale yellow cap is the strongest top-view feature of the small bottle.
    pale = (r>=235) & (g>=218) & (r-g<=17) & (g-b>18) & (r-b>23) & (b>=153)
    bottle_allowed = region.copy()
    for item in found.values():
        bottle_allowed &= (x-item.uv[0])**2+(y-item.uv[1])**2 > 13**2
    for pts in parts(bottle_allowed & binary_closing(pale, disk(2)), 10, 107):
        u,v = pts.T
        wide, tall = np.ptp(u), np.ptp(v)
        if not (4 <= wide <= 13 and 3 <= tall <= 13):
            continue
        if min(wide,tall)/max(wide,tall) < .50:
            continue
        strength = np.quantile((g-b)[v,u], .6)
        if strength < 24:
            continue
        add('small bottle', pts.mean(0), HOME_YAW, len(pts)*.4+strength)
    orange_side = (r>155) & (r-g>26) & (g-b>23) & (r-b>67)
    for pts in parts(bottle_allowed & binary_closing(orange_side, disk(2)), 35, 159):
        spans, elongation = dimensions(pts)
        u, v = pts.T
        saturation = np.median(r[v,u]-g[v,u])
        if 3 < spans[0] < 12 and 7 < spans[1] < 18 and elongation > 1.24 and saturation > 40:
            add('small bottle', pts.mean(0), grasp_yaw(pts), len(pts)*.41+saturation*.7)
    return found

def raise_arm(robot, height=TRANSIT, speed=.011):
    if robot.state[2] < height-.005:
        return robot.go([*robot.state[:2], height], attempts=3, speed=speed)
    return True

def park(robot, alternate=False):
    raise_arm(robot)
    where = [.215,-.320,TRANSIT] if alternate else PARK
    return robot.go(where, down(HOME_YAW), attempts=3)

def wrap_yaw(yaw):
    return yaw % math.pi

def log(*message):
    print(*message, flush=True)

def holding(robot):
    return min(robot.state[6:8]) >= .0027

def pick(robot, item, retry=0, support_packets=True):
    robot.last_loss = None
    yaw = item.yaw
    shift = np.zeros(2)
    height = item.z
    mug = item.name == 'metal mug'
    if mug and item.z > .123:
        heights = (.130, .125, .122, .136, .119, .125)
        turns = (0., .22, .52, math.pi/2, .37, 1.27)
        shift += [0,.003]
        height = heights[retry % len(heights)]
        yaw = turns[retry % len(turns)]
    if retry and item.name == 'mint packet' and item.z < .148:
        height = min(height, .123)
    if retry:
        offsets = ((0,.003),(-.004,0),(.006,0),(0,-.006),(.007,.004),(0,0))
        xx, yy = offsets[(retry-1) % len(offsets)]
        shift += [xx, yy]
        if not mug:
            turns = (0., .23, -.35, .48, math.pi/2, -.51)
            yaw = wrap_yaw(yaw+turns[(retry-1) % len(turns)])
            height = max(.116, height + (-.003,-.002,.004,-.003,-.006,.003)[(retry-1) % 6])
    rotation = down(yaw)
    xy = item.xy + shift
    roof = max(TRANSIT, min(.51, robot.state[2]))
    robot.gripper = -1
    raise_arm(robot, roof)
    if not robot.go([*xy, roof], rotation, attempts=3):
        robot.report('pregrasp stalled')
        return False
    if not robot.go([*xy, height], rotation, tolerance=.0025, attempts=3, speed=.008):
        robot.report('descent stalled')
        raise_arm(robot)
        return False
    robot.wait(17, 1)
    robot.report('grip')
    if holding(robot):
        held_pose = Rotation.from_rotvec(robot.state[3:6])
        lift = robot.state[:3].copy()
        lift[2] = height + .051 if mug else .256
        robot.go(lift, held_pose, attempts=3, speed=.0045)
        if mug and holding(robot):
            # Support the cup with the lower finger during the carry.
            center = robot.state[:3] + held_pose.apply([0,0,.110])
            axis = rotation.apply([1,0,0])
            tilt = .45 if retry % 2 == 0 else -.48
            tilted = Rotation.from_rotvec(tilt*axis)*held_pose
            goal = center + [0,0,.055] - tilted.apply([0,0,.110])
            robot.go(goal, tilted, attempts=3, speed=.0038)
        if holding(robot):
            packet = support_packets and item.name in ('mint packet', 'coral packet')
            slim_hold = min(robot.state[6:8]) < .018
            if packet and slim_hold and retry == 0 and item.z < .148:
                robot.go([*robot.state[:2], .155], held_pose, attempts=2, speed=.004)
            elif packet and slim_hold:
                measured = Rotation.from_rotvec(robot.state[3:6])
                center = robot.state[:3]+measured.apply([0,0,.110])
                axis = rotation.apply([1,0,0])
                tilt = (-.50 if retry%2 else .50)
                supported = Rotation.from_rotvec(tilt*axis)*measured
                goal = center+[0,0,.035]-supported.apply([0,0,.110])
                robot.go(goal, supported, attempts=3, speed=.0037)
                if holding(robot):
                    return True
            else:
                return True
        robot.last_loss = xy.copy()
    robot.wait(5, -1)
    raise_arm(robot)
    return False

SLOTS = [(-.080,.078), (.080,.078), (0,.133), (-.080,.136),
         (.082,.136), (0,.055), (0,.100)]

def drop(robot, box, index, name=None, expanded=True):
    side, depth = SLOTS[index % len(SLOTS)]
    side *= min(1., box.width/.295)
    if name == 'metal mug':
        side = np.clip(side, -.044, .044)
        depth = max(depth, .112)
    opening = box.spot(side, depth)
    rotation = Rotation.from_rotvec(robot.state[3:6])
    offset = rotation.apply([0,0,.110])[:2]
    xy = opening - offset
    height = .526 if name == 'metal mug' or np.linalg.norm(offset) > .030 else LOADED_TRANSIT
    origin = robot.state[:2].copy()
    if not raise_arm(robot, height, speed=.0045):
        robot.report('transport lift stalled')
        robot.last_loss = origin + offset
        return False
    if not holding(robot):
        robot.last_loss = origin + offset
        return False
    # Check the grip beside the lid and again over the opening.
    initial_depth = (origin+offset-box.hinge) @ box.toward_front
    final_depth = (opening-box.hinge) @ box.toward_front
    stops = [xy]
    if initial_depth < -.19 and (expanded or name in ('metal mug', 'blue carton') or min(robot.state[6:8]) < .016):
        fraction = (-.147-initial_depth)/(final_depth-initial_depth)
        stops.insert(0, origin + fraction*(xy-origin))
    last = origin+offset
    for target in stops:
        ok = robot.go([*target, height], rotation, attempts=4, speed=.0045)
        current = robot.state[:2] + offset
        if not holding(robot):
            robot.last_loss = .5*(last+current)
            return None
        if not ok:
            robot.report('transport stalled')
            return False
        last = current
    robot.report('over box')
    release_height = .205 if name in ('metal mug', 'mint packet', 'coral packet', 'blue carton') else .191
    robot.go([*xy, release_height], rotation, attempts=3, speed=.006)
    if robot.state[2] > .31 or not box.contains(robot.state[:2]+offset):
        robot.report('release pose stalled')
        return False
    robot.wait(16, -1)
    robot.report('release')
    return True

def close_box(robot, box, attempt=0):
    raise_arm(robot)
    rotation = down(HOME_YAW)
    normal = box.toward_front
    z = float(np.clip(box.lid_z+.090 + .012*(attempt%3), .340, .435))
    start = box.lid_top - .053*normal + (attempt//3)*.025*box.lateral
    robot.gripper = 1
    if not robot.go([*start, TRANSIT], rotation, attempts=3):
        return False
    if not robot.go([*start, z], rotation, attempts=3):
        return False
    end = box.hinge + .137*normal
    robot.go([*end, z-.009], rotation, attempts=3, speed=.005)
    robot.wait(13)
    raise_arm(robot)
    return True

def settle_contents(robot, box):
    robot.gripper = 1
    rotation = down(HOME_YAW)
    strokes = [(-.099, .156, -.012, .082),
               (.099, .151, .023, .071),
               (0., .147, 0., .057)]
    for left, rear, right, front in strokes:
        begin = box.spot(left, rear)
        end = box.spot(right, front)
        raise_arm(robot, .406)
        if not robot.go([*begin, .406], rotation, attempts=3):
            continue
        robot.go([*begin, .176], rotation, attempts=2, speed=.006)
        if robot.state[2] < .222:
            robot.go([*end, .177], rotation, attempts=2, speed=.0045)
        raise_arm(robot, .406)
    raise_arm(robot)


def seat_lid(robot, box, attempt):
    raise_arm(robot)
    side = (-.066, .066, 0.)[attempt % 3]
    target = box.spot(side, .060 if side else .093)
    robot.gripper = 1
    rotation = down(HOME_YAW)
    if not robot.go([*target, TRANSIT], rotation, attempts=3):
        return
    robot.go([*target, .249], rotation, attempts=3, speed=.006)
    press = [0., 0., -.37, 0., 0., 0., 1.]
    robot.call([press] * 13)
    robot.report('lid seated at')
    raise_arm(robot)


def run():
    robot = Robot()
    park(robot)
    initial = robot.image()
    initial_items = detect_items(initial, find_box(initial), expanded=False)
    separated = 'mint packet' in initial_items and 'coral packet' in initial_items
    tin = initial_items.get('blue tin')
    carton = initial_items.get('blue carton')
    clear_tin = tin is not None and carton is not None and np.linalg.norm(tin.xy-carton.xy) > .20
    expanded = separated or not clear_tin
    support_packets = expanded and not separated
    order = ['small bottle','metal mug','mint packet','coral packet','blue carton','blue tin','yellow packet']
    attempts = dict.fromkeys(order, 0)
    limits = dict.fromkeys(order, 4)
    limits.update({'metal mug': 6, 'mint packet': 7, 'coral packet': 8})
    dropped = set()
    slot = 0
    mug_hint = None
    for cycle in range(28):
        frame = robot.image()
        box = find_box(frame)
        items = detect_items(frame, box, mug_hint, expanded)
        log('scan', cycle, 'opened', None if box is None else box.opened,
            {name: np.round(obj.xy, 3).tolist() for name,obj in items.items()})
        if not box or not box.opened:
            break
        available = [name for name in order if name in items and name not in dropped and attempts[name] < limits[name]]
        if not available:
            park(robot, alternate=True)
            alternate_box = find_box(robot.image())
            if alternate_box and alternate_box.opened:
                alternate_items = detect_items(robot.image(), alternate_box, mug_hint, expanded)
                if any(name in alternate_items and name not in dropped and attempts[name] < limits[name] for name in order):
                    box, items = alternate_box, alternate_items
                    available = [name for name in order if name in items and name not in dropped and attempts[name] < limits[name]]
            if not available:
                break
        name = min(available, key=lambda name: (attempts[name], order.index(name)))
        item = items[name]
        log('pick', name, 'attempt', attempts[name]+1,
            item.xy.round(4), round(item.z,3), 'yaw', round(math.degrees(item.yaw),1))
        success = pick(robot, item, attempts[name], support_packets)
        attempts[name] += 1
        if success:
            robot.report('lift')
            outcome = drop(robot, box, slot, name, expanded)
            if outcome is True:
                dropped.add(name)
                slot += 1
            elif outcome is None:
                slot += 1
            else:
                raise_arm(robot)
                robot.wait(12, -1)
        if name == 'metal mug':
            mug_hint = None if name in dropped else robot.last_loss
        if robot.last_loss is not None:
            log('grip lost near', robot.last_loss.round(3))
        park(robot)

    box = find_box(robot.image())
    if box and box.opened and box.lid_z > .255:
        settle_contents(robot, box)
        park(robot)
    seated = False
    for attempt in range(6):
        box = find_box(robot.image())
        if box is None:
            park(robot, alternate=True)
            continue
        if not box.opened and seated:
            break
        if box.opened and box.lid_z > .255:
            log('close lid', attempt+1, 'hinge', box.hinge.round(3), 'top', box.lid_top.round(3), round(box.lid_z,3))
            close_box(robot, box, attempt)
        else:
            seat_lid(robot, box, attempt)
            seated = True
        park(robot, alternate=(attempt%2==1))
    robot.wait(15, -1)
    log('confirmed releases', sorted(dropped))
    robot.report('final')

if __name__ == '__main__':
    run()
