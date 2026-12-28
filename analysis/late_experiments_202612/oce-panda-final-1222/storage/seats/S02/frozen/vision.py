"""Extract the box geometry and tabletop items from the public RGB views."""
from dataclasses import dataclass

import numpy as np
from scipy import ndimage
from scipy.spatial import ConvexHull, QhullError
from scipy.spatial.transform import Rotation

OVERHEAD_FOCAL = 297.0
OVERHEAD_CAMERA = np.array([0.439, 0.001, 1.231])
OBLIQUE_FOCAL = 327.48
OBLIQUE_CAMERA = np.array([1.12247, -0.91078, 0.95484])
OBLIQUE_ROTATION = Rotation.from_rotvec([2.13974, 0.72864, -0.34904])


def to_world(pixel, z):
    uv = np.asarray(pixel)
    scale = (OVERHEAD_CAMERA[2] - z) / OVERHEAD_FOCAL
    return OVERHEAD_CAMERA[:2] + (uv - 127.5) * np.array([1, -1]) * scale


def to_overhead(xy, z):
    scale = OVERHEAD_FOCAL / (OVERHEAD_CAMERA[2] - z)
    return 127.5 + (np.asarray(xy) - OVERHEAD_CAMERA[:2]) * np.array([1,-1]) * scale


def to_oblique(points):
    camera_points = OBLIQUE_ROTATION.apply(np.asarray(points) - OBLIQUE_CAMERA)
    return 127.5 + OBLIQUE_FOCAL * camera_points[..., :2] / camera_points[..., 2:3]


def channels(image):
    return np.asarray(image, dtype=np.int16).transpose(2, 0, 1)[:3]


def components(mask, minimum=1):
    labels, count = ndimage.label(mask, structure=np.ones((3, 3), dtype=bool))
    areas = np.bincount(labels.ravel(), minlength=count+1)
    return [(labels == i, int(areas[i])) for i in range(1, count+1) if areas[i] >= minimum]


def points_in(mask):
    rows, cols = np.nonzero(mask)
    return np.column_stack([cols, rows])


def jaw_angle(theta):
    return (theta + np.pi/2) % np.pi - np.pi/2


def rectangle(points):
    """Minimum-area enclosing rectangle in overhead pixel coordinates."""
    cart = np.array(points, dtype=float) * np.array([1, -1])
    hull = ConvexHull(cart).vertices
    edge = np.diff(cart[np.r_[hull, hull[0]]], axis=0)
    angles = np.arctan2(edge[:, 1], edge[:, 0])
    directions = np.column_stack((np.cos(angles), np.sin(angles)))
    normals = np.column_stack((-directions[:,1], directions[:,0]))
    x = cart[hull] @ directions.T
    y = cart[hull] @ normals.T
    choice = np.argmin(np.ptp(x, axis=0)*np.ptp(y, axis=0))
    e, n = directions[choice], normals[choice]
    a, b = np.ptp(x[:,choice]), np.ptp(y[:,choice])
    if a < b:
        e, n = n, -e
        a, b = b, a
    e *= np.sign(e[0]) if e[0] != 0 else 1
    n = np.array([e[1], -e[0]])
    x, y = cart @ e, cart @ n
    center = (e*(x.min()+x.max()) + n*(y.min()+y.max()))/2
    return center * np.array([1, -1]), e, n, a, b


@dataclass
class Box:
    center: np.ndarray
    long: np.ndarray
    front: np.ndarray
    width: float
    depth: float
    mask: np.ndarray
    pixel_size: tuple

    def at(self, along=0, forward=0):
        return self.center + along*self.long + forward*self.front

    @property
    def hinge(self):
        return self.at(0, -self.depth/2 + .005)


def find_box(image):
    r, g, b = channels(image)
    cold = (b-r > 15) & (b-g >= -3) & (b >= 47)
    cold[:17] = cold[237:] = False
    cold[:, :3] = cold[:, 234:] = False
    cold = ndimage.binary_closing(cold, iterations=2)
    choices = components(cold, 1200)
    if not choices:
        return None
    mask, _ = max(choices, key=lambda pair: pair[1])
    mask = ndimage.binary_fill_holes(mask)
    pts = points_in(mask)
    _, long, front, a, b = rectangle(pts)
    cart = pts * [1,-1]
    q = cart @ front
    p = cart @ long
    q_front = np.quantile(q, .998)
    p_edge = p[q > q_front - 2.6]
    p_mid = (np.quantile(p_edge,.04)+np.quantile(p_edge,.96))/2
    front_px = (p_mid * long + q_front * front) * [1,-1]
    front_xy = to_world(front_px, .103)
    # The hinged lid extends past the rear wall in the open view. Use
    # the front rim and the depth of the rectangular box base.
    depth = .220
    center = front_xy - (depth/2)*front
    width = np.clip(a * (OVERHEAD_CAMERA[2]-.185)/OVERHEAD_FOCAL, .29, .37)
    return Box(center, long, front, width, depth, mask, (a,b))


def lid_score(image, box):
    """Measure the upright lid above the rear wall in the side camera."""
    r, g, b = channels(image)
    blue = (b-r > 25) & (g-r > 9) & (b-g > 8) & (r < 169)
    fractions = []
    along = np.linspace(-.105, .105, 11)
    for angle in np.deg2rad([72, 86, 99, 111, 121]):
        height = np.linspace(.143, .207, 9)
        pos = np.array([
            [*(box.hinge+a*box.long+h*np.cos(angle)*box.front), .108+h*np.sin(angle)]
            for a in along for h in height
        ])
        uv = np.round(to_oblique(pos)).astype(int)
        u, v = uv.T
        valid = (u>=0)&(u<256)&(v>=0)&(v<256)
        fractions.append(float(blue[v[valid],u[valid]].mean()) if valid.any() else 0)
    return max(fractions)


@dataclass
class Item:
    name: str
    uv: np.ndarray
    yaw: float
    z_top: float
    grip_heights: tuple
    confidence: float

    @property
    def xy(self):
        return to_world(self.uv, self.z_top)


def find_items(image, box):
    r, g, b = channels(image)
    table = np.zeros_like(r, dtype=bool)
    table[18:238, 33:233] = True
    if box is not None:
        table &= ~ndimage.binary_dilation(box.mask, iterations=2)
    items = []

    def add(name, center, minor_yaw, z, heights, confidence):
        item = Item(name, np.asarray(center), jaw_angle(minor_yaw), z, heights, confidence)
        if .12 < item.xy[0] < .88 and abs(item.xy[1]) < .448:
            items.append(item)

    def shapes(raw, minimum, maximum, n_close=1):
        mask = ndimage.binary_closing(raw & table, iterations=n_close)
        for blob, area in components(mask, minimum):
            if area > maximum:
                continue
            points = points_in(blob)
            if (np.ptp(points, axis=0)<3).any():
                continue
            try:
                center, e, n, long, short = rectangle(points)
            except QhullError:
                continue
            yield center, e, n, long, short, blob, area

    cold = (g-r > 23) & (b-g >= -8) & (b > 105)
    for center,e,n,long,short,blob,area in shapes(cold, 32, 650):
        angle = np.arctan2(n[1],n[0])
        blue_fraction = ((b-g>13)&blob).sum()/area
        if 15.5 <= long <= 34 and 11 <= short <= 23 and blue_fraction < .52:
            add("teal book",center,angle,.032,(.135,.120,.127),.9)
        elif 13.5 <= long <= 30 and 6 <= short <= 17 and long/short > 1.35:
            add("blue carton",center,angle,.037,(.125,.133,.117),.88)
        elif 6 <= short <= 16 and long <= 17.5 and long/short < 1.57:
            add("blue tin",center,1.52,.029,(.116,.121,.130),.85)
        elif 6 <= short <= 15 and long <= 19:
            add("blue tin",center,angle,.033,(.121,.132,.115),.56)

    coral = (r-g > 30) & (g-b < .78*(r-g)+6) & (r>100)
    for center,e,n,long,short,_,area in shapes(coral, 75, 650):
        if 15 < long < 34 and 9 < short < 23:
            add("red book",center,np.arctan2(n[1],n[0]),.017,(.117,.123,.132),.9)

    golden = (r-b > 36) & (g-b > 25) & (r>125) & (g>100)
    for center,e,n,long,short,blob,area in shapes(golden, 35, 350, 3):
        color_support = np.count_nonzero(blob & (r-g>=6) & golden)
        if 12 < long < 26 and 6.5 < short < 15 and long/short > 1.18 and color_support > .24*area:
            add("yellow carton",center,np.arctan2(n[1],n[0]),.041,(.132,.123,.140),.87)

    cream = (r>=246) & (g>=235) & (np.minimum(r,g)-b>=23)
    orange = (r-g>36) & (g-b>37) & (r>145) & (b<151)
    for raw, top, heights, upright in [
        (cream,.048,(.134,.141,.125),True),
        (orange,.025,(.120,.133,.114),False)
    ]:
        for center,e,n,long,short,_,area in shapes(raw, 18, 210, 1):
            if 4.0 < short < 12 and 6 <= long <= 16 and long/short < 1.85:
                angle=0 if upright else np.arctan2(n[1],n[0])
                add("orange vial",center,angle,top,heights,.72 if upright else .65)

    dark = (np.maximum.reduce([r,g,b])-np.minimum.reduce([r,g,b])<13) & (r>34) & (r<161)
    dark &= table
    yy, xx = np.mgrid[-12:13,-12:13]
    rd = np.hypot(xx, yy)
    for radius in (5.5,6.5,7.5):
        ring = (np.abs(rd-radius) < 1.5).astype(float)
        ring /= ring.sum()
        inside = (rd<radius-2.5)
        ring[inside] -= .75/inside.sum()
        outside = (rd>radius+2.3)&(rd<radius+4.5)
        ring[outside] -= .67/outside.sum()
        score = ndimage.correlate(dark.astype(float), ring, mode="constant")
        peaks = (score == ndimage.maximum_filter(score, size=13)) & (score > .35) & (r>195) & (g>192) & table
        for center in points_in(peaks):
            u,v = center
            handle_yaw = -1.40
            if 12 <= u < 244 and 12 <= v < 244:
                neighborhood = dark[v-12:v+13,u-12:u+13]
                handle_pixels = neighborhood & (rd>radius+1.7) & (rd<radius+6.0)
                if handle_pixels.sum() >= 4:
                    direction = np.array([xx[handle_pixels].mean(),-yy[handle_pixels].mean()])
                    if np.linalg.norm(direction)>5:
                        estimated = jaw_angle(np.arctan2(direction[1],direction[0])+np.pi/2)
                        if abs(jaw_angle(estimated+1.40))>.48:
                            handle_yaw = estimated
            add("mug",center,handle_yaw,.055,(.141,.148,.131),float(score[v,u])+.28)

    # A tipped mug presents a gray side and a partial rim instead of
    # the circular opening visible when it is upright.
    neutral = (r>36)&(r<233)&(g<234)&(abs(r-b)<22)&(abs(r-g)<18)
    for center,e,n,long,short,blob,area in shapes(neutral,55,270):
        u,v = np.round(center).astype(int)
        if not (51<u<221 and 22<=v<149 and 12<long<27 and 6<short<21):
            continue
        local = np.s_[max(0,v-8):v+9,max(0,u-8):u+9]
        chromatic = np.maximum.reduce([r,g,b])-np.minimum.reduce([r,g,b])
        if (chromatic[local]>42).mean()>.18:
            continue
        if any(candidate.name=="mug" and np.linalg.norm(candidate.uv-center)<12
               for candidate in items):
            continue
        # Include the pale edge, which can be brighter than the gray silhouette.
        outline = table & (b<235) & (abs(r-b)<42) & (abs(r-g)<22)
        near = ndimage.binary_dilation(blob,iterations=4)
        boundary = points_in(outline & near)
        if len(boundary)>8:
            center = (boundary.min(axis=0)+boundary.max(axis=0))/2
        yaw = np.arctan2(n[1],n[0])
        add("mug",center,yaw,.046,(.135,.143,.124),.69)

    result = []
    for item in sorted(items,key=lambda i:i.confidence,reverse=True):
        if all(np.linalg.norm(item.uv-other.uv)>7 for other in result):
            result.append(item)
    return result


def find_handle(image,box):
    """Locate the raised dark handle on a closed lid."""
    r,g,b = channels(image)
    rows,cols = np.indices(r.shape)
    xy = to_world(np.stack([cols,rows],axis=-1),.132)
    offset = xy-box.center
    along = offset @ box.long
    forward = offset @ box.front
    dark = ((r<103)&(g<121)&(b<137)&box.mask&
            (abs(along)<.053)&(forward>.042)&(forward<.103))
    candidates = []
    for region,area in components(dark,7):
        if area > 160:
            continue
        center = xy[region].mean(axis=0)
        score = area/(1+150*np.linalg.norm(center-box.at(0,.068)))
        candidates.append((score, center))
    if candidates:
        return max(candidates,key=lambda pair:pair[0])[1]
    return box.at(0,.068)


def vial_visible_in_box(before,after,box):
    """Confirm a newly visible warm-colored vial after a dropped grasp."""
    def warm(image):
        r,g,b = channels(image)
        return (r>136)&(r-g>24)&(g-b>17)&(r-b>58)

    new_color = warm(after) & ~ndimage.binary_dilation(warm(before),iterations=2)
    rows,cols = np.indices(box.mask.shape)
    offset = to_world(np.stack([cols,rows],axis=-1),.045)-box.center
    interior = ((abs(offset@box.long)<.156)&(abs(offset@box.front)<.099)&box.mask)
    return bool(components(new_color & interior,12))
