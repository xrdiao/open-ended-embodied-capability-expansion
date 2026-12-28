"""Private geometry helpers for supported book stacks."""
import numpy as np

def quat_matrix(q):
    w, x, y, z = np.asarray(q, dtype=float)
    return np.array([
        [1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w)],
        [2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w)],
        [2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y)],
    ])


def cross2(a, b):
    return float(a[0]*b[1] - a[1]*b[0])


def polygon_area(poly):
    if len(poly) < 3:
        return 0.0
    p = np.asarray(poly)
    return abs(float(np.dot(p[:,0], np.roll(p[:,1],-1)) -
                      np.dot(p[:,1], np.roll(p[:,0],-1)))) * .5


def clip_polygon(subject, clip):
    out = [np.asarray(p, dtype=float) for p in subject]
    for i in range(len(clip)):
        a = np.asarray(clip[i], dtype=float)
        b = np.asarray(clip[(i+1) % len(clip)], dtype=float)
        edge = b-a
        inp, out = out, []
        if not inp:
            break
        def inside(p):
            return cross2(edge, p-a) >= -1e-9
        def intersection(s, e):
            d = e-s
            den = cross2(d, edge)
            if abs(den) < 1e-12:
                return e
            t = cross2(a-s, edge)/den
            return s+t*d
        prev = inp[-1]
        prev_in = inside(prev)
        for cur in inp:
            cur_in = inside(cur)
            if cur_in:
                if not prev_in:
                    out.append(intersection(prev, cur))
                out.append(cur)
            elif prev_in:
                out.append(intersection(prev, cur))
            prev, prev_in = cur, cur_in
    return out


def book_box(model, name, observed):
    body = model.body(name).id
    geom = next(g for g in range(model.ngeom)
                if int(model.geom_bodyid[g]) == body
                and model.geom_contype[g] and model.geom_conaffinity[g])
    body_R = quat_matrix(observed["quaternion_wxyz"])
    geom_R = quat_matrix(model.geom_quat[geom])
    R = body_R @ geom_R
    center = (np.asarray(observed["center_m"], dtype=float)
              + body_R @ model.geom_pos[geom])
    half = model.geom_size[geom]
    local = np.array([
        [-half[0],-half[1],0], [half[0],-half[1],0],
        [half[0],half[1],0], [-half[0],half[1],0],
    ])
    footprint = center[:2] + (R @ local.T).T[:,:2]
    half_z = float(np.abs(R[2]) @ half)
    return {
        "center": center,
        "footprint": footprint,
        "bottom": float(center[2]-half_z),
        "top": float(center[2]+half_z),
        "area": polygon_area(footprint),
        "geom": model.geom(geom).name,
    }


def pose_angle(a, b):
    qa = np.asarray(a, dtype=float); qb = np.asarray(b, dtype=float)
    return float(2*np.arccos(np.clip(abs(np.dot(qa,qb)),0,1)))
