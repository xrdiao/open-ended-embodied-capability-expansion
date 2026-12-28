"""Read pointer direction and visible tick geometry from a public gauge RGB image."""
import numpy as np
from scipy.ndimage import binary_erosion, binary_fill_holes, label

from public_quadruped import cloud


def largest(mask):
    ids, _ = label(mask)
    counts = np.bincount(ids.ravel())
    counts[0] = 0
    return ids == counts.argmax() if counts.max() else np.zeros_like(mask)


def read_dial(image):
    frame = image if isinstance(image, dict) else None
    rgb = frame["rgb"] if frame is not None else image
    r, g, b = rgb.astype(np.int16).transpose(2,0,1)
    white = (np.minimum(np.minimum(r,g),b) > 140) & ((np.maximum(np.maximum(r,g),b)-np.minimum(np.minimum(r,g),b)) < 37)
    face = binary_fill_holes(largest(white))
    y, x = np.nonzero(face)
    if len(x) < 350:
        raise ValueError("Gauge face is not visible or resolved")
    center = np.array([x.mean(), y.mean()])
    radius = (np.ptp(x)+np.ptp(y))/4
    yy, xx = np.mgrid[:r.shape[0],:r.shape[1]]
    norm = np.hypot(xx-center[0],yy-center[1])/radius
    plane = None
    dial_region = face
    if frame is not None:
        xyz = cloud(frame)
        good = np.all(np.isfinite(xyz),axis=-1)
        points = xyz[face & white & good]
        mean = points.mean(axis=0)
        _,singular,axes = np.linalg.svd(points-mean,full_matrices=False)
        if singular[-1]/singular[1] > .10:
            raise ValueError("Public gauge face depth is not planar")
        normal=axes[-1]
        up=np.array([0.,0.,1.])-normal*normal[2]
        up=up/np.linalg.norm(up)
        right=np.cross(up,normal)
        if right@frame["cam_r"][:,0]<0:
            right=-right
        plane=np.column_stack([right,-up])
        edge=xyz[face & ~binary_erosion(face) & white & good] @ plane
        if len(edge)<35:
            raise ValueError("Gauge depth cannot resolve the circular boundary")
        coef=np.linalg.lstsq(np.c_[2*edge,np.ones(len(edge))],np.sum(edge**2,axis=1),rcond=None)[0]
        plane_center=coef[:2]
        plane_radius=np.sqrt(coef[2]+plane_center@plane_center)
        flat=xyz@plane-plane_center
        norm=np.linalg.norm(flat,axis=-1)/plane_radius
        # A needle that touches an occluding silhouette can connect to the image
        # background, so hole filling alone cannot define its candidate region.
        dial_region=good & (np.abs((xyz-mean)@normal) <= .16*plane_radius)
    red = largest((r > 1.5*g) & (r > 1.5*b) & (r > 80) & dial_region & (norm < .96))
    y, x = np.nonzero(red)
    if len(x) < 20:
        raise ValueError("Gauge needle is not visible or resolved")
    points = flat[y,x] if plane is not None else np.column_stack([x,y])-center
    _, _, axis = np.linalg.svd(points - points.mean(axis=0), full_matrices=False)
    direction = axis[0]*np.sign(axis[0]@points.mean(axis=0))
    angle = float(np.degrees(np.arctan2(direction[0],-direction[1])))
    dark = face & (norm > .67) & (norm < .995) & (np.maximum(np.maximum(r,g),b) < 105) & ~red
    labels, count = label(dark)
    ticks = []
    for value in range(1,count+1):
        y,x = np.nonzero(labels == value)
        if len(x) >= 4:
            tick=flat[y,x].mean(axis=0) if plane is not None else np.array([x.mean(),y.mean()])-center
            ticks.append(float(np.degrees(np.arctan2(tick[0],-tick[1]))))
    return dict(pointer_clockwise_from_top_deg=angle, tick_clockwise_from_top_deg=sorted(ticks),
                face_center_px=center.tolist(), face_radius_px=float(radius), needle_pixels=len(points),
                perspective_rectified=plane is not None)
