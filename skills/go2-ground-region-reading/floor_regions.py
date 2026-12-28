"""Detect colored ground regions from source-paired RGB-D in a local frame."""
import numpy as np
from PIL import Image
from scipy.ndimage import binary_closing, binary_fill_holes, find_objects, label, map_coordinates


HUE_DEGREES = {"green": (75, 174), "blue": (184, 254), "purple": (257, 329)}


def detect_ground_regions(sample, colors, support_height, *, height_tolerance=.14):
    """Return one geometric candidate per requested color, including clipped regions."""
    stamp, rgb, depth, k, (offset, camera), (position, rotation) = sample
    hue, sat, value = np.moveaxis(np.asarray(Image.fromarray(rgb).convert("HSV")), 2, 0)
    value_range = np.ptp(rgb, axis=2)
    result = {}
    for key, color in colors.items():
        low, high = (bound * 255 / 360 for bound in HUE_DEGREES[color])
        mask = ((hue >= low) & (hue <= high) & (sat > 145)
                & (value > 95) & (value_range > 70) & np.isfinite(depth))
        if mask.sum() < 35:
            continue
        y, x = np.nonzero(mask)
        z = depth[y, x]
        optics = np.c_[(x-k[0,2])*z/k[0,0], (y-k[1,2])*z/k[1,1], z]
        world = (optics @ camera.T + offset) @ rotation.T + position
        valid = (np.abs(world[:,2]-support_height) <= height_tolerance) & (z>.10) & (z<6.)
        ground = np.zeros_like(mask)
        ground[y[valid], x[valid]] = True
        groups, _ = label(binary_closing(ground, iterations=2, border_value=0))
        choices = []
        for ordinal, region in enumerate(find_objects(groups), 1):
            if region is None:
                continue
            rows, cols = region
            component = (groups[region] == ordinal)
            area = int(component.sum())
            if area < 38:
                continue
            y0, y1, x0, x1 = rows.start, rows.stop, cols.start, cols.stop
            height, width = component.shape
            if min(height, width) < 6 or area < .25*height*width:
                continue
            yy, xx = np.nonzero(component & ground[region])
            xx, yy = xx+x0, yy+y0
            zz = depth[yy, xx]
            points = np.c_[(xx-k[0,2])*zz/k[0,0], (yy-k[1,2])*zz/k[1,1], zz]
            points = (points @ camera.T + offset) @ rotation.T + position
            span = np.ptp(points[:,:2], axis=0)
            if not .06 < span.max() < 2.2 or span.min() < .032:
                continue
            center = np.mean(points, axis=0)
            sparse = points[::max(1,len(points)//500)]
            _, singular_values, axes = np.linalg.svd(sparse-center, full_matrices=False)
            if abs(axes[-1,2]) < .72 or singular_values[-1] > .33*singular_values[1]:
                continue
            if min(x0,y0,rgb.shape[1]-x1,rgb.shape[0]-y1) <= 3:
                complete = False
            else:
                complete = True
            filled = binary_fill_holes(component)
            light = (sat[region] < 105) & (value[region] > 150)
            glyph = light & filled & ~ground[region]
            glyph_pixels = int(glyph.sum())
            gy, gx = np.nonzero(glyph)
            interior = (glyph_pixels > 0 and min(gx.min()+x0,gy.min()+y0,
                         rgb.shape[1]-x0-gx.max(),rgb.shape[0]-y0-gy.max()) >= 9)
            readable = (min(height,width) >= 18 and glyph_pixels >= max(13, .008*area)
                        and (complete or interior))
            choices.append(dict(xyz=center.tolist(), box=[x0,y0,x1,y1],
                                uv=[float(xx.mean()),float(yy.mean())], depth=float(np.median(zz)),
                                area=area, complete=complete, glyph_pixels=glyph_pixels,
                                score=float(glyph_pixels**.5 * min(height,width)**.5),
                                color=color, readable=bool(readable), stamp_ns=stamp,
                                span_m=span.tolist()))
        if choices:
            result[key] = max(choices,key=lambda v:(v["readable"], v["area"]))
    return result


def frontoparallel_crop(sample, detection, size=280):
    """Sample the observed horizontal disk from above in camera-heading orientation."""
    _, rgb, _, k, (offset, camera), (position, rotation) = sample
    center = np.asarray(detection["xyz"])
    optical_to_world = rotation @ camera
    origin = rotation @ offset + position
    axis_up = optical_to_world[:2, 2].copy()
    if np.linalg.norm(axis_up) < .05:
        axis_up = rotation[:2,0].copy()
    axis_up /= np.linalg.norm(axis_up)
    axis_right = np.array([axis_up[1], -axis_up[0]])
    side = float(max(detection["span_m"])) * 1.28
    y, x = np.mgrid[:size, :size] / (size - 1) - .5
    world = np.empty((size,size,3))
    world[:,:,:2] = center[:2] + side*(x[...,None]*axis_right-y[...,None]*axis_up)
    world[:,:,2] = center[2]
    optical = (world - origin) @ optical_to_world
    with np.errstate(invalid="ignore", divide="ignore"):
        u = k[0,0]*optical[:,:,0]/optical[:,:,2]+k[0,2]
        v = k[1,1]*optical[:,:,1]/optical[:,:,2]+k[1,2]
    valid = np.isfinite(u) & np.isfinite(v) & (optical[:,:,2] > .05)
    coordinates = np.array([np.where(valid,v,-1),np.where(valid,u,-1)])
    return np.stack([map_coordinates(rgb[:,:,i],coordinates,order=1,mode="constant")
                     for i in range(3)],axis=-1)
