"""Decode source-paired public RGB-D and LiDAR."""
import numpy as np
from PIL import Image
from scipy.ndimage import label, find_objects, binary_closing

COLORS = {"green": (75,176), "blue": (182,253), "purple": (258,323)}


def frame(io, camera, after=0):
    for ns, messages in sorted(io.buffers[camera].items(), reverse=True):
        if ns <= after:
            return None
        if not {"rgb","depth","info"} <= messages.keys():
            continue
        rgb, dep, inf = (messages[k] for k in ("rgb","depth","info"))
        if rgb.encoding != "rgb8" or dep.encoding != "32FC1" or dep.is_bigendian:
            raise ValueError("Unexpected camera encoding")
        tx = io.transforms.get(inf.header.frame_id)
        pose = io.pose_at(ns)
        if tx is None or pose is None:
            continue
        image = np.frombuffer(rgb.data, dtype=np.uint8).reshape(rgb.height,rgb.step)
        image = image[:,:rgb.width*3].reshape(rgb.height,rgb.width,3)
        depth = np.frombuffer(dep.data, dtype="<f4").reshape(dep.height,dep.step//4)[:,:dep.width]
        return ns, image, depth, np.array(inf.k).reshape(3,3), tx, pose
    return None


def project(sample, stride=4):
    _, _, depth, K, (offset, rotation), (pos, rot) = sample
    y,x = np.indices(depth.shape)
    y,x,d = y[::stride,::stride],x[::stride,::stride],depth[::stride,::stride]
    mask = np.isfinite(d)&(d>.12)&(d<6.)
    points = np.stack(((x[mask]-K[0,2])*d[mask]/K[0,0],
                       (y[mask]-K[1,2])*d[mask]/K[1,1],d[mask]),axis=1)
    body = points @ rotation.T + offset
    local = body @ rot.T
    inside_body_sweep = ((body[:,0]>-.36)&(body[:,0]<.43)&(np.abs(body[:,1])<.29)
                         &(local[:,2] > -.50)&(local[:,2] < .24))
    return local[~inside_body_sweep]+pos


def lidar_points(io, after):
    msg = io.lidar
    if msg is None or stamp_ns(msg.header.stamp) <= after:
        return None
    ns = stamp_ns(msg.header.stamp)
    pose = io.pose_at(ns)
    tx = io.transforms.get(msg.header.frame_id)
    if pose is None or tx is None or msg.is_bigendian:
        return None
    offsets = {field.name: field.offset for field in msg.fields if field.datatype == 7}
    dtype = np.dtype(dict(names=list("xyz"), formats=["<f4"]*3,
                          offsets=[offsets[k] for k in "xyz"], itemsize=msg.point_step))
    decoded = np.frombuffer(msg.data,dtype=dtype)
    points = np.column_stack([decoded[k] for k in "xyz"])
    points = points[np.isfinite(points).all(axis=1)]
    offset, rotation = tx
    pos, rot = pose
    return ns, (points@rotation.T+offset)@rot.T+pos


def stamp_ns(stamp):
    return stamp.sec*1_000_000_000+stamp.nanosec


def markers(sample, colors):
    _, rgb, depth, k, (offset, rot), (pos, orientation) = sample
    hue = np.asarray(Image.fromarray(rgb).convert("HSV"))
    h, s, v = np.moveaxis(hue,2,0)
    result = {}
    for key, color in colors.items():
        lo, hi = (x*255/360 for x in COLORS[color])
        mask = (h>=lo)&(h<=hi)&(s>120)&(v>42)&np.isfinite(depth)&(depth>.12)&(depth<6)
        groups,n = label(binary_closing(mask,iterations=2))
        candidates = []
        for i, region in enumerate(find_objects(groups),1):
            if region is None:
                continue
            y,x = region
            if (y.stop-y.start)<4 or (x.stop-x.start)<4:
                continue
            ok = (groups[region]==i)&mask[region]
            if ok.sum()<24:
                continue
            yy,xx = np.nonzero(ok)
            u,v_ = float(np.median(xx)+x.start),float(np.median(yy)+y.start)
            d = float(np.median(depth[region][ok]))
            world_floor = pos[2] - (.09 if pos[2] < .20 else .31)
            width_m = (x.stop-x.start)*d/k[0,0]
            height_m = (y.stop-y.start)*d/k[1,1]
            if not (.025 < width_m < .60 and .018 < height_m < .55 and .35 < width_m/height_m < 4.5):
                continue
            optical = np.array([(u-k[0,2])*d/k[0,0],(v_-k[1,2])*d/k[1,1],d])
            point = orientation@(rot@optical+offset)+pos
            if not world_floor+.22 < point[2] < world_floor+2.1:
                continue
            candidates.append(dict(area=int(ok.sum()),uv=[u,v_],depth=d,xyz=point.tolist(),
                                  box=[x.start,y.start,x.stop,y.stop]))
        if candidates:
            result[key] = max(candidates,key=lambda item:item["area"])
    return result
