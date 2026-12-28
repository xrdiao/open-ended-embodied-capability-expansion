"""RGB-D localization of a red button face and its nearby visual indicator."""
from dataclasses import dataclass

import numpy as np
from scipy import ndimage

from vision import Time, Vision, image_array, rotation, xyz


@dataclass(frozen=True)
class Button:
    point: np.ndarray
    normal: np.ndarray
    area: int


class ButtonVision(Vision):
    def __init__(self):
        super().__init__()
        self.observation = None
        self.torso = None

    def update(self):
        if self.odom is not None:
            stamp = Time.from_msg(self.odom.header.stamp)
            torso = self.transform('torso_link', stamp)
            if torso is not None:
                self.torso = (stamp.nanoseconds * 1e-9, xyz(torso.translation),
                              rotation(torso.rotation))
        previous = self.used
        super().update()
        if self.used == previous:
            return
        color, depth = (images[self.used] for images in self.images)
        camera = self.transform(color.header.frame_id, Time.from_msg(color.header.stamp))
        if camera is None:
            return
        cr, origin = rotation(camera.rotation), xyz(camera.translation)
        rgb = self.frame.rgb
        z = image_array(depth, np.dtype('>f4' if depth.is_bigendian else '<f4'), 1)[..., 0]
        fx, fy, cx, cy = self.info.k[0], self.info.k[4], self.info.k[2], self.info.k[5]
        r, g, b = rgb.astype(np.int16).transpose(2, 0, 1)
        red = (r > 65) & (r - g > 35) & (r - b > 28) & (g*2 < r)
        green = (g > 74) & (g - r > 45) & (g - b > 38) & (r*2 < g)
        buttons, lights = [], []
        for mask, minimum, destinations in ((red, 20, buttons), (green, 5, lights)):
            labels, count = ndimage.label(mask)
            areas = np.bincount(labels.ravel(), minlength=count+1)
            areas[0] = 0
            for idx in np.flatnonzero(areas >= minimum):
                y, x = np.nonzero(labels == idx)
                d = z[y, x]
                good = np.isfinite(d)
                if np.count_nonzero(good) < minimum:
                    continue
                med = np.median(d[good])
                good &= np.abs(d - med) < .13
                samples = np.column_stack(((x[good] - cx)*d[good]/fx,
                                           (y[good] - cy)*d[good]/fy, d[good]))
                world = cr.apply(samples) + origin
                point = np.median(world, axis=0)
                if destinations is lights:
                    lights.append((point, int(areas[idx])))
                    continue
                if not .55 < point[2] < 1.30:
                    continue
                _, values, axes = np.linalg.svd(world - world.mean(axis=0),
                                                full_matrices=False)
                if values[1]/np.sqrt(len(world)) < .014:
                    continue
                normal = axes[-1]
                if normal @ (origin - point) < 0:
                    normal = -normal
                plane_error = values[2]/np.sqrt(len(world))
                if abs(normal[2]) > .40 or plane_error > .030:
                    continue
                normal[2] = 0.
                normal /= np.linalg.norm(normal)
                buttons.append(Button(point, normal, int(areas[idx])))
        self.observation = (self.frame, buttons, lights)

