"""Summarize depth-registered color components in public RGB-D snapshots."""
import argparse

import numpy as np
from PIL import Image
from scipy.ndimage import label

from panda_public import cloud

HUES = (("red", 244, 10), ("orange", 11, 25), ("yellow", 26, 48),
        ("green", 49, 105), ("cyan", 106, 139), ("blue", 140, 184),
        ("violet", 185, 216), ("pink", 217, 243))

def summarize(path):
    with np.load(path) as frame:
        p = cloud(frame)
        channels = np.asarray(Image.fromarray(frame["rgb"]).convert("HSV"))
        hue, saturation, value = np.moveaxis(channels, -1, 0)
        valid = np.isfinite(p[..., 2]) & (p[..., 2] > 0.003) & (p[..., 2] < 0.25)
        valid &= (p[..., 0] > 0.1) & (p[..., 0] < 0.9) & (np.abs(p[..., 1]) < 0.47)
        print(path, "camera", np.round(frame["origin"], 3))
        for name, lo, hi in HUES:
            mask = (hue >= lo) & (hue <= hi) if lo <= hi else (hue >= lo) | (hue <= hi)
            ids, count = label(valid & mask & (saturation > 65) & (value > 45))
            sizes = np.bincount(ids.ravel(), minlength=count + 1)
            for i in np.argsort(sizes[1:])[::-1][:12] + 1:
                if sizes[i] < 22:
                    break
                selected = ids == i
                y, x = np.where(selected)
                values = p[selected]
                top_z = np.quantile(values[:, 2], 0.95)
                top = values[values[:, 2] > top_z - .005]
                lower, upper = np.quantile(top, [.03, .97], axis=0)
                print(name, int(sizes[i]), "pixel", (int(np.median(x)), int(np.median(y))),
                      "hsv", np.median(channels[selected], axis=0).tolist(),
                      "top center", np.round((lower + upper) / 2, 4).tolist(),
                      "world min/max", np.round(np.quantile(values, [.02, .98], axis=0), 4).tolist())

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("files", nargs="+")
    for file in parser.parse_args().files:
        summarize(file)
