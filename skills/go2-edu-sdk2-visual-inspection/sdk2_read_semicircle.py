"""Read an equal-angle semicircular scale from a marked JPEG."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from PIL import Image
from scipy.optimize import least_squares

from read_gauge import read_between_ticks
from read_visible_dial import axis_from_red


def project(matrix, points):
    homogeneous = np.column_stack((points, np.ones(len(points)))) @ matrix.T
    return homogeneous[:, :2] / homogeneous[:, 2:]


def fit_projection(ideal, ticks, major):
    # Shorter minor strokes and longer major strokes have different midpoint radii.
    def matrix(params):
        return np.r_[params[:8], 1.].reshape(3, 3)

    def residual(params):
        circles = ideal.copy()
        circles[major] *= params[8]
        return (project(matrix(params), circles) - ticks).ravel()

    cx, cy = (ticks[0] + ticks[-1]) / 2
    radius = np.linalg.norm(ticks[-1] - ticks[0]) / 2
    fit = least_squares(residual, [radius, 0, cx, 0, radius, cy, 0, 0, .97],
                        loss='soft_l1')
    rms = np.sqrt(np.mean(residual(fit.x)**2))
    if not fit.success or not np.isfinite(rms) or rms > max(.8, radius * .025):
        raise ValueError(f'Tick centers do not fit the marked semicircle (RMS {rms:.2f} px).')
    return matrix(fit.x), rms, fit.x[8]


def read_dial(path, crop, zoom, marked_ticks, major_ticks):
    rgb = np.asarray(Image.open(path).convert('RGB'))
    marked = sorted((float(value), point) for value, point in marked_ticks.items())
    values = np.asarray([value for value, _ in marked])
    major = np.isin(values, major_ticks)
    if len(values) < 7 or major.sum() < 2 or (~major).sum() < 3:
        raise ValueError('Mark both endpoints plus interior ticks, including both stroke lengths.')
    ticks = (np.asarray([point for _, point in marked]) + .5) / zoom - .5 + crop[:2]
    phi = np.pi * (values - values[0]) / (values[-1] - values[0])
    ideal = np.column_stack((-np.cos(phi), -np.sin(phi)))
    projection, rms, major_radius = fit_projection(ideal, ticks, major)
    axis = axis_from_red(rgb, crop)
    rectified = project(np.linalg.inv(projection), axis)
    if np.linalg.norm(rectified[1]) < np.linalg.norm(rectified[0]):
        rectified = rectified[::-1]
        axis = axis[::-1]
    direction = rectified[1] - rectified[0]

    for i in range(len(values) - 1):
        try:
            measurement = read_between_ticks(pivot=[0,0], tip=direction.tolist(),
                                              tick_a=ideal[i].tolist(), tick_b=ideal[i+1].tolist(),
                                              value_a=values[i], value_b=values[i+1], clockwise=True)
        except ValueError:
            continue
        return dict(frame=path.name, sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                    crop=crop, zoom=zoom, marked_ticks=marked_ticks, major_ticks=major_ticks,
                    red_axis=axis.tolist(), rectified_axis=rectified.tolist(),
                    plane_to_image=projection.tolist(), fit_rms_px=rms,
                    major_midpoint_radius_relative_to_minor=major_radius,
                    interval=[values[i], values[i+1]], measurement=measurement)
    raise ValueError('The rectified needle is outside the marked scale.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('frame', type=Path)
    parser.add_argument('marks', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    data = read_dial(args.frame, **json.loads(args.marks.read_text()))
    args.output.write_text(json.dumps(data, indent=2, allow_nan=False) + '\n')
    print(json.dumps(data))
