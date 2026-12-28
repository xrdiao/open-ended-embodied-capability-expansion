"""Render the SDK2 point cloud in local odometry coordinates."""
import argparse
import json
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw
from scipy.spatial.transform import Rotation


def world_points(path):
    meta = json.loads(path.with_suffix('.json').read_text())['cloud_pose']
    xyz = np.load(path)
    xyz = xyz[(np.linalg.norm(xyz[:, :2], axis=1) > .38) & (np.linalg.norm(xyz[:, :2], axis=1) < 12)]
    return Rotation.from_euler('xyz', meta['rpy']).apply(xyz + [.04, 0., .18]) + meta['pos']


def render(paths, bounds, scale=45):
    xmin, xmax, ymin, ymax = bounds
    image = Image.new('RGB', (round((ymax-ymin)*scale)+1, round((xmax-xmin)*scale)+1), '#20252d')
    draw = ImageDraw.Draw(image)
    def pix(x, y):
        return (round((ymax-y)*scale), round((xmax-x)*scale))
    for x in range(int(np.ceil(xmin)), int(np.floor(xmax))+1):
        draw.line([pix(x,ymin),pix(x,ymax)],fill='#555964')
        draw.text(pix(x,ymax), f'x{x}', fill='white')
    for y in range(int(np.ceil(ymin)), int(np.floor(ymax))+1):
        draw.line([pix(xmin,y),pix(xmax,y)],fill='#555964')
        draw.text(pix(xmax,y), f'y{y}', fill='white')
    points = np.concatenate([world_points(p) for p in paths])
    palette = ['#53667c','#8aa7bf','#31ba93','#c9d85e','#ff8f43','#f45c79','#cf72f6','#fae1ff']
    buckets = [-.36,-.22,-.07,.08,.25,.50,.85]
    for x,y,z in points[points[:,2].argsort()]:
        i,j = pix(x,y)
        if 0 <= i < image.width and 0 <= j < image.height:
            draw.point((i,j),fill=palette[np.searchsorted(buckets,z)])
    for path in paths:
        s=json.loads(path.with_suffix('.json').read_text())['camera_state_before']
        x,y=s['pos'][:2]
        yaw=s['rpy'][2]
        u,v=pix(x,y)
        draw.ellipse((u-3,v-3,u+3,v+3),outline='white')
        draw.line([(u,v),pix(x+.26*np.cos(yaw),y+.26*np.sin(yaw))],fill='white',width=1)
    return image


if __name__ == '__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('output')
    parser.add_argument('clouds',nargs='+',type=Path)
    parser.add_argument('--bounds',nargs=4,type=float,default=[-5,10,-7,7])
    args=parser.parse_args()
    render(args.clouds,args.bounds).save(args.output,quality=74)
