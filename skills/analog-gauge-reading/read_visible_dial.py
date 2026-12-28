
import argparse
import json
import math
from pathlib import Path

import numpy as np
from PIL import Image
from scipy.ndimage import label

def axis_from_red(rgb, crop, *, contrast=1.8, min_red=95.):
    x0,y0,x1,y1=crop
    if not 0 <= x0 < x1 <= rgb.shape[1] or not 0 <= y0 < y1 <= rgb.shape[0]:
        raise ValueError("Crop must be inside the source image")
    if not 1. < contrast or not 0. <= min_red < 255.:
        raise ValueError("Specify a positive red threshold and contrast greater than one")
    r, g, b = rgb[y0:y1,x0:x1].astype(float).transpose(2,0,1)
    mask = (r > min_red) & (r > contrast*g) & (r > contrast*b)
    labels,n=label(mask,structure=np.ones((3,3)))
    counts=np.bincount(labels.ravel())
    counts[0]=0
    if counts.max()<8:
        raise ValueError("No resolved red pointer inside the indicated dial")
    y,x=np.where(labels==counts.argmax())
    p=np.column_stack((x+x0,y+y0))
    mean=p.mean(axis=0)
    _,sv,axis=np.linalg.svd(p-mean,full_matrices=False)
    u=axis[0]
    if sv[0]/max(sv[1],.01)<2:
        raise ValueError("Red pixels do not resolve an elongated pointer")
    parameter=(p-mean)@u
    return np.array([mean+np.percentile(parameter,k)*u for k in (2,98)])

def main():
    from read_gauge import read_between_ticks

    parser=argparse.ArgumentParser(description="Verify a dial from a current image, visible tick coordinates, and red needle pixels.")
    parser.add_argument("image")
    parser.add_argument("--crop",nargs=4,type=int,required=True)
    parser.add_argument("--near-pivot",nargs=2,type=float,required=True)
    parser.add_argument("--tick",nargs=3,type=float,action="append",required=True,
                        metavar=("VALUE","X","Y"))
    rotation = parser.add_mutually_exclusive_group(required=True)
    rotation.add_argument("--clockwise", dest="clockwise", action="store_true")
    rotation.add_argument("--counterclockwise", dest="clockwise", action="store_false")
    parser.add_argument("--contrast", type=float, default=1.8)
    parser.add_argument("--min-red", type=float, default=95.)
    parser.add_argument("--save",required=True)
    a=parser.parse_args()
    rgb=np.asarray(Image.open(a.image).convert("RGB"))
    endpoints=axis_from_red(rgb,a.crop,contrast=a.contrast,min_red=a.min_red)
    near=int(np.argmin(np.linalg.norm(endpoints-a.near_pivot,axis=1)))
    pivot,tip=endpoints[near],endpoints[1-near]
    ordered=sorted(a.tick)
    for (va,*pa),(vb,*pb) in zip(ordered,ordered[1:]):
        req=dict(pivot=pivot.tolist(),tip=tip.tolist(),tick_a=pa,tick_b=pb,value_a=va,value_b=vb,clockwise=a.clockwise)
        try:
            result=read_between_ticks(**req)
        except ValueError:
            continue
        out=dict(source=Path(a.image).name,inputs=req,measurement=result,checked_ticks=ordered)
        with Path(a.save).open("x", encoding="utf-8") as output:
            json.dump(out, output, indent=2, allow_nan=False)
            output.write("\n")
        print(json.dumps(out))
        return
    raise SystemExit("Pointer cannot be bracketed by the supplied visible ticks.")

if __name__=="__main__":
    main()
