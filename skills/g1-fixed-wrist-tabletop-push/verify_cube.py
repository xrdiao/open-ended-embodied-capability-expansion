"""Reconstruct a tabletop cube footprint from two RGB-D side faces."""
import argparse
import json
from pathlib import Path

import numpy as np
from PIL import Image


def fit_lines(xy):
    """Fit two visible orthogonal vertical faces in the horizontal plane."""
    rng = np.random.default_rng(34)
    sample = xy[rng.integers(0,len(xy),size=(750,2))]
    delta = sample[:,1]-sample[:,0]
    norm = np.linalg.norm(delta,axis=1)
    good = norm > .018
    direction = delta[good] / norm[good,None]
    normal = direction[:,::-1]*[-1.,1.]
    origin = sample[good,0]
    offsets = np.sum(origin*normal,axis=1)
    distances = np.abs(xy@normal.T-offsets)
    votes = np.sum(distances<.0016,axis=0)
    first = int(np.argmax(votes))
    mask = distances[:,first]<.0018
    # The second surface runs across the first. Exclude their shared edge.
    allowed = np.abs(normal@normal[first]) < .16
    if not allowed.any():
        raise ValueError('no orthogonal face hypothesis')
    second_votes = np.sum((distances<.0016)&(~mask[:,None]),axis=0)
    second = int(np.argmax(np.where(allowed,second_votes,-1)))
    selected = [(distances[:,first]<.0016),(distances[:,second]<.0016)&~mask]
    lines = []
    for take in selected:
        pts = xy[take]
        if len(pts) < 22:
            raise ValueError('side support too sparse')
        center = np.median(pts,axis=0)
        _,_,vt = np.linalg.svd(pts-center,full_matrices=False)
        tangent = vt[0]
        span = np.ptp(pts@tangent)
        lines.append((center,vt[1],len(pts),span))
    if abs(lines[0][1]@lines[1][1]) > .09 or min(row[3] for row in lines)<.019:
        raise ValueError('face geometry inconsistent with a cube')
    return lines


def frame_data(stem):
    record=json.loads(stem.with_suffix('.json').read_text())
    points=np.load(stem.with_suffix('.npz'))['points']
    rgb=np.array(Image.open(stem.with_suffix('.png')),dtype=float)
    r,g,b=rgb.transpose(2,0,1)
    colors=(r>55)&(r>1.65*g)&(r>1.6*b)
    valid=colors & np.isfinite(points).all(axis=-1)
    if np.count_nonzero(valid) < 90:
        raise ValueError('too few valid red depth pixels')
    return record,points[valid]


def measure(stem, edge, patch_depth):
    record,red=frame_data(stem)
    table=record['table']
    side=red[(red[:,2]>table+.012)&(red[:,2]<table+edge-.017)]
    first,second=fit_lines(side[:,:2])
    axes=np.array([first[1],second[1]])
    offsets=np.array([first[0]@first[1],second[0]@second[1]])
    vertex=np.linalg.solve(axes,offsets)
    toward=np.quantile((red[:,:2]-vertex)@axes.T,.85,axis=0)
    away=np.quantile((red[:,:2]-vertex)@axes.T,.15,axis=0)
    signs=np.where(np.abs(toward)>np.abs(away),1.,-1.)
    basis=axes*signs[:,None]
    a = basis[0]
    b = np.array([-a[1],a[0]])*np.sign(np.linalg.det(basis))
    corners=vertex+np.array([[0.,0.],a,b,a+b])*edge
    box=np.stack((corners.min(axis=0),corners.max(axis=0)))
    blue=np.array(record['blue_bounds'])
    visible_clearance=np.minimum(box[0]-blue[0],blue[1]-box[1])
    # In this frontal view the near blue edge remains visible. Use the observed
    # patch depth from the widest frame to recover far-edge clipping.
    registered_blue=blue.copy()
    registered_blue[1,0] = blue[0,0]+patch_depth
    minima=np.minimum(box[0]-registered_blue[0],registered_blue[1]-box[1])
    # Include out-of-image extent using measured cube size. The corner is fit
    # from visible side planes, independently of whether the full top is in view.
    return dict(tick=record['tick'], estimated_box=box.tolist(), vertex=vertex.tolist(),
                center=corners.mean(axis=0).tolist(), side_pixels=[first[2],second[2]],
                side_span_m=[first[3],second[3]], per_axis_minimum_clearance_m=minima.tolist(),
                raw_visible_clearance_m=visible_clearance.tolist(),
                registered_patch_bounds=registered_blue.tolist(),
                visible_top_m=float(np.quantile(red[:,2],.98)-table),
                contains_footprint=bool(np.min(minima)>.007))


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('folder',type=Path)
    args=p.parse_args()
    frames=sorted(args.folder.glob('verify-*.json'))
    if len(frames)<2:
        raise ValueError('need multiple post-withdrawal RGB-D frames')
    heights=[]
    patches=[]
    for f in frames:
        row, points=frame_data(f.with_suffix(''))
        heights.append(float(np.quantile(points[:,2],.995)-row['table']))
        patches.append(np.array(row['blue_bounds']))
    patches=np.asarray(patches)
    if np.max(np.ptp(patches[:,0,:],axis=0))>.015 or np.ptp(patches[:,1,1])>.015:
        raise ValueError('visible blue near and lateral edges are inconsistent')
    patch_depth = float(np.max(patches[:,1,0]-patches[:,0,0]))
    edge=max(heights)+.003
    if not .055<=edge<=.095:
        raise ValueError('expected measured cube edge in configured range')
    results=[]
    for f in frames:
        try:
            results.append(measure(f.with_suffix(''),edge,patch_depth))
        except ValueError as e:
            results.append(dict(frame=f.name,diagnostic=str(e)))
    valid=[r for r in results if 'center' in r]
    stable=(len(valid)>=3 and np.max(np.ptp([r['center'] for r in valid],axis=0))<.014)
    out=dict(method='two visible vertical red faces and measured cube height',
             edge_upper_estimate_m=edge, measured_patch_depth_m=patch_depth,
             samples=results, stationary_estimate=bool(stable),
             visual_success=bool(stable and all(r['contains_footprint'] for r in valid)))
    print(json.dumps(out,indent=2))


if __name__=='__main__':
    main()
