"""Footed-base data contracts; SI units, source stamps, explicit frame and epoch."""
from dataclasses import dataclass
from typing import Any
@dataclass(frozen=True)
class Result:
    status:str
    value:Any=None
    reason:str=''
    def __post_init__(self):
        if self.status not in {'effective','degraded','rejected','timeout','unknown'}:raise ValueError('invalid capability status')
    @property
    def ok(self):return self.status=='effective'

def _header(x):
    if not isinstance(x,dict) or not isinstance(x.get('frame'),str) or not x['frame'] or not isinstance(x.get('epoch'),str) or not x['epoch'] or type(x.get('stamp_ns')) is not int or x['stamp_ns']<0:raise ValueError('require frame, epoch, source stamp_ns')
def _array(x,shape=None,*,unknown=False):
    import numpy as np
    a=np.asarray(x,dtype=float)
    if shape is not None and (a.ndim!=len(shape) or any(k is not None and a.shape[i]!=k for i,k in enumerate(shape))):raise ValueError('array shape mismatch')
    if np.isinf(a).any() or (not unknown and not np.isfinite(a).all()):raise ValueError('nonfinite data')
    return a
def validate(kind,x):
    if kind=='Json':
        import json
        json.dumps(x,allow_nan=False);return
    if kind=='MotionOutcome':
        if not isinstance(x,dict) or x.get('outcome') not in ('running','arrived_stable','blocked','protected','timeout'):
            raise ValueError('invalid motion outcome')
        for key in ('control_disabled_and_zero','physical_stability_confirmed'):
            if key in x and type(x[key]) is not bool:
                raise ValueError('invalid motion stop evidence')
        return
    _header(x)
    if kind=='MotionTarget':
        if ('point' in x)==('se2' in x):
            raise ValueError('provide exactly one observed point or planar pose')
        _array(x['point'] if 'point' in x else x['se2'],(3,))
    elif kind=='ObservationFrame':
        if x.get('kind')=='xyz':_array(x['xyz'],(None,3))
        elif x.get('kind')=='rgbd':
            a=_array(x['rgb'],(None,None,3));_array(x['depth'],a.shape[:2],unknown=True);_array(x['intrinsics'],(3,3))
        else:raise ValueError('observation kind must be xyz or rgbd')
        if 'base_from_sensor' in x:_array(x['base_from_sensor'],(4,4))
    elif kind=='CloudSequence':
        frames=x['frames']
        if not isinstance(frames,list) or not frames:raise ValueError('require nonempty cloud sequence')
        for f in frames:
            validate('ObservationFrame',f)
            if f['kind']!='xyz' or f['frame']!=x['frame'] or f['epoch']!=x['epoch'] or f['stamp_ns']>x['stamp_ns']:raise ValueError('cloud frame/epoch mismatch')
        if any(a['stamp_ns']>=b['stamp_ns'] for a,b in zip(frames,frames[1:])):raise ValueError('cloud stamps must increase')
    elif kind=='PoseEstimate':
        a=_array(x['transform'],(4,4))
        import numpy as np
        if not np.allclose(a[3],[0,0,0,1]) or not np.allclose(a[:3,:3].T@a[:3,:3],np.eye(3),atol=1e-4) or not np.isclose(np.linalg.det(a[:3,:3]),1,atol=1e-4):raise ValueError('not a rigid transform')
        if not isinstance(x.get('child_frame'),str) or not x['child_frame']:raise ValueError('require child_frame')
    elif kind=='LocalMap':
        import numpy as np
        a,b=_array(x['x'],(None,)),_array(x['y'],(None,))
        if min(len(a),len(b))<2 or np.diff(a).min()<=0 or np.diff(b).min()<=0:raise ValueError('invalid map axes')
        shape=(len(a),len(b));_array(x['height'],shape,unknown=True)
        mask=np.asarray(x['obstacle'])
        if mask.shape!=shape or mask.dtype.kind!='b':raise ValueError('obstacle must be boolean map')
    elif kind=='Pose2D':_array(x['se2'],(3,))
    elif kind=='PlanarPath':
        if len(_array(x['waypoints'],(None,3)))<2:raise ValueError('path needs at least two poses')
    elif kind=='BaseCommand':_array(x['velocity_body'],(3,))
    else:raise ValueError('unknown type '+kind)
