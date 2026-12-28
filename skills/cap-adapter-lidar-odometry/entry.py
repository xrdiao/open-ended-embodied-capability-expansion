"""Supervisor wiring only; KISS-ICP implementation remains in the agent skill."""
from robot_runtime import Result
from robot_runtime.adapter_support import module,require_package
import numpy as np
def estimate(session,goal,config=None):
    require_package('kiss-icp','1.3.0')
    if goal['kind']!='xyz':return Result('rejected',reason='requires instantaneous XYZ')
    cfg=dict(config or {});ext=goal.get('base_from_sensor')
    if ext is None:return Result('rejected',reason='calibrated sensor extrinsic required')
    core=module(session,'lidar-scan-odometry','lidar_scan_odometry.py')
    key=('lidar',goal['frame'],goal['epoch'],repr(cfg),np.asarray(ext).tobytes())
    if key not in session.state:session.state[key]=core.OnboardLidar(base_from_lidar=ext,**cfg)
    est=session.state[key].update(goal['stamp_ns'],goal['xyz'])
    if est.pose is None:return Result('degraded' if est.status=='geometry_degenerate' else 'rejected',reason=est.status)
    out=dict(frame='local:'+goal['epoch']+':'+str(est.epoch),child_frame='base_link',epoch=goal['epoch']+':'+str(est.epoch),stamp_ns=goal['stamp_ns'],transform=est.pose.tolist(),geometry_ratio=est.geometry_ratio)
    return Result('effective' if est.status=='registered' else 'degraded',out,est.status)
