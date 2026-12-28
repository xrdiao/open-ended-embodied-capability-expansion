"""Supervisor wiring only; invoke the agent skill's actual OMPL planner."""
from robot_runtime import Result
from robot_runtime.adapter_support import module,require_package
import numpy as np
def plan(session,goal,map,start,footprint,seconds=2.):
    require_package('ompl','2.0.1')
    if any(x['frame']!=map['frame'] or x['epoch']!=map['epoch'] for x in (goal,start)):return Result('rejected',reason='map/pose frame or epoch mismatch')
    if not 0<float(seconds)<=30:return Result('rejected',reason='planning budget must be 0..30 s')
    core=module(session,'terrain-footprint-planning','terrain_footprint_planning.py')
    grid=core.SupportGrid(np.array(map['x']),np.array(map['y']),np.array(map['height'],float),np.array(map['obstacle'],bool))
    foot=grid.footprint(half_x=float(footprint['half_length_m']),half_y=float(footprint['half_width_m']),max_span=float(footprint['max_span_m']))
    result=core.ompl_route(foot,start['se2'],goal['se2'],seconds=float(seconds))
    if result['status']!='exact':return Result('rejected',reason=result['status'])
    return Result('effective',dict(frame=map['frame'],epoch=map['epoch'],stamp_ns=map['stamp_ns'],waypoints=result['path']),'geometric path; no dynamic feasibility claim')
