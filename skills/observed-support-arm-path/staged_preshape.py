"""Plan a G1 arm approach with measured fingers, then stage the target preshape."""
import numpy as np

from ompl_arm import safe_joint_path

def transit_with_staged_preshape(arm, observed, entry, finger_ids, opened_targets,
                                 root, rotation, plane, surface, escape_seeds=()):
    """Return collision-checked transit states followed by the opening configuration.

    Any escape seed proposes an arm-only waypoint. All transit validity checks retain
    the observed finger configuration. A new opening is checked separately at the
    planned pregrasp pose. Return None for geometry, bounds or planning failure.
    """
    start=np.asarray(observed,dtype=float)
    entry=np.asarray(entry,dtype=float).copy()
    fingers=np.asarray(finger_ids,dtype=int)
    opened=np.asarray(opened_targets,dtype=float)
    if (start.shape!=entry.shape or fingers.shape!=opened.shape or
            np.intersect1d(fingers,arm.ids).size or len(fingers)==0 or
            not np.isfinite(start).all() or not np.isfinite(entry).all() or
            not np.isfinite(opened).all()):
        raise ValueError("Expected finite named vectors and a distinct finger index set")
    fixed=np.ones(len(start),dtype=bool)
    fixed[arm.ids]=False
    entry[fixed]=start[fixed]
    pregrasp=entry.copy()
    pregrasp[fingers]=opened
    if (np.any(pregrasp<arm.limits[:,0]-1e-7) or
            np.any(pregrasp>arm.limits[:,1]+1e-7)):
        return None

    def clear(a,b):
        return bool(arm.segment(a,b,root,rotation,plane,surface))

    if not clear(entry,pregrasp):
        return None
    if clear(start,entry):
        return [start,entry,pregrasp]
    for value in escape_seeds:
        seed=start.copy()
        seed[arm.ids]=np.asarray(value,dtype=float)[arm.ids]
        if (np.any(seed<arm.limits[:,0]) or np.any(seed>arm.limits[:,1]) or
                not clear(start,seed)):
            continue
        if clear(seed,entry):
            return [start,seed,entry,pregrasp]
    path=safe_joint_path(arm,start,entry,root,rotation,plane,surface)
    if path is None or any(not clear(a,b) for a,b in zip(path,path[1:])):
        return None
    return [*path,pregrasp]
