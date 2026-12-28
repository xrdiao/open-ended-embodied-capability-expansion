"""OMPL arm-only RRT-Connect bound to observed support and public model geometry."""
import numpy as np
from ompl import base as ob, geometric as og


def safe_joint_path(arm, observed, target, root, rotation, plane, surface):
    ids=arm.ids
    space=ob.RealVectorStateSpace(len(ids))
    limits=ob.RealVectorBounds(len(ids))
    for i,(lo,hi) in enumerate(arm.limits[ids]):
        limits.setLow(i,float(lo))
        limits.setHigh(i,float(hi))
    space.setBounds(limits)
    setup=og.SimpleSetup(space)

    def valid(state):
        q=observed.copy()
        q[ids]=[state[i] for i in range(len(ids))]
        return bool(arm.self_clear(q) and arm.support_clear(q,root,rotation,surface,plane))

    start,goal=space.allocState(),space.allocState()
    for i,j in enumerate(ids):
        start[i],goal[i]=float(observed[j]),float(target[j])
    if not valid(start) or not valid(goal):
        return None
    setup.setStateValidityChecker(valid)
    setup.getSpaceInformation().setStateValidityCheckingResolution(.0025)
    setup.setStartAndGoalStates(start,goal)
    planner=og.RRTConnect(setup.getSpaceInformation())
    planner.setRange(.31)
    setup.setPlanner(planner)
    setup.solve(1.9)
    if not setup.haveExactSolutionPath():
        setup.clear()
        return None
    setup.simplifySolution(.30)
    points=[]
    for state in setup.getSolutionPath().getStates():
        q=observed.copy()
        q[ids]=[state[i] for i in range(len(ids))]
        points.append(q)
    setup.setStateValidityChecker(lambda state: True)
    setup.clear()
    return points
