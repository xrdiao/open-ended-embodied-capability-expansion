"""Reference interpolation and contact-feasible horizontal center of mass."""
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.interpolate import CubicSpline
from scipy.linalg import solve_banded
from scipy.optimize import minimize
from scipy.ndimage import gaussian_filter1d
from scipy.spatial.transform import Rotation

from model import ref_joints, set_kinematics

SOLE = np.array([.035, 0., -.035])
FOOT_NAMES = ('left_ankle_roll_link', 'right_ankle_roll_link')


def smoothstep(s):
    s = np.clip(s, 0., 1.)
    return s*s*(3.-2.*s)


class Motion:
    def __init__(self, m, qpos0):
        r = np.load(Path(__file__).with_name('reference.npz'))
        self.end = r['time'][-1]
        time = np.r_[r['time'], self.end + np.arange(1,101)*.02]
        self.time = time

        def extend(values):
            return np.concatenate((values, np.repeat(values[-1:],100,axis=0)))

        positions = extend(r['xyz'][:,[4,10]])
        foot_rot = extend(Rotation.from_quat(r['wxyz'][:,[4,10]].reshape(-1,4),
                                            scalar_first=True).as_euler('xyz').reshape(-1,2,3))
        qref = extend(ref_joints(r))
        pelvis = extend(r['xyz'][:,0])
        base = extend(Rotation.from_quat(r['wxyz'][:,0],scalar_first=True).as_euler('xyz'))
        foot_ids = [m.body(name).id for name in FOOT_NAMES]
        d = mj.MjData(m)
        set_kinematics(m,d,qpos0)
        actual_start = d.xpos[foot_ids].copy()
        initial_com = d.subtree_com[1].copy()

        self.swings = []
        for i in range(2):
            in_air = positions[:,i,2] > .0351
            bounds = np.flatnonzero(np.diff(np.r_[False,in_air,False].astype(int))).reshape(-1,2)
            self.swings.append([(time[start-1],time[end]) for start,end in bounds])
            first, landing = self.swings[i][0]
            s = np.clip((time-first)/(landing-first),0.,1.)
            offset = (.5+.5*np.cos(np.pi*s))[:,None]
            positions[:,i,:2] += offset*(actual_start[i,:2]-positions[0,i,:2])
        self.feet = CubicSpline(time,positions,axis=0,bc_type='clamped')
        self.foot_angles = CubicSpline(time,foot_rot,axis=0,bc_type='clamped')

        nominal_com = np.zeros((len(time),3))
        momentum = nominal_com.copy()
        momentum_matrix = np.zeros((3,m.nv))
        qpos = np.c_[pelvis,Rotation.from_euler('xyz',base).as_quat(scalar_first=True),qref]
        dq = np.zeros(m.nv)
        for i,q in enumerate(qpos):
            set_kinematics(m,d,q)
            nominal_com[i] = d.subtree_com[1]
            prev = max(i-1,0)
            after = min(i+1,len(time)-1)
            mj.mj_differentiatePos(m,dq,time[after]-time[prev],qpos[prev],qpos[after])
            mj.mj_angmomMat(m,d,momentum_matrix,1)
            momentum[i] = momentum_matrix @ dq

        mass = m.body_subtreemass[1]
        nominal_com[:,:2] += np.exp(-8.*time[:,None])*(initial_com[:2]-nominal_com[0,:2])
        hdot = CubicSpline(time,momentum,axis=0,bc_type='clamped')(time,1)
        z = nominal_com[:,2]
        vertical = np.clip(9.81+CubicSpline(time,z,bc_type='clamped')(time,2),6.,14.)
        offset = hdot[:,[1,0]]*np.array([1,-1])/((mass*vertical)[:,None])
        # Attenuate numerical acceleration near changes of motion phase.
        offset = .12*gaussian_filter1d(np.clip(offset,-.05,.05),2.5,axis=0)
        factor = np.clip(z,.55,.78)/vertical/.02**2
        n = len(time)
        band = np.zeros((3,n))
        band[0,1:] = -factor[:-1]
        band[1,:] = 1.+2.*factor
        band[2,:-1] = -factor[1:]
        band[1,[0,-1]] -= factor[[0,-1]]
        dual_band = np.zeros_like(band)
        dual_band[0,1:] = band[2,:-1]
        dual_band[1] = band[1]
        dual_band[2,:-1] = band[0,1:]
        caps = np.array([self.contact_limits(t) for t in time])
        # Account for partial pressure on the departing and arriving foot.
        load_upper = np.clip(caps*.83,0.,1.)
        sole_centers = positions[:,:,:2] + .035*np.stack((np.cos(foot_rot[:,:,2]),np.sin(foot_rot[:,:,2])),axis=-1)
        center_a = sole_centers[:,0]*load_upper[:,0,None] + sole_centers[:,1]*(1.-load_upper[:,0,None])
        center_b = sole_centers[:,1]*load_upper[:,1,None] + sole_centers[:,0]*(1.-load_upper[:,1,None])
        low = np.minimum(center_a,center_b) - [.043,.004]
        high = np.maximum(center_a,center_b) + [.040,.004]
        horizontal = nominal_com[:,:2].copy()
        for axis in range(2):
            target = horizontal[:,axis]
            terms = offset[:,axis]
            guess = (low[:,axis]+high[:,axis])*.5
            center_weight = .025 if axis==1 else .012

            def objective(zmp):
                center = solve_banded((1,1),band,zmp+terms,check_finite=False)
                error = center-target
                # Penalize abrupt pressure shifts to limit contact transients.
                diff = np.diff(zmp)
                cost = .5*error@error + .024*diff@diff + .5*center_weight*((zmp-guess)@(zmp-guess))
                grad = solve_banded((1,1),dual_band,error,check_finite=False)
                grad[:-1] -= .048*diff
                grad[1:] += .048*diff
                grad += center_weight*(zmp-guess)
                return cost,grad

            zmp = minimize(objective,guess,jac=True,method='L-BFGS-B',
                           bounds=list(zip(low[:,axis],high[:,axis])),
                           options=dict(maxiter=110,ftol=1.e-11,gtol=1.e-6)).x
            horizontal[:,axis] = solve_banded((1,1),band,zmp+terms,check_finite=False)
        self.horizontal = CubicSpline(time,horizontal,axis=0,bc_type='clamped')
        self.height = CubicSpline(time,pelvis[:,2],bc_type='clamped')
        self.base = CubicSpline(time,base,axis=0,bc_type='clamped')
        self.joints = CubicSpline(time,qref,axis=0,bc_type='clamped')

    def contact_limits(self,t):
        limits = np.ones(2)*1.65
        for i,swings in enumerate(self.swings):
            for lift,land in swings:
                if lift+.024 <= t < land-.008:
                    limits[i] = 0.
                    break
                if lift-.09 <= t < lift+.024:
                    limits[i] = 1.65*(1.-smoothstep((t-lift+.09)/.12))+.035
                    break
                if land-.008 <= t <= land+.10:
                    limits[i] = .06 + 1.59*smoothstep((t-land+.008)/.108)
                    break
        return limits
