"""Constrained G1 wrist IK in the observed desk frame."""
import mujoco as mj
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation


class GuardedWrist:
    def __init__(self, body, side, desk, edge, spans):
        self.b = body
        self.side = side
        self.desk = desk
        self.edge = edge
        self.spans = spans
        self.sign = -1 if side == 'right' else 1
        self.ids = np.arange(15, 22) if side == 'left' else np.arange(22, 29)
        self.vel = body.v[self.ids]
        self.link = body.model.body(side+'_wrist_yaw_link').id
        self.elbow = body.model.body(side+'_elbow_link').id
        self.fore = body.model.body(side+'_wrist_roll_link').id
        self.meshes = []
        for i in range(body.model.ngeom):
            geom = body.model.geom(i)
            name = body.model.body(geom.bodyid[0]).name
            if (name.startswith(side+'_') and any(k in name for k in ('elbow', 'wrist'))
                    and geom.contype[0] and geom.dataid[0] >= 0):
                mesh = body.model.mesh(geom.dataid[0])
                vertices = body.model.mesh_vert[mesh.vertadr[0]:mesh.vertadr[0]+mesh.vertnum[0]]
                self.meshes.append((i, vertices))
                if geom.bodyid[0] == self.link:
                    self.surface = Rotation.from_quat(geom.quat[[1,2,3,0]]).apply(vertices)+geom.pos
        self.bounds = body.limits[self.ids].T.copy()
        self.bounds[:, 1] = [-1.45, .12] if self.sign < 0 else [-.12, 1.45]
        self.bounds[:, 2] = [-1.5, 1.5]

    def pose(self, q, p, r):
        self.b.fk(q, p, r)
        link = self.b.d.body(self.link)
        return link.xpos.copy(), Rotation.from_matrix(link.xmat.reshape(3, 3))

    def clearance(self, q, p, r):
        self.pose(q,p,r)
        d = self.b.d
        arm_points = [vertices @ d.geom(i).xmat.reshape(3,3).T + d.geom(i).xpos
                      for i, vertices in self.meshes]
        over = np.concatenate(arm_points)
        mask = ((over[:,0] >= self.edge-.010) & (over[:,1] > self.spans[0]-.02)
                & (over[:,1] < self.spans[1]+.02))
        desk = min(over[mask,2],default=self.desk+.25)-self.desk
        coll = min((c.dist for c in d.contact
                    if any(self.b.model.body(self.b.model.geom(i).bodyid[0]).name.startswith(self.side+'_')
                           and any(k in self.b.model.body(self.b.model.geom(i).bodyid[0]).name
                                   for k in ('shoulder','elbow','wrist')) for i in c.geom)), default=.1)
        return min(desk, coll+.004)

    def solve(self, q, p, r, goal, orientation, reference, search=False):
        b = self.b
        arm = self.ids
        trial = q.copy()
        weight = .038
        anchor = .014 if search else .009
        elbow_clear = self.desk+.052
        fore_clear = self.desk+.040
        edge = self.edge-.055
        sign = self.sign

        def constraint(link, clear):
            point = b.d.body(link).xpos
            a = np.clip((point[0]-edge)/.034, 0, 1)
            margin = max(0, clear-point[2])
            return a*margin, a, margin

        def residual(a):
            trial[arm] = a
            point, rr = self.pose(trial, p, r)
            qe = (-.11-sign*a[1])
            return np.r_[point-goal, weight*(rr*orientation.inv()).as_rotvec(),
                         anchor*(a-reference), .25*max(qe,0.),
                         constraint(self.elbow,elbow_clear)[0], constraint(self.fore,fore_clear)[0]]

        def jacobian(a):
            mj.mj_jacBody(b.model,b.d,b.jacp,b.jacr,self.link)
            upper = np.vstack((b.jacp[:,self.vel],weight*b.jacr[:,self.vel],anchor*np.eye(7)))
            shoulder = np.zeros(7)
            if -.11-sign*a[1] > 0:
                shoulder[1] = -.25*sign
            rows = [shoulder]
            for link, clear in ((self.elbow,elbow_clear),(self.fore,fore_clear)):
                _, mix, margin = constraint(link,clear)
                mj.mj_jacBody(b.model,b.d,b.jacp,b.jacr,link)
                row = b.jacp[0,self.vel]*(margin/.034) if 0 < mix < 1 else np.zeros(7)
                if margin > 0:
                    row = row-mix*b.jacp[2,self.vel]
                rows.append(row)
            return np.vstack([upper,*rows])

        seeds = [reference]
        if search:
            seeds += [np.array([-.25, sign*.84, -sign*.66, -1.04, -sign*.85, .43, sign*1.25]),
                      np.array([-.78, sign*.82, -sign*.68, -.48, -sign*.95, .44, sign*.82]),
                      np.array([-1.14, sign*.44, -sign*.47, .28, -sign*.43, .49, sign*.47])]
        best = None
        for seed in seeds:
            start = np.clip(seed,self.bounds[0]+.00001,self.bounds[1]-.00001)
            out = least_squares(residual,start,jac=jacobian,bounds=self.bounds,
                                max_nfev=32 if search else 7, ftol=1e-4, xtol=2e-4)
            trial[arm] = out.x
            point, rot = self.pose(trial,p,r)
            error = np.linalg.norm(point-goal)
            clear = self.clearance(trial,p,r) if search else .005
            score = error + .028*np.linalg.norm((rot*orientation.inv()).as_rotvec())
            score += .013*np.linalg.norm(out.x-reference)+2.5*max(0,.005-clear)
            if best is None or score < best[0]:
                best = (score,out.x,error,clear)
        return best[1:]
