#!/usr/bin/env python3
"""Standalone MuJoCo storage-task environment for VLA/RUA baselines.

No ROS is used.  The Panda workstation kinematics, cameras, private item/lid
observer and evaluator are the same sysu storage-task assets.  A public action
is a normalized 7-D Cartesian delta + gripper at 20 Hz, expanded into five
10-ms native Cartesian steps so each substep respects the task's original
0.10 m / 0.25 rad local Cartesian limit.
"""
from pathlib import Path
import json
import math
import sys
import time

import numpy as np
import mujoco as mj

REPO = Path(__file__).resolve().parent.parent / 'inputs'
sys.path.insert(0, str(REPO / 'infrastructure'))
sys.path.insert(0, str(REPO / 'robots' / 'portfolio'))

from panda_observation import TidyObservation
from experiment_evaluation import storage_review
from arm_initialization import reset_arm_state


def qmul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return np.array([
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    ], dtype=float)


def axis_angle_quat(vec):
    vec = np.asarray(vec, dtype=float)
    angle = float(np.linalg.norm(vec))
    if angle < 1e-12:
        return np.array([1.0, 0.0, 0.0, 0.0])
    axis = vec / angle
    s = math.sin(angle / 2.0)
    return np.array([math.cos(angle / 2.0), *axis * s], dtype=float)


def quat_wxyz_to_xyzw(q):
    q = np.asarray(q, dtype=float)
    n = np.linalg.norm(q)
    if n > 0:
        q = q / n
    return np.array([q[1], q[2], q[3], q[0]], dtype=float)


def quat_to_axis_angle(q_wxyz):
    xyzw = quat_wxyz_to_xyzw(q_wxyz)
    w = float(np.clip(xyzw[3], -1.0, 1.0))
    den = math.sqrt(max(0.0, 1.0 - w * w))
    if den < 1e-12:
        return np.zeros(3, dtype=float)
    return xyzw[:3] * (2.0 * math.acos(w)) / den


class StorageObservation(TidyObservation):
    """TidyObservation with the lid hinge included in snapshots."""

    def __init__(self, m, d, record, meta):
        self.lid_cfg = meta.get('lid')
        if self.lid_cfg:
            self.lid_joint = m.joint(self.lid_cfg['joint']).id
            self.lid_qadr = int(m.jnt_qposadr[self.lid_joint])
            self.lid_vadr = int(m.jnt_dofadr[self.lid_joint])
        super().__init__(m, d, record, meta)
        self.finger_bodies = {m.body(name).id for name in ("left_finger", "right_finger")}
        self.grasp_heights = {name: 0.0 for name in self.ids}

    def sample(self):
        super().sample()
        targets = {body: set() for body in self.ids.values()}
        for contact in self.d.contact[:self.d.ncon]:
            if contact.dist > 0:
                continue
            left, right = (int(self.m.geom_bodyid[g]) for g in contact.geom)
            for finger, item in ((left, right), (right, left)):
                if finger in self.finger_bodies and item in targets:
                    targets[item].add(finger)
        for name, body in self.ids.items():
            if targets[body] == self.finger_bodies:
                elevation = float(self.d.xpos[body, 2]) - self.initial["items"][name]["center_m"][2]
                self.grasp_heights[name] = max(self.grasp_heights[name], elevation)

    def snapshot(self, support=None):
        out = super().snapshot(support)
        if self.lid_cfg:
            out['lid'] = {
                'angle_rad': float(self.d.qpos[self.lid_qadr]),
                'velocity_rad_s': float(self.d.qvel[self.lid_vadr]),
            }
        return out


class StorageEnv:
    LANGUAGE = '帮我把桌上的物品收好，并盖上收纳盒。'

    def __init__(self, model_path, evaluation_path, record_dir,
                 budget=36000, render_size=256, success_interval_s=1.0):
        self.model_path = Path(model_path)
        self.evaluation_path = Path(evaluation_path)
        self.record_dir = Path(record_dir)
        self.record_dir.mkdir(parents=True, exist_ok=True)
        self.meta = json.loads(self.evaluation_path.read_text())
        self.m = mj.MjModel.from_xml_path(str(self.model_path))
        self.d = mj.MjData(self.m)
        self.ik = mj.MjData(self.m)
        reset_arm_state(self.m, self.d)

        self.grip = [self.m.actuator('actuator8').id]
        self.arm = [i for i in range(self.m.nu) if i not in self.grip]
        self.arm_joints = self.m.actuator_trnid[self.arm, 0]
        self.qadr = self.m.jnt_qposadr[self.arm_joints]
        self.vadr = self.m.jnt_dofadr[self.arm_joints]
        self.ranges = self.m.actuator_ctrlrange[self.arm]
        self.scales = -self.m.actuator_biasprm[self.arm, 1] / self.m.actuator_gainprm[self.arm, 0]
        self.limits = self.m.actuator_forcerange[self.arm, 1]
        self.hand = self.m.body('hand')

        # Start in hold, like the original arm_server.
        self.target = self.d.ctrl.copy()
        self.target[self.arm] = np.clip(self.d.qpos[self.qadr] * self.scales, *self.ranges.T)
        gains = self.m.actuator_gainprm[self.grip, 0]
        bias = self.m.actuator_biasprm[self.grip, 1]
        self.target[self.grip] = np.clip(
            -bias * self.d.actuator_length[self.grip] / gains,
            *self.m.actuator_ctrlrange[self.grip].T,
        )
        self.d.ctrl[:] = self.target
        mj.mj_forward(self.m, self.d)

        self.budget = int(budget)
        self.steps = 0
        self.language = self.LANGUAGE
        self.render_size = int(render_size)
        self.renderer = mj.Renderer(self.m, height=self.render_size, width=self.render_size)
        self.obs = StorageObservation(self.m, self.d, self.record_dir, self.meta)
        self.obs.sample()
        self.monitor=None
        self.success = False
        self.last_success_check = -1e9
        self.success_interval_s = float(success_interval_s)
        self.rejected_actions = 0
        self.last_action_rejected = False
        self._images = None
        self.raw = {}
        self._refresh_images_and_raw()
        self.initial_image = {k: v.copy() for k, v in self._images.items()}

    # ------------------------------------------------------------------
    def _finger_qpos(self):
        ids = [self.m.joint(n).id for n in ('finger_joint1', 'finger_joint2')]
        return np.array([self.d.qpos[self.m.jnt_qposadr[i]] for i in ids], dtype=float)

    def state(self):
        pos = self.d.xpos[self.hand.id].astype(float)
        aa = quat_to_axis_angle(self.d.xquat[self.hand.id])
        fingers = self._finger_qpos()
        return np.concatenate((pos, aa, fingers)).astype(np.float32)

    def _render(self):
        images = {}
        for camera in ('overhead', 'oblique'):
            self.renderer.update_scene(self.d, camera=camera)
            images[camera] = np.ascontiguousarray(self.renderer.render(), dtype=np.uint8)
        return images

    def images(self):
        if self._images is None:
            self._refresh_images_and_raw()
        return {k: v.copy() for k, v in self._images.items()}

    def _refresh_images_and_raw(self):
        self._images = self._render()
        pos = self.d.xpos[self.hand.id].astype(float)
        hand_quat_wxyz = self.d.xquat[self.hand.id]
        self.raw = {
            'agentview_image': self._images['overhead'],
            'robot0_eye_in_hand_image': self._images['oblique'],
            'robot0_eef_pos': pos,
            'robot0_eef_quat': quat_wxyz_to_xyzw(hand_quat_wxyz),
            'robot0_gripper_qpos': self._finger_qpos(),
        }

    # ------------------------------------------------------------------
    def solve_ik(self, xyz, quaternion):
        m, ik = self.m, self.ik
        name = 'hand'
        frame = m.body(name)
        vadr = self.vadr
        qadr = self.qadr
        lower, upper = (self.ranges / self.scales[:, None]).T
        ik.qpos[:] = self.d.qpos
        mj.mj_forward(m, ik)
        current = ik.body(name)
        initial = current.xpos.copy()
        orientation = current.xmat.reshape(3, 3).copy()
        if quaternion is not None:
            desired_matrix = np.empty(9)
            mj.mju_quat2Mat(desired_matrix, quaternion)
            orientation = desired_matrix.reshape(3, 3)
            rotation = current.xmat.reshape(3, 3)
            cosine = np.clip((np.trace(rotation.T @ orientation) - 1.0) / 2.0, -1.0, 1.0)
            if np.arccos(cosine) > 0.25:
                raise ValueError('orientation change exceeds 0.25 rad local limit')
        if np.linalg.norm(xyz - initial) > 0.10:
            raise ValueError('Cartesian target exceeds 0.10 m local workspace')
        jacp, jacr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
        for _ in range(70):
            current = ik.body(name)
            rotation = current.xmat.reshape(3, 3)
            angular = 0.5 * np.cross(rotation.T, orientation.T).sum(axis=0)
            linear = xyz - current.xpos
            if np.linalg.norm(linear) < 0.0005 and np.linalg.norm(angular) < 0.001:
                return self.arm, ik.qpos[qadr] * self.scales
            mj.mj_jacBody(m, ik, jacp, jacr, frame.id)
            jac = np.vstack((jacp[:, vadr], jacr[:, vadr]))
            delta = jac.T @ np.linalg.solve(jac @ jac.T + 0.0004 * np.eye(6),
                                            np.concatenate((linear, angular)))
            ik.qpos[qadr] = np.clip(ik.qpos[qadr] + np.clip(delta, -0.07, 0.07), lower, upper)
            mj.mj_forward(m, ik)
        raise ValueError('Cartesian IK did not converge')

    def _cartesian_target(self, target_xyz, target_quat):
        mj.mj_forward(self.m, self.d)
        indexes, ctrl = self.solve_ik(target_xyz, target_quat)
        dofs = self.m.jnt_dofadr[self.m.actuator_trnid[indexes, 0]]
        load = self.d.qfrc_bias[dofs] - self.d.qfrc_passive[dofs]
        self.target[indexes] = np.clip(
            ctrl + load / self.m.actuator_gainprm[indexes, 0],
            *self.m.actuator_ctrlrange[indexes].T,
        )

    def _hold_target(self):
        self.target[self.arm] = np.clip(self.d.qpos[self.qadr] * self.scales, *self.ranges.T)
        gains = self.m.actuator_gainprm[self.grip, 0]
        bias = self.m.actuator_biasprm[self.grip, 1]
        self.target[self.grip] = np.clip(
            -bias * self.d.actuator_length[self.grip] / gains,
            *self.m.actuator_ctrlrange[self.grip].T,
        )

    def step(self, action, render=True):
        action = np.asarray(action, dtype=float)
        if action.shape != (7,) or not np.isfinite(action).all():
            raise ValueError('expected seven finite normalized action values')
        action = np.clip(action, -1.0, 1.0)
        grip_value = float((1.0 - action[6]) * 0.5 * 255.0)
        mj.mj_forward(self.m, self.d)
        p0 = self.d.xpos[self.hand.id].astype(float).copy()
        q0 = self.d.xquat[self.hand.id].astype(float).copy()
        dp = action[:3] * 0.05
        dr = action[3:6] * 0.5
        n = float(np.linalg.norm(dr))
        if n > 0.25:
            dr = dr * (0.25 / n)
        saved_qpos = self.d.qpos.copy()
        saved_qvel = self.d.qvel.copy()
        saved_act = self.d.act.copy() if hasattr(self.d, 'act') else None
        saved_time = float(self.d.time)
        saved_target = self.target.copy()
        if self.monitor:self.monitor.begin()
        self.last_action_rejected = False
        rejected_error = None
        try:
            # Expand the 20 Hz action over five 10 ms native Cartesian steps.
            # Targets interpolate from the pose at the start of the action, so the
            # arm sees a real position error and does not stall on tiny increments.
            for i in range(5):
                frac = (i + 1) / 5.0
                target_pos = p0 + dp * frac
                target_quat = qmul(axis_angle_quat(dr * frac), q0)
                self._cartesian_target(target_pos, target_quat)
                self.target[self.grip] = grip_value
                self.d.ctrl[:] = self.target
                for _ in range(5):
                    mj.mj_step(self.m, self.d)
                    if self.monitor:self.monitor.sample(self.m,self.d)
        except (ValueError, np.linalg.LinAlgError) as error:
            # The task's native controller rejects out-of-limit/unreachable local
            # Cartesian commands.  Restore the pre-action physics state, hold for
            # this 20 Hz control period, and let the fixed policy try again.  This
            # is a rejected method action, not an infrastructure failure.
            rejected_error = str(error)
            self.d.qpos[:] = saved_qpos
            self.d.qvel[:] = saved_qvel
            if saved_act is not None:
                self.d.act[:] = saved_act
            self.d.time = saved_time
            mj.mj_forward(self.m, self.d)
            self.target[:] = saved_target
            self._hold_target()
            self.d.ctrl[:] = self.target
            if self.monitor:self.monitor.begin()
            for _ in range(25):
                mj.mj_step(self.m, self.d)
                if self.monitor:self.monitor.sample(self.m,self.d)
            self.last_action_rejected = True
            self.rejected_actions += 1
            self.last_rejection = rejected_error
        mj.mj_forward(self.m, self.d)
        self.steps += 1
        if self.monitor:self.monitor.commit()
        self.obs.sample()
        if render:
            self._refresh_images_and_raw()
        self.maybe_check_success()
        return self.state()

    # ------------------------------------------------------------------
    def _contained_objects(self):
        m, d, meta = self.m, self.d, self.meta
        box = meta['containers'][0]
        yaw = float(box.get('yaw_rad', 0.0))
        c, s = np.cos(yaw), np.sin(yaw)
        W = np.array([[c, s, 0.0], [-s, c, 0.0], [0.0, 0.0, 1.0]])
        origin = np.array([*box['center'], 0.0])
        lo = np.array(box['center']) - np.array(box['inner_half_size'])
        hi = np.array(box['center']) + np.array(box['inner_half_size'])
        inside = {}
        for name, body in self.obs.ids.items():
            low, high = [], []
            for g in range(m.ngeom):
                if int(m.geom_bodyid[g]) != body or not (m.geom_contype[g] or m.geom_conaffinity[g]):
                    continue
                R = W @ d.geom_xmat[g].reshape(3, 3)
                size = m.geom_size[g]
                t = int(m.geom_type[g])
                pos = origin + W @ (d.geom_xpos[g] - origin)
                if t == int(mj.mjtGeom.mjGEOM_BOX):
                    e = np.abs(R) @ size
                elif t == int(mj.mjtGeom.mjGEOM_CYLINDER):
                    e = size[0] * np.sqrt(np.maximum(0, 1 - R[:, 2] ** 2)) + size[1] * np.abs(R[:, 2])
                else:
                    raise ValueError('unhandled item geometry ' + name)
                low.append(pos - e)
                high.append(pos + e)
            lower = np.min(low, axis=0)
            upper = np.max(high, axis=0)
            inside[name] = {
                'bounds_min_m': lower.tolist(),
                'bounds_max_m': upper.tolist(),
                'horizontal_margin_m': float(min(np.min(lower[:2] - lo), np.min(hi - upper[:2]))),
                'height_above_rim_m': float(upper[2] - box['wall_top_z']),
                'within_closed_volume_2mm_tolerance': bool(
                    np.all(lower[:2] >= lo - 0.002) and np.all(upper[:2] <= hi + 0.002)
                    and lower[2] >= box['bottom_top_z'] - 0.002
                    and upper[2] <= box['wall_top_z'] + 0.002
                ),
            }
        return inside

    def lid_evaluation(self):
        meta = self.meta
        lid = meta.get('lid')
        if not lid:
            return None
        samples = [r for r in self.obs.trace
                   if r['sim_s'] >= float(self.d.time) - float(lid['stable_window_s'])]
        final = self.obs.snapshot()
        samples = samples + [final]
        span = samples[-1]['sim_s'] - samples[0]['sim_s']
        lid_body = self.m.body(lid['body']).id
        lid_contact = 0
        for ct in self.d.contact[:self.d.ncon]:
            a, b = map(int, ct.geom)
            ab, bb = int(self.m.geom_bodyid[a]), int(self.m.geom_bodyid[b])
            if (ab in self.obs.arm and bb == lid_body) or (bb in self.obs.arm and ab == lid_body):
                lid_contact += 1
        max_angle = max(abs(row['lid']['angle_rad'] - float(lid['closed_angle_rad'])) for row in samples)
        max_speed = max(abs(row['lid']['velocity_rad_s']) for row in samples)
        return {
            'final_angle_rad': float(self.d.qpos[self.obs.lid_qadr]),
            'final_velocity_rad_s': float(self.d.qvel[self.obs.lid_vadr]),
            'stable_span_s': span,
            'max_abs_angle_rad_in_window': max_angle,
            'max_abs_velocity_rad_s_in_window': max_speed,
            'arm_lid_contacts_final': lid_contact,
            'closed_stable_after_release': bool(
                span >= float(lid['stable_window_s']) - 0.15
                and max_angle <= float(lid['closed_tolerance_rad'])
                and max_speed <= float(lid['stable_velocity_rad_s'])
                and lid_contact == 0
            ),
            'bounds_frame': {
                'origin_xy_m': meta['containers'][0]['center'],
                'yaw_rad': float(meta['containers'][0].get('yaw_rad', 0.0)),
                'convention': 'box-aligned axes rotated about container center, z unchanged',
            },
            'contained_objects': self._contained_objects(),
            'all_objects_within_closed_volume': all(
                v['within_closed_volume_2mm_tolerance'] for v in self._contained_objects().values()
            ),
        }

    def evaluate(self):
        final = self.obs.snapshot()
        record = {
            'evaluation_type': 'storage-current',
            'final': final,
            'lid_evaluation': self.lid_evaluation(),
        }
        review = storage_review(self.m, self.meta, record, self.obs.trace)
        return final, record, review

    def maybe_check_success(self):
        if self.d.time - self.last_success_check < self.success_interval_s:
            return self.success
        self.last_success_check = self.d.time
        try:
            _, _, review = self.evaluate()
            if review.get('task_status') == 'PASS':
                self.success = True
            elif review.get('task_status') == 'FAIL':
                self.success = False
        except Exception:
            # Keep the runner's error in its trace; an evaluator exception is
            # not silently turned into a task success/failure.
            raise
        return self.success

    def finalize(self):
        if self.monitor:self.monitor.finish(self)
        final, record, review = self.evaluate()
        result = {
            'task_status': review.get('task_status'),
            'semantic_evaluation_v2': review,
            'lid_evaluation': record.get('lid_evaluation'),
            'final': final,
            'grasp_lift': {
                'definition': 'simultaneous contact with both finger bodies at a sampled control step',
                'threshold_m': 0.034,
                'peak_elevation_m': self.obs.grasp_heights,
                'items': [name for name, height in self.obs.grasp_heights.items() if height >= 0.034],
            },
            'control_steps': self.steps,
            'sim_seconds': float(self.d.time),
            'model': str(self.model_path),
            'evaluation': str(self.evaluation_path),
        }
        (self.record_dir / 'storage_result.json').write_text(
            json.dumps(result, indent=2, ensure_ascii=False) + '\n')
        (self.record_dir / 'evaluation.json').write_text(
            json.dumps(record, indent=2, ensure_ascii=False) + '\n')
        (self.record_dir / 'private_trace.json').write_text(
            json.dumps(self.obs.trace, separators=(',', ':')) + '\n')
        return result

    def close(self):
        if getattr(self, 'renderer', None) is not None:
            self.renderer.close()
            self.renderer = None

