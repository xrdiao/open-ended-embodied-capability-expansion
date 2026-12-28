---
name: observed-support-arm-path
description: Plan a joint-space arm approach from measured joints, public geometry and an observed support surface using OMPL RRT-Connect.
---

# Observed-support arm approach path

Use the published robot model, observed whole-body positions and a fresh, source-aligned support point cloud. The upper layer chooses a goal and solves inverse kinematics. Supply the resulting candidate and an arm geometry adapter. The planner requires OMPL 2.0.1 and NumPy.

```python
from ompl_arm import safe_joint_path

path = safe_joint_path(
    arm_geometry, observed_joints, candidate_joints,
    observed_base_translation, observed_base_rotation,
    observed_table_height, observed_table_surface,
)
```

The adapter exposes the controlled arm indices in the named actuator ordering, joint limits, self_clear(q), and support_clear(q, base_translation, base_rotation, points, height). It checks the active arm and hand geometry against the full robot and transforms non-hand geometry to the same frame as the observed support. Keep finger configuration and other fixed joints identical during validation and transit. If a finger needs to move, validate the new complete configuration and the motion that changes it.

The returned path is an exact planning solution under the supplied geometry predicates, or None if no such path is found in the local planning budget. Before and during execution, verify clearance using current measurements and enforce rate and tracking limits. The path contains configurations and no timing. The planner has no knowledge of world geometry outside the supplied observations and cannot certify safety or a completed grasp.

Source is OMPL 2.0.1, RRT-Connect. The validated wheel identity is recorded in the sanitized evidence. Use local package installation following the active task's dependency boundary. The adapter was checked against public Unitree G1 kinematics and a replay of RGB-D support measurements. A scene-independent complete manipulation ability is unverified.

## Staged finger preshape

Call `transit_with_staged_preshape` from `staged_preshape.py` when opening the fingers near the starting posture would interfere with the body. Supply an arm endpoint computed for the approach, measured named positions, finger indices and their desired targets, and the same observed support geometry. The geometry adapter exposes `segment(start, end, root, rotation, plane, surface)` to validate interpolated configurations. Optional arm-only escape seeds propose intermediate configurations and undergo the same validation.

The returned configurations retain the measured finger pose through the arm transit. The final configuration changes the fingers at the approach pose after a separate collision check. Follow the configurations in order and recheck sensor freshness, support, tracking and swept clearance before execution. No result means the planner did not establish a usable sequence for the current observations. The offline check demonstrates the staging contract. It does not establish successful contact, lift, or transport.
