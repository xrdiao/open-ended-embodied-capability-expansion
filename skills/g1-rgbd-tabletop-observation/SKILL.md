---
name: g1-rgbd-tabletop-observation
description: Use onboard Unitree G1 RGB-D and named feedback to localize color-distinct tabletop objects and their visible support plane.
---

# G1 RGB-D tabletop observation

Pass the authorized workspace and current public robot-skill-runtime G1Session to G1RgbdObservation. The adapter uses only public camera intrinsics, public MJCF forward kinematics and source-paired state. It subscribes to the front camera by default. Call subscribe to add a published down or wrist camera when needed. Close the adapter when leaving the session.

```python
from g1_rgbd_observation import G1RgbdObservation, fit_cylinder

vision = G1RgbdObservation(workspace, session)
try:
    frame = vision.frame("front_rgbd")
    item = vision.detect(frame, "red") if frame else None
    if item:
        cloud, center, pixels = item
        support = vision.tabletop(frame, center[:2], float(center[2]))
        geometry = fit_cylinder(cloud, support[0]) if support else None
finally:
    vision.close()
```

The caller should wait on fresh feedback during initialization, use a nearby observed association if several objects share the hue, and check source freshness for each frame. Red and blue are supported by ratio thresholds. The caller selects the camera, target color and association limit based on the task. Neither localization nor a fitted cylinder implies a reachable grasp, successful contact or a collision-free path.

Dependencies are the published G1 model, robot-skill-runtime G1Session, NumPy, SciPy, MuJoCo and the standard ROS Humble image and camera topics. Public FK updates the camera pose after writing named joints. Keep detections in the current session frame. Occlusion, sparse depth, similar colors, incomplete table views and contact-odometry drift can make estimates ambiguous. The table-plane estimate assumes a locally horizontal support. The fit assumes a visible top on an approximately vertical cylinder and offers no object axis-spin observation.

Code and evidence originate from the G1 mobile manipulation validation in simulation. The evidence records the sensor-layer result and excludes instance geometry, coordinates, paths and timing.
