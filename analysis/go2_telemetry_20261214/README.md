# Go2 full-rate supervisor telemetry

The observer now retains every sampled joint position/velocity, generalized actuator torque, actuator force, and every contact pair with time, geom IDs, distance, local six-axis contact wrench and contact frame. `run_go2_follow.py` writes `full_telemetry.npz` next to `sdk_receipt.json`; the Agent-visible DDS topics, commands, task evaluation and thresholds are unchanged.

Smoke test: `smoke_test.py`; result `smoke-test-result.json`. It loads the local public model, performs one `mj_forward`, and samples once. It does not call `mj_step`, start DDS/ROS, or send motion commands.
