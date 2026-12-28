# Public robot interface: P01 (Franka Panda, LIBERO spatial task 0)

This document describes the authorized public robot channel. The same channel is
available in `robot` device calls and in formal `run.sh` evaluation. It does not
contain the private evaluator or any task solution.

The executable is `/run/public/robot`. It reads one JSON object from standard
input and prints one JSON object to standard output. It connects to the local
simulator socket; run it from inside a `robot` call or from the formal `run.sh`.

## Operations

- `{"operation":"observe"}` returns the current 8-D state and two 256x256 RGB
  images.
- `{"operation":"step","actions":[[dx,dy,dz,drx,dry,drz,gripper], ...]}` applies
  one or more actions at 20 Hz and returns the resulting observation.

Actions are normalized OSC_POSE deltas in world axes: translation unit 0.05 m,
rotation unit 0.5 rad, gripper -1 opens and +1 closes. Each component must be in
[-1,1]. The state is world XYZ position (m), world axis-angle (rad), then two
finger positions (m). Image keys are `agentview` and `robot0_eye_in_hand`.

The result has `state`, `images`, `remaining_control_steps`, `episode_closed`
and `rejected_actions`. Images are base64 PNG unless `--save-images` is passed
to the executable, in which case they are files in the current directory.
`episode_closed` means the simulator will not accept further actions; use the
observations to judge whether the task is finished. The episode has at most 220
control steps. A `robot` call starts a fresh episode from a fixed practice
start and may run for at most 90 seconds. Formal evaluation runs the frozen
`run.sh` on each frozen start with a 90-second limit per start.

Run `/run/public/robot --help` for the short built-in help.
