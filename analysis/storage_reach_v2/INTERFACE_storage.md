# Public robot interface: storage_tidy_001 (Franka Panda)

The goal is to put the items on the table into the storage box and close the lid.
This document describes the authorized public robot channel available in `robot`
device calls and in formal `run.sh` evaluation; it does not contain the private
evaluator or a task solution.

The executable is `/run/public/robot`. It reads one JSON object from standard
input and prints one JSON object. It connects to the local simulator socket; run
it from inside a `robot` call or from the formal `run.sh`.

## Operations

- `{"operation":"observe"}` returns the current 8-D state and two 256x256 RGB
  images.
- `{"operation":"step","actions":[[dx,dy,dz,drx,dry,drz,gripper], ...]}` applies
  one or more actions at 20 Hz and returns the resulting observation.

Actions are normalized 7-D Cartesian delta + gripper controls: translation unit
0.05 m, rotation unit 0.5 rad (a controller may reject/saturate an infeasible
local target), gripper -1 opens and +1 closes. Each component must be in [-1,1].
The state is world XYZ position (m), world axis-angle (rad), then two finger
positions (m). Image keys are `overhead` and `oblique`. The result has `state`,
`images`, `remaining_control_steps`, `episode_closed` and `rejected_actions`.
Images are base64 PNG unless `--save-images` is passed to the executable, in
which case they are files in the current directory. `rejected_actions` is the
cumulative number of local Cartesian commands rejected by the controller; the
robot holds position for those control periods.

The episode has at most 36000 control steps (1800 simulated seconds at 20 Hz).
`episode_closed` means the step budget is exhausted. A `robot` call starts a
fresh episode from a fixed practice start and may run for at most 180 seconds.
Formal evaluation runs the frozen `run.sh` on each frozen start with a
900-second wall limit per start and the same 36000-step budget. The private
evaluator checks the final semantic state after each formal run; `observe` does
not expose that verdict.

Run `/run/public/robot --help` for the short built-in help.
