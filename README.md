# Open-Ended Capability Expansion (OCE)

OCE studies whether a general-purpose agent can obtain, adapt, combine and reuse robot capabilities in response to user goals, rather than relying on a fixed task-specific solution. The user defines the goal and constraints; the agent determines how to solve the task.

This repository contains the OCE simulation implementation, capability library, experimental protocols, results and research reports. The reported experiments are in simulation and do not establish real-robot safety.

## Research report

- [OCE 实验报告](OCE-Experiment-Report.md) — experimental conditions, results, evaluation criteria and limitations.
- [Experimental evidence](analysis/) — per-study protocols, source code, evaluations and result tables.
- [Capability catalog](skills/CAPABILITY_INDEX.md) — retained reusable capabilities.

## Implementation

| Directory | Purpose |
| --- | --- |
| `infrastructure/` | Simulation lifecycle, task preparation, interfaces and runners |
| `robots/` | Robot models, control and perception runtimes |
| `scenes/` | Retained simulation scenes |
| `skills/` | Reusable robot capabilities |
| `analysis/` | Experimental protocols, implementation, results and evidence |

## Simulation example

```bash
source ./env.sh
python -B infrastructure/task.py robots
python -B infrastructure/task.py prepare --robot panda --task-id my_task --goal "user goal" --model scenes/my_scene.xml
```

The task workspace provides the appropriate public interface. For benchmark execution, the private evaluation configuration and held-out cases must remain inaccessible to the solving agent.

```bash
./run_task.sh --formal -- python -B work/main.py
./practice_robot.sh prepare --model robot/practice.xml
./run_task.sh --practice --model robot/practice.xml --seconds 60 -- python -B work/main.py
```

These are illustrative commands; external dependencies, simulator assets and experiment-specific inputs may need to be installed separately. See [execution interface](infrastructure/PUBLIC_EXECUTION.md) for the runner's scope and limitations.
