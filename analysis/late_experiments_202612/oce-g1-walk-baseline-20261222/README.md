# G1 walking service on the eight held-out staircases

This is a retrospective baseline, carried out after the main study and archived separately on 2026-12-22. No new agent session was opened. The original programs, scores, and the 27-session comparison in Table I are unchanged.

## Protocol

The two callers are the first two archived public practice programs in GH3. Both predate the held-out evaluation. They use the supplied G1 velocity service, correct heading and lateral drift, and request a stop on reaching the landing. They supply no direct joint torques or new locomotion policy. They do not read the stair profile. The only source change between them is the command line that sets the forward speed and its corresponding lateral correction. No baseline was tuned or selected on the eight cases. These are two specific uses of the service, not an exhaustive search over velocity commands.

The original scorer and environment were copied from oce-supp-run-1221d. The two programs were evaluated separately using the same eight stairs (indices 1 to 8), 180 s limit, platform position, one-second hold and safety checks as in the main evaluation. The original metadata and initial observations were checked for every case. The common program exit rules, including a 20 s cutoff and a low-height exit, were left intact. Neither the 20 s cutoff nor the evaluation time limit was reached. The initial profiles, settings and hashes were frozen before the runs. A program passes only if it succeeds on all eight cases.

## Results

| Forward command (m/s) | Successful cases | Observed outcome |
| --- | --- | --- |
| 0.65 | 0/8 | In all eight cases the caller exited at 3.14 s when base height fell below 0.43 m. The safety monitor had not raised a flag, but the robot was short of the goal. |
| 1.00 | 0/8 | Nonfoot contact in all eight cases after 2.40 to 2.42 s. |

Neither caller reached x = 3.4 m in any case. The two results do not exclude a different strategy using the same service. The two sets of runs share the same staircases and should not be treated as independent replications of solution development. The GH3 comparison using the separately obtained unitree_rl_lab flat policy during development is distinct from these retrospective checks of the built-in service.

## Files

- design.json records the protocol. inputs.json identifies the frozen files. environment.json describes the simulator environment.
- evidence/GH3/{01,02}/solve.py are byte-identical copies of the two callers. The empty extra directories are intentional. The control subprocess has the same network isolation as in the main study.
- formal/cases.csv and formal/summary.json give the outcomes. Each speed and case directory includes the program, metadata, raw trace, positions, standard error and result.
- reference/ contains the original metadata and initial observations. The evaluator, assets and private inputs remain here for local verification. Keep these files outside the paper source package.
- To verify the archive, run sha256sum -c SHA256SUMS from this folder. Reproduction, if separately requested, uses ../oce-supp-run-1221d/.venv/bin/python -B run.py with a fresh output directory as its final argument. Existing runs are never overwritten.

