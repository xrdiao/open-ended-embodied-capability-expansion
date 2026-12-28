"""Bind the public Go2 inspection to this workspace and its current run."""
from argparse import ArgumentParser
from pathlib import Path
import re
import signal

import numpy as np

import main_flow


def inspection_class(separate, separate_target):
    class TrackedInspection(main_flow.GuardedInspection):
        def track(self, state, delta, desired_heading):
            if not separate or (separate_target and self.target_key != separate_target):
                return super().track(state, delta, desired_heading)
            distance = np.linalg.norm(delta)
            if distance < .12:
                return np.zeros(3)
            angle = main_flow.heading_error(delta, state["rot"])
            turning = abs(angle) > (.14 if self.last_tracking_turn else .29)
            self.last_tracking_turn = turning
            if turning:
                if self.rotation_clear(state):
                    return np.array([0., 0., np.copysign(.55, angle)])
                return np.zeros(3)
            return np.array([min(.28, max(.225, .34*distance)), 0., 0.])

        def practice_command(self, state):
            if self.course != "alignment":
                return super().practice_command(state)
            stamp = state["stamp_ns"]
            yaw = np.arctan2(state["rot"][1, 0], state["rot"][0, 0])
            position = state["pos"][:2]
            if self.origin is None:
                self.origin = position.copy()
                self.heading = yaw
                bearing = yaw - .40
                self.course_goal = self.origin + .78*np.array([np.cos(bearing), np.sin(bearing)])
                self.event("course_start", course=self.course, separate_tracking=separate)
            delta = self.course_goal - position
            remaining = np.linalg.norm(delta)
            travel = np.linalg.norm(position - self.origin)
            turn = abs(np.arctan2(np.sin(yaw-self.heading), np.cos(yaw-self.heading)))
            self.travel = max(self.travel, float(travel))
            self.turn = max(self.turn, float(turn))
            if remaining > .18 and not self.course_latched:
                self.phase = "course_alignment"
                return self.track(state, delta, main_flow.heading_error(delta, state["rot"]))
            self.course_latched = True
            self.phase = "course_dwell"
            quiet = (remaining <= .20 and np.linalg.norm(state["v"][:2]) < .09
                     and np.linalg.norm(state["omega"]) < .33
                     and state["odom"].loaded.sum() >= (4 if separate else 3))
            if not quiet:
                self.steady_since = None
            elif self.steady_since is None:
                self.steady_since = stamp
            elif stamp-self.steady_since >= (1_300_000_000 if separate else 650_000_000):
                self.done = True
                self.event("course_arrival", displacement_m=float(travel), yaw_change_rad=float(turn),
                           remaining_m=float(remaining), supporting_feet=int(state["odom"].loaded.sum()))
            return np.zeros(3)

    return TrackedInspection


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("run", help="Current run from the driver receipt")
    parser.add_argument("--course", choices=("stance", "translation-turn", "alignment"))
    parser.add_argument("--tracking", choices=("existing", "separate"), default="existing")
    parser.add_argument("--separate-target", choices=main_flow.COLORS)
    parser.add_argument("--first-target", choices=main_flow.COLORS)
    parser.add_argument("--seconds", type=float, default=100.0)
    parser.add_argument("--wall", type=float, default=245.0)
    args = parser.parse_args()
    if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_.-]*", args.run):
        parser.error("Invalid driver run identifier")
    if args.separate_target and (args.tracking != "separate" or args.course):
        parser.error("Target-specific tracking requires a formal inspection with separate tracking")
    if args.seconds <= 0 or args.wall <= 0:
        parser.error("Execution limits must be positive")

    def interrupt(signum, _frame):
        raise KeyboardInterrupt(f"signal {signum}")

    signal.signal(signal.SIGTERM, interrupt)
    main_flow.TASK = Path.cwd().name
    args.evidence = Path("evidence") / args.run
    if args.tracking == "separate" or args.course == "alignment":
        main_flow.GuardedInspection = inspection_class(args.tracking == "separate", args.separate_target)
    main_flow.run(args)


if __name__ == "__main__":
    main()
