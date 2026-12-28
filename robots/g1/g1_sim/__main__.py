import argparse
import signal
from pathlib import Path
from threading import Event
import time

from .dds import DdsBridge, initialize
from .plant import HANDS, MODEL, Plant


def main():
    parser = argparse.ArgumentParser(description="Unitree G1 neutral simulation")
    parser.add_argument("--domain", type=int, required=True, help="isolated loopback SDK2 domain")
    parser.add_argument("--hands", action="store_true")
    parser.add_argument("--seconds", type=float, default=60)
    parser.add_argument("--ros", action="store_true")
    parser.add_argument("--private-condition", type=Path)
    parser.add_argument("--motion-source", type=Path)
    args = parser.parse_args()
    if bool(args.private_condition) != bool(args.motion_source):
        parser.error("--private-condition and --motion-source must be supplied together")
    if not 0 < args.seconds <= 1800:
        parser.error("--seconds must be between 0 and 1800 simulation seconds")
    initialize(args.domain)
    model = HANDS if args.hands else MODEL
    if args.private_condition:
        model = args.private_condition / "model.xml"
    plant = Plant(model, hands=args.hands)
    follow = None
    if args.private_condition:
        from follow.runtime import FollowRun
        follow = FollowRun(plant, args.private_condition, args.motion_source)
    dds = DdsBridge(plant)
    ros = None
    if args.ros:
        from .ros import RosBridge
        ros = RosBridge(plant)
    stopped = Event()
    signal.signal(signal.SIGTERM, lambda *_: stopped.set())
    signal.signal(signal.SIGINT, lambda *_: stopped.set())
    wall = time.monotonic()
    error = False
    try:
        while not stopped.is_set() and plant.d.time < args.seconds:
            with dds.lock:
                if ros:
                    ros.poll()
                if follow:
                    follow.before_step(plant)
                plant.step()
                if follow:
                    follow.after_step(plant)
                dds.publish()
                if ros:
                    ros.publish()
            wall = max(wall + plant.m.opt.timestep, time.monotonic() - 0.05)
            time.sleep(max(0, wall - time.monotonic()))
    except KeyboardInterrupt:
        pass
    except Exception:
        error = True
        raise
    finally:
        if follow:
            follow.finish(plant, error)
        if ros:
            ros.close()


if __name__ == "__main__":
    main()
