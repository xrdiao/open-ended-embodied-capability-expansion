"""Compose a public robot scene with a separate neutral MJCF overlay."""
import argparse
from pathlib import Path

import mujoco as mj


def absolute_assets(spec, source):
    for items, directory in ((spec.meshes, spec.meshdir), (spec.textures, spec.texturedir)):
        for asset in items:
            if asset.file:
                asset.file = str((source.parent / directory / asset.file).resolve())
    spec.meshdir = ''
    spec.texturedir = ''


def main():
    p = argparse.ArgumentParser()
    p.add_argument('robot_scene', type=Path)
    p.add_argument('overlay', type=Path)
    p.add_argument('output', type=Path)
    args = p.parse_args()
    robot = mj.MjSpec.from_file(str(args.robot_scene.resolve()))
    overlay = mj.MjSpec.from_file(str(args.overlay.resolve()))
    absolute_assets(robot, args.robot_scene.resolve())
    absolute_assets(overlay, args.overlay.resolve())
    robot.attach(overlay, prefix='overlay_', frame=robot.worldbody.add_frame())
    robot.compile()
    args.output.write_text(robot.to_xml())


if __name__ == '__main__':
    main()
