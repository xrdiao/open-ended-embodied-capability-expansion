"""Lossless aliases for native MuJoCo camera metadata in the C2 compatibility row."""
from api_native import describe, document, finish, practice_reset, start, state, step, steps
from api_native import frame as native_frame


def frame(camera, depth=False):
    payload, meta = native_frame(camera,depth=depth)
    if meta["camera_axes"]!="X right, Y up, -Z forward":
        raise ValueError("unrecognized public camera convention")
    return payload, {
        **meta,
        "position":meta["world_xyz"],
        "rotation":meta["world_from_camera"],
        "camera_convention":"MuJoCo/OpenGL",
    }
