"""One reset implementation shared by the arm driver and private scene preflight."""
import mujoco as mj


def reset_arm_state(model, data):
    if model.nkey:
        mj.mj_resetDataKeyframe(model, data, 0)
    else:
        mj.mj_resetData(model, data)
    mj.mj_forward(model, data)
