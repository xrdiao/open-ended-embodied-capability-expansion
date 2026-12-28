# Public ROS activation in the restricted program environment.
if [ -z "$CONDA_PREFIX" ] || [ ! -f "$CONDA_PREFIX/setup.sh" ]; then
    echo "Public ROS runtime unavailable" >&2
    return 1
fi
source "$CONDA_PREFIX/setup.sh" || return 1
export FRANKA_PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export ROS_ETC_DIR="$CONDA_PREFIX/etc/ros" AMENT_PREFIX_PATH="$CONDA_PREFIX"
export ROS_OS_OVERRIDE=conda:linux ROS_LOCALHOST_ONLY=1
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
export FRANKA_RENDER_BACKEND=egl OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
export MUJOCO_GL=egl PYOPENGL_PLATFORM=egl
