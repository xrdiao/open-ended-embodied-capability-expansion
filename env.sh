# Source this file from bash; no system ROS is required.
source "$HOME/miniforge3/etc/profile.d/conda.sh" || return 1
conda activate franka_ros || return 1
export FRANKA_PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export FRANKA_OSMESA_LIBDIR="$FRANKA_PROJECT_ROOT/infrastructure/render_libs/usr/lib/x86_64-linux-gnu"
export FRANKA_RENDER_BACKEND="${FRANKA_RENDER_BACKEND:-osmesa}"
case "$FRANKA_RENDER_BACKEND" in
  osmesa)
    export LD_LIBRARY_PATH="$FRANKA_OSMESA_LIBDIR${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
    export MUJOCO_GL=osmesa PYOPENGL_PLATFORM=osmesa
    export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe LP_NUM_THREADS=2
    ;;
  egl)
    export MUJOCO_GL=egl PYOPENGL_PLATFORM=egl
    unset LIBGL_ALWAYS_SOFTWARE GALLIUM_DRIVER LP_NUM_THREADS MESA_SHADER_CACHE_DISABLE
    # A shell may previously have sourced this file with the OSMesa backend.
    # Remove only our OSMesa library directory, preserving all other entries.
    _franka_remove_osmesa_path() {
      [[ ${LD_LIBRARY_PATH+x} ]] || return 0
      local remaining="$LD_LIBRARY_PATH" entry cleaned="" separator="" kept=0
      while :; do
        entry="${remaining%%:*}"
        if [[ "${entry%/}" != "${FRANKA_OSMESA_LIBDIR%/}" ]]; then
          cleaned+="$separator$entry"
          separator=:
          kept=1
        fi
        [[ "$remaining" == *:* ]] || break
        remaining="${remaining#*:}"
      done
      if [[ "$kept" == 1 ]]; then
        export LD_LIBRARY_PATH="$cleaned"
      else
        unset LD_LIBRARY_PATH
      fi
    }
    _franka_remove_osmesa_path
    unset -f _franka_remove_osmesa_path
    ;;
  *)
    printf 'Unsupported FRANKA_RENDER_BACKEND: %s\n' "$FRANKA_RENDER_BACKEND" >&2
    return 1
    ;;
esac
export ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export OPENBLAS_NUM_THREADS=1

