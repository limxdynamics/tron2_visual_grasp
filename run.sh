#!/usr/bin/env bash
# Launcher for the TRON2 missions: sets up the Python environment,
# then dispatches to a script under scripts/.
set -euo pipefail

PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# The mission runs in the conda 'tron2_visual_grasp' environment (deps in environment.yml),
# never the conda base env. Override with TRON2_PYTHON (legacy alias REBOT_PYTHON) to use
# another interpreter, or CONDA_BASE when conda is not initialized in this shell
# (default ~/miniconda3). Existing 'pickpicktron2' envs are still recognized as a legacy fallback.
CONDA_BASE="${CONDA_BASE:-${CONDA_EXE:+${CONDA_EXE%/bin/conda}}}"
ENV_NAME="tron2_visual_grasp"
LEGACY_ENV_NAME="pickpicktron2"
ENV_ROOT="${CONDA_BASE:-${HOME}/miniconda3}/envs"
TRON2_ENV_PYTHON="${ENV_ROOT}/${ENV_NAME}/bin/python"
LEGACY_ENV_PYTHON="${ENV_ROOT}/${LEGACY_ENV_NAME}/bin/python"
TRON2_ENV_ACTIVATE=0
PYTHON_OVERRIDE="${TRON2_PYTHON:-${REBOT_PYTHON:-}}"
if [[ -n "${PYTHON_OVERRIDE}" ]]; then
    PYTHON="${PYTHON_OVERRIDE}"
elif [[ -x "${TRON2_ENV_PYTHON}" ]]; then
    PYTHON="${TRON2_ENV_PYTHON}"
    TRON2_ENV_ACTIVATE=1
elif [[ -x "${LEGACY_ENV_PYTHON}" ]]; then
    PYTHON="${LEGACY_ENV_PYTHON}"
    TRON2_ENV_ACTIVATE=1
    echo "[run.sh] NOTE: using legacy conda env '${LEGACY_ENV_NAME}'; recreate it as '${ENV_NAME}' when convenient." >&2
else
    PYTHON="/usr/bin/python3"
    echo "[run.sh] WARNING: conda env '${ENV_NAME}' not found at ${TRON2_ENV_PYTHON}." >&2
    echo "[run.sh]          Falling back to /usr/bin/python3, which is unlikely to" >&2
    echo "[run.sh]          carry the project dependencies. Build it first:" >&2
    echo "[run.sh]            conda env create -f environment.yml" >&2
fi

usage() {
    cat <<'EOF'
Usage: ./run.sh <command> [options...]

Commands:
  grasp      Full mission: approach, squat, then D405 grasp
  demo       Hardware-free demo: simulated TRON2 and wrist camera (--sim)
  route-status  Read-only ROS 2 navigation diagnostics; --seconds N also listens to live topics
  route      Web route + pickup over ROS 2 navigation; --offline previews only, --allow-motion permits confirmation
  route-start  One-command preflight + web startup; --check inspects only
  nav-map    Navigation map catalog: list | add <map> | check <map>
  dry-run    Perception only, never drives the robot
  vision     Camera-only web preview for exposure/white balance; no robot connection
  calib      Automatic eye-in-hand calibration capture and solve
  detect     Object detection preview
  home       Move the arm to a resting pose, then exit
  pose       Print the arm joints and TCP pose, read-only
  shell      Run any other file with the project environment

All extra options are passed straight through to the underlying script.

Examples:
  ./run.sh demo              # then open http://localhost:8888/
  ./run.sh dry-run
  ./run.sh vision
  ./run.sh route --offline
  ./run.sh grasp --grasp-timeout 30
  ./run.sh home --pose ready
  ./run.sh pose --watch
EOF
}

if [[ $# -eq 0 || "${1}" == "-h" || "${1}" == "--help" ]]; then
    usage
    exit 0
fi

command="$1"
shift

declare -a args=()
case "${command}" in
    grasp)    script="scripts/squat_grasp.py" ;;
    demo)     script="scripts/squat_grasp.py"; args+=(--sim) ;;
    route-status) script="scripts/nav_status.py" ;;
    route)    script="scripts/route_and_clean.py" ;;
    route-start) script="scripts/route_start.py" ;;
    nav-map)  script="scripts/nav_map.py" ;;
    dry-run)  script="scripts/squat_grasp.py"; args+=(--dry-run) ;;
    vision)   script="scripts/vision_preview.py" ;;
    calib)    script="scripts/collect_handeye_eih.py" ;;
    detect)   script="scripts/object_detection.py" ;;
    home)     script="scripts/home_arm.py" ;;
    pose)     script="scripts/arm_state.py" ;;
    shell)
        if [[ $# -eq 0 ]]; then
            echo "run.sh: 'shell' needs a script path" >&2
            exit 2
        fi
        script="$1"
        shift
        ;;
    *)
        echo "run.sh: unknown command '${command}'" >&2
        echo >&2
        usage >&2
        exit 2
        ;;
esac

if [[ ! -x "${PYTHON}" ]]; then
    echo "run.sh: interpreter ${PYTHON} not found; set TRON2_PYTHON (legacy alias REBOT_PYTHON)" >&2
    exit 1
fi
if [[ ! -f "${PROJECT_ROOT}/${script}" ]]; then
    echo "run.sh: ${script} not found" >&2
    exit 1
fi

# Running the env's interpreter directly skips conda's activate.d hooks; activate properly.
CONDA_SH="${CONDA_SH:-${TRON2_ENV_PYTHON%/envs/*}/etc/profile.d/conda.sh}"
if (( TRON2_ENV_ACTIVATE )) && [[ -f "${CONDA_SH}" ]]; then
    set +eu
    # shellcheck source=/dev/null
    source "${CONDA_SH}"
    conda activate "${PYTHON%/bin/python}"
    set -eu
fi

export PYTHONPATH="${PROJECT_ROOT}${PYTHONPATH:+:${PYTHONPATH}}"
export PYTHONUNBUFFERED=1

cd "${PROJECT_ROOT}"
warn_motion=1
case "${command}" in
    dry-run|vision|demo|pose|detect|route-status|nav-map)
        warn_motion=0
        ;;
    grasp)
        if [[ " $* " == *" --dry-run "* ]]; then warn_motion=0; fi
        ;;
    route)
        if [[ " $* " == *" --offline "* ]]; then warn_motion=0; fi
        ;;
    route-start)
        if [[ " $* " == *" --check "* || " $* " == *" --no-motion "* ]]; then warn_motion=0; fi
        ;;
esac
if (( warn_motion )); then
    echo "[run.sh] ${script} may drive the robot. Keep the emergency stop in hand."
fi
exec "${PYTHON}" "${script}" "${args[@]}" "$@"
