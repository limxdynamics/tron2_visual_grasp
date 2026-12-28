#!/usr/bin/env bash
# Launcher for the TRON2 missions: sets up the Python environment,
# then dispatches to a script under scripts/.
set -euo pipefail

PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# The mission runs in the conda 'pickpicktron2' environment (deps in environment.yml),
# never the conda base env. Override with REBOT_PYTHON to use another interpreter, or
# CONDA_BASE when conda is not initialized in this shell (default ~/miniconda3).
CONDA_BASE="${CONDA_BASE:-${CONDA_EXE:+${CONDA_EXE%/bin/conda}}}"
REBOTARM_PYTHON="${CONDA_BASE:-${HOME}/miniconda3}/envs/pickpicktron2/bin/python"
REBOTARM_ACTIVATE=0
if [[ -n "${REBOT_PYTHON:-}" ]]; then
    PYTHON="${REBOT_PYTHON}"
elif [[ -x "${REBOTARM_PYTHON}" ]]; then
    PYTHON="${REBOTARM_PYTHON}"
    REBOTARM_ACTIVATE=1
else
    PYTHON="/usr/bin/python3"
    echo "[run.sh] WARNING: conda env 'pickpicktron2' not found at ${REBOTARM_PYTHON}." >&2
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
  calib      Automatic eye-in-hand calibration capture and solve
  detect     Object detection preview
  home       Move the arm to a resting pose, then exit
  pose       Print the arm joints and TCP pose, read-only
  shell      Run any other file with the project environment

All extra options are passed straight through to the underlying script.

Examples:
  ./run.sh demo              # then open http://localhost:8888/
  ./run.sh dry-run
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
    echo "run.sh: interpreter ${PYTHON} not found; set REBOT_PYTHON" >&2
    exit 1
fi
if [[ ! -f "${PROJECT_ROOT}/${script}" ]]; then
    echo "run.sh: ${script} not found" >&2
    exit 1
fi

# Running the env's interpreter directly skips conda's activate.d hooks; activate properly.
CONDA_SH="${CONDA_SH:-${REBOTARM_PYTHON%/envs/*}/etc/profile.d/conda.sh}"
if (( REBOTARM_ACTIVATE )) && [[ -f "${CONDA_SH}" ]]; then
    set +eu
    # shellcheck source=/dev/null
    source "${CONDA_SH}"
    conda activate "${REBOTARM_PYTHON%/bin/python}"
    set -eu
fi

export PYTHONPATH="${PROJECT_ROOT}${PYTHONPATH:+:${PYTHONPATH}}"
export PYTHONUNBUFFERED=1

cd "${PROJECT_ROOT}"
if [[ "${command}" != "dry-run" && "${command}" != "demo" && "${command}" != "pose" && "${command}" != "route-status" && "${command}" != "nav-map" &&
      ! ( "${command}" == "route" && " $* " == *" --offline "* ) ]] && [[ ! " $* " == *" --dry-run "* ]]; then
    echo "[run.sh] ${script} may drive the robot. Keep the emergency stop in hand."
fi
exec "${PYTHON}" "${script}" "${args[@]}" "$@"
