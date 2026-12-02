#!/usr/bin/env bash
set -euo pipefail

workspace="$(cd -- "$(dirname -- "$0")" && pwd)"
if [[ -n "${MUJOCO_PYTHON:-}" ]]; then
    python_bin="$MUJOCO_PYTHON"
elif [[ -x "$workspace/.venv/bin/python" ]]; then
    python_bin="$workspace/.venv/bin/python"
elif [[ -x "$workspace/scripts/kaede-rei-sim" ]]; then
    exec "$workspace/scripts/kaede-rei-sim" "$@"
else
    echo "未找到项目运行环境，请先运行 $workspace/install.sh" >&2
    exit 1
fi

exec "$python_bin" "$workspace/src/inspection_robot_sim/scripts/inspection_sim" "$@"
