# Sourced by Studio in each isolated ROS 2 worker
_inspection_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../../../.." && pwd)" || return 1
if [[ ! -r "$_inspection_root/install/setup.bash" || ! -x "$_inspection_root/.venv/bin/python3" ]]; then
    echo '请先在 Inspection-Robot 根目录执行 ./install.sh 并完成构建' >&2
    return 1
fi
source "$_inspection_root/install/setup.bash" || return 1
export PATH="$_inspection_root/.venv/bin:$PATH"
export ROS_LOCALHOST_ONLY=1
export MUJOCO_GL="${MUJOCO_GL:-egl}"
unset _inspection_root
# Local-only Cyclone DDS uses one discovery participant index per process
if [[ "${RMW_IMPLEMENTATION:-}" == rmw_cyclonedds_cpp && -z "${CYCLONEDDS_URI:-}" ]]; then
    export CYCLONEDDS_URI='<CycloneDDS><Domain><Discovery><MaxAutoParticipantIndex>48</MaxAutoParticipantIndex></Discovery></Domain></CycloneDDS>'
fi
