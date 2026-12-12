#!/usr/bin/env bash
set -euo pipefail

here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
studio="${AT_STUDIO_ROOT:-$here/../../../../ROS2-Workspace/AT-System-Integration}"
profile="$here/local"
if [[ ! -x "$studio/launch.sh" || ! -f "$studio/src/agro_runtime/flow_artifacts.py" ]]; then
    echo '请用 AT_STUDIO_ROOT 指定支持运行附件的 AT-System-Integration 仓库根目录' >&2
    exit 1
fi

# Studio persists edits and generated interface indexes to the opened directory
if [[ ! -e "$profile" ]]; then
    tmp="$(mktemp -d "$here/.profile.XXXXXXXX")"
    trap 'rm -rf -- "$tmp"' EXIT
    cp -a -- "$here/robot-profile/"{robot.json,assets,COLCON_IGNORE} "$tmp/"
    mv -T -- "$tmp" "$profile"
    trap - EXIT
fi
if [[ ! -f "$profile/robot.json" ]]; then
    echo '本地工程不完整，请先备份 integration/at/local 并移走该目录' >&2
    exit 1
fi
exec "$studio/launch.sh" --profile "$profile" "$@"
