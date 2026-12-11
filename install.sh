#!/usr/bin/env bash
set -euo pipefail

workspace="$(cd -- "$(dirname -- "$0")" && pwd)"
with_serial_arm=0
case "${1:-}" in
    "") ;;
    --with-serial-arm) with_serial_arm=1 ;;
    -h|--help)
        printf '用法：./install.sh [--with-serial-arm]\n'
        printf '  --with-serial-arm  构建仓库内的 SerialArm-Core SDK，供柔顺触柱演示使用\n'
        printf '  SERIAL_ARM_CORE_PREFIX  使用指定的现成 SDK，优先于子模块构建\n'
        exit 0
        ;;
    *)
        printf '未知参数：%s\n' "$1" >&2
        exit 2
        ;;
esac
if (( $# > 1 )); then
    printf '用法：./install.sh [--with-serial-arm]\n' >&2
    exit 2
fi

venv="$workspace/.venv"
python_bin="$venv/bin/python"
bootstrap_python="${PYTHON:-python3}"
needs_venv=1
if [[ -x "$python_bin" ]] && "$python_bin" -m pip --version >/dev/null 2>&1; then
    needs_venv=0
fi

is_ubuntu=0
if [[ -f /etc/os-release ]] && (source /etc/os-release && [[ "$ID" == ubuntu ]]); then
    is_ubuntu=1
fi

# 只输出未安装的 Debian 包名，供 apt 使用
missing_packages() {
    local package status
    for package in "$@"; do
        # Multi-arch installs print one status line per architecture, so compare the first line only
        status="$(dpkg-query -W -f='${Status}\n' "$package" 2>/dev/null | head -n 1 || true)"
        [[ "$status" == "install ok installed" ]] || printf '%s\n' "$package"
    done
}

apt_install_missing() {
    local -a missing=("$@")
    (( ${#missing[@]} )) || return 0
    local -a apt=(apt-get)
    if (( EUID != 0 )); then
        if ! command -v sudo >/dev/null; then
            echo "请让管理员安装系统包：${missing[*]}，然后重新运行本脚本" >&2
            exit 1
        fi
        apt=(sudo apt-get)
    fi
    echo "安装缺少的系统包：${missing[*]}"
    "${apt[@]}" update
    "${apt[@]}" install -y --no-install-recommends "${missing[@]}"
}

# Ubuntu desktop uses GLFW/X11 for the viewer and EGL for camera snapshots
if (( is_ubuntu )); then
    packages=(libgl1 libegl1 libx11-6 libxrandr2 libxinerama1 libxcursor1 libxi6)
    if ! compgen -G '/usr/share/glvnd/egl_vendor.d/*nvidia*.json' >/dev/null; then
        packages+=(libegl-mesa0 libglx-mesa0 libgl1-mesa-dri)
    fi
    if (( needs_venv )); then
        python_path="$(command -v -- "$bootstrap_python" || true)"
        case "$python_path" in
            /usr/bin/python3|/usr/bin/python3.*)
                if ! "$python_path" -c 'import ensurepip, venv' 2>/dev/null; then
                    venv_package="$("$python_path" -c 'import sys; print("python%d.%d-venv" % sys.version_info[:2])')"
                    packages+=("$venv_package")
                fi ;;
            "")
                if [[ "$bootstrap_python" == python3 || "$bootstrap_python" == /usr/bin/python3 ]]; then
                    packages+=(python3 python3-venv)
                fi ;;
        esac
    fi
    mapfile -t missing < <(missing_packages "${packages[@]}")
    apt_install_missing "${missing[@]}"
fi

if (( needs_venv )); then
    if ! command -v -- "$bootstrap_python" >/dev/null; then
        echo "请安装 Python 3.10 或更高版本，或用 PYTHON 指定解释器" >&2
        exit 1
    fi
    if ! "$bootstrap_python" -c 'import sys; sys.exit(sys.version_info < (3, 10))'; then
        echo "MuJoCo 3.17.0 需要 Python 3.10 或更高版本" >&2
        exit 1
    fi
    if ! "$bootstrap_python" -m venv "$venv"; then
        echo "无法创建虚拟环境，请检查目录权限，并在 Ubuntu 安装该解释器对应的 venv 包（系统 Python 可用 python3-venv）" >&2
        exit 1
    fi
fi

"$python_bin" -m pip install --disable-pip-version-check --only-binary=mujoco -r "$workspace/requirements.txt"

# 导航、巡检与覆盖模式依赖 ROS 2 工作区；没有 ROS 时仍可直接跑纯 MuJoCo 仿真
ros_setup="${ROS_SETUP:-}"
if [[ -z "$ros_setup" ]]; then
    if [[ -n "${ROS_DISTRO:-}" && -f "/opt/ros/$ROS_DISTRO/setup.bash" ]]; then
        ros_setup="/opt/ros/$ROS_DISTRO/setup.bash"
    elif [[ -f /opt/ros/humble/setup.bash ]]; then
        ros_setup=/opt/ros/humble/setup.bash
    fi
fi

if [[ -z "$ros_setup" ]]; then
    if (( with_serial_arm )); then
        echo "柔顺触柱演示需要 ROS 2 Humble，请安装后重新运行本脚本" >&2
        exit 1
    fi
    echo "未找到 ROS 2 环境，跳过工作区构建；仅 MuJoCo 仿真可正常使用" >&2
    echo "需要导航/巡检时，请先安装 ROS 2 Humble 再重新运行本脚本" >&2
else
    ros_distro="$(basename "$(dirname "$ros_setup")")"
    if (( is_ubuntu )); then
        ros_packages=(
            "ros-${ros_distro}-nav2-bringup"
            "ros-${ros_distro}-nav2-behavior-tree"
            "ros-${ros_distro}-nav2-common"
            "ros-${ros_distro}-behaviortree-cpp-v3"
            "ros-${ros_distro}-sensor-msgs-py"
            "ros-${ros_distro}-rviz2"
            "ros-${ros_distro}-rqt-image-view"
            "ros-${ros_distro}-rosidl-default-generators"
            libyaml-cpp-dev
            python3-numpy
            python3-scipy
        )
        if ! command -v colcon >/dev/null; then
            ros_packages+=(python3-colcon-common-extensions)
        fi
        mapfile -t missing < <(missing_packages "${ros_packages[@]}")
        apt_install_missing "${missing[@]}"
    fi

    # shellcheck disable=SC1090
    set +u
    source "$ros_setup"
    set -u

    if ! command -v colcon >/dev/null; then
        echo "未找到 colcon，无法构建 ROS 2 工作区" >&2
        echo "请安装 colcon（Ubuntu：python3-colcon-common-extensions）后重新运行" >&2
        exit 1
    fi

    echo "构建 ROS 2 工作区（${ros_distro}）..."
    build_args=(--symlink-install --base-paths src)
    core_prefix="${SERIAL_ARM_CORE_PREFIX:-}"
    if (( with_serial_arm )) && [[ -z "$core_prefix" ]]; then
        core_submodule=third_party/SerialArm-Core
        core_bootstrap="$workspace/$core_submodule/tools/bootstrap_standalone.sh"
        if [[ ! -x "$core_bootstrap" ]]; then
            git -C "$workspace" submodule update --init -- "$core_submodule"
        fi
        core_build="$workspace/build/serial-arm-core-sdk"
        core_prefix="$core_build/install"
        echo "构建仓库内的 SerialArm-Core SDK..."
        BOOTSTRAP_BUILD_ROOT="$core_build" \
            CORE_BUILD_DIR="$core_build/core" \
            CONAN_DIR="$core_build/conan" \
            INSTALL_PREFIX="$core_prefix" \
            JOBS="${SERIAL_ARM_CORE_JOBS:-2}" \
            "$core_bootstrap" --without-terminal
    fi
    if [[ -n "$core_prefix" ]]; then
        build_args+=(--cmake-args "-DSERIAL_ARM_CORE_PREFIX=$core_prefix")
    fi
    (cd -- "$workspace" && colcon build "${build_args[@]}")
fi

"$python_bin" "$workspace/src/inspection_robot_sim/scripts/inspection_sim" --steps 1

echo "安装完成"
echo "  纯 MuJoCo 仿真：$workspace/launch.sh"
if [[ -n "$ros_setup" ]]; then
    echo "  导航/巡检：source $ros_setup && source $workspace/install/setup.bash && source $venv/bin/activate"
    echo "  例如：ros2 launch inspection_robot_mission inspection_mission.launch.py"
fi
