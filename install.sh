#!/usr/bin/env bash
set -euo pipefail

workspace="$(cd -- "$(dirname -- "$0")" && pwd)"
venv="$workspace/.venv"
python_bin="$venv/bin/python"
bootstrap_python="${PYTHON:-python3}"
needs_venv=1
if [[ -x "$python_bin" ]] && "$python_bin" -m pip --version >/dev/null 2>&1; then
    needs_venv=0
fi

# Ubuntu desktop uses GLFW/X11 for the viewer and EGL for camera snapshots.
if [[ -f /etc/os-release ]] && (source /etc/os-release && [[ "$ID" == ubuntu ]]); then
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
    missing=()
    for package in "${packages[@]}"; do
        if [[ "$(dpkg-query -W -f='${Status}' "$package" 2>/dev/null || true)" != "install ok installed" ]]; then
            missing+=("$package")
        fi
    done
    if (( ${#missing[@]} )); then
        apt=(apt-get)
        if (( EUID != 0 )); then
            if ! command -v sudo >/dev/null; then
                echo "请让管理员安装系统包：${missing[*]}，然后重新运行本脚本" >&2
                exit 1
            fi
            apt=(sudo apt-get)
        fi
        echo "安装缺少的 Ubuntu 运行库：${missing[*]}"
        "${apt[@]}" update
        "${apt[@]}" install -y --no-install-recommends "${missing[@]}"
    fi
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
"$python_bin" "$workspace/src/inspection_robot_sim/scripts/inspection_sim" --steps 1
echo "安装完成，运行 $workspace/launch.sh 启动仿真"
