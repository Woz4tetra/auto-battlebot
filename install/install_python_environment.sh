#!/bin/bash

check_python_version() {
    local python_cmd=$1
    if ! command -v "$python_cmd" &> /dev/null; then
        return 1
    fi
    
    local version_output
    version_output=$($python_cmd --version 2>&1)
    local version
    version=$(echo "$version_output" | grep -oP '\d+\.\d+' | head -1)
    
    local major
    major=$(echo "$version" | cut -d. -f1)
    local minor
    minor=$(echo "$version" | cut -d. -f2)
    
    if [ "$major" -gt "$REQUIRED_MAJOR" ] || 
        ([ "$major" -eq "$REQUIRED_MAJOR" ] && [ "$minor" -ge "$REQUIRED_MINOR" ]); then
        echo "$python_cmd"
        return 0
    fi
    return 1
}

find_system_tensorrt_dist_packages() {
    local major="$1" minor="$2" root="${3:-}"
    local candidate
    for candidate in "${root}/usr/lib/python${major}/dist-packages" \
        "${root}/usr/lib/python${major}.${minor}/dist-packages"; do
        if [ -d "$candidate" ] && compgen -G "$candidate/tensorrt*" >/dev/null; then
            echo "${candidate#"$root"}"
            return 0
        fi
    done
    return 0
}

find_system_opencv_packages() {
    local python_ver="$1" prefix="${2:-/usr/local}"
    local candidate
    for candidate in "${prefix}/lib/python${python_ver}/dist-packages" \
        "${prefix}/lib/python${python_ver}/site-packages"; do
        if [ -d "$candidate/cv2" ]; then
            echo "$candidate"
            return 0
        fi
    done
    return 1
}

link_system_opencv_into_venv() {
    local venv_dir="$1" python_ver="$2" prefix="${3:-/usr/local}"
    local opencv_packages
    if ! opencv_packages=$(find_system_opencv_packages "$python_ver" "$prefix"); then
        echo "Error: no cv2 under ${prefix}/lib/python${python_ver}." >&2
        echo "Run install_opencv with --python-bindings before install_python_environment." >&2
        return 1
    fi
    echo "Jetson: replacing the opencv-python wheel with the CUDA OpenCV in $opencv_packages..."
    "$venv_dir/bin/pip" uninstall -y opencv-python
    echo "$opencv_packages" >"$venv_dir/lib/python${python_ver}/site-packages/jetson_system_opencv.pth"
    if ! env -u PYTHONPATH "$venv_dir/bin/python" -c '
import sys, cv2
expected = sys.argv[1]
info = cv2.getBuildInformation()
assert cv2.__file__.startswith(expected + "/"), f"cv2 loads from {cv2.__file__}, not {expected}"
assert any(line.split()[:3] == ["NVIDIA", "CUDA:", "YES"] for line in info.splitlines()), "cv2 has no CUDA"
assert any(line.split()[:2] == ["GStreamer:", "YES"] for line in info.splitlines()), "cv2 has no GStreamer"
print(f"cv2 {cv2.__version__} from {cv2.__file__}: CUDA and GStreamer")
' "$opencv_packages"; then
        echo "Error: the venv cannot import the CUDA OpenCV from $opencv_packages." >&2
        return 1
    fi
}

pip_install_project_keeping_torch() {
    local project_root="$1"
    local torch_ver torch_constraint=""
    torch_ver=$(pip show torch 2>/dev/null | sed -n 's/^Version: *//p')
    if [ -n "$torch_ver" ]; then
        torch_constraint=$(mktemp)
        echo "torch==$torch_ver" >"$torch_constraint"
        export PIP_CONSTRAINT="$torch_constraint"
        echo "Pinning torch to $torch_ver for this install (Jetson wheel)."
    fi
    pip install -e "$project_root" -c "$project_root/install/python_constraints.txt"
    if [ -n "$torch_constraint" ]; then
        unset PIP_CONSTRAINT
        rm -f "$torch_constraint"
    fi
}

install_python_environment() {
    set -e

    local RECREATE_VENV=""
    while [ $# -gt 0 ]; do
        case "$1" in
            --recreate|-y|--recreate=yes) RECREATE_VENV=yes; shift ;;
            --no-recreate|-n|--recreate=no) RECREATE_VENV=no; shift ;;
            *) shift ;;
        esac
    done

    local SCRIPT_DIR
    SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
    local PROJECT_ROOT
    PROJECT_ROOT="$(dirname "$SCRIPT_DIR")"

    echo "Project root: $PROJECT_ROOT"

    local VENV_DIR="${AUTO_BATTLEBOT_VENV_DIR:-$PROJECT_ROOT/venv}"

    local REQUIRED_MAJOR=3
    local REQUIRED_MINOR
    if [ -f /etc/nv_tegra_release ]; then
        source "$SCRIPT_DIR/install_pytorch_jetson.sh"
        local JETSON_PY_VER
        JETSON_PY_VER=$(get_jetson_python_version) || return 1
        REQUIRED_MINOR="${JETSON_PY_VER#*.}"
        echo "Jetson detected: using Python ${JETSON_PY_VER}"
    else
        REQUIRED_MINOR=11
    fi

    local PYTHON_CMD
    
    if PYTHON_CMD=$(check_python_version "python3"); then
        echo "Found suitable Python: $PYTHON_CMD"
    elif PYTHON_CMD=$(check_python_version "python$REQUIRED_MAJOR.$REQUIRED_MINOR"); then
        echo "Found suitable Python: $PYTHON_CMD"
    else
        echo "Error: Python $REQUIRED_MAJOR.$REQUIRED_MINOR or higher is required."
        echo "Please install Python $REQUIRED_MAJOR.$REQUIRED_MINOR or higher."
        return 1
    fi

    local PYTHON_VERSION
    PYTHON_VERSION=$($PYTHON_CMD --version)
    echo "Using $PYTHON_VERSION"

    if [ -d "$VENV_DIR" ]; then
        echo "Virtual environment already exists at $VENV_DIR"
        local EXISTING_MINOR=""
        if [ -x "$VENV_DIR/bin/python" ]; then
            EXISTING_MINOR=$("$VENV_DIR/bin/python" -c 'import sys; print(sys.version_info.minor)' 2>/dev/null || true)
        fi
        if [ -n "$EXISTING_MINOR" ] && [ "$EXISTING_MINOR" != "$REQUIRED_MINOR" ]; then
            echo "Existing venv is Python 3.$EXISTING_MINOR, need 3.$REQUIRED_MINOR. Recreating."
            rm -rf "$VENV_DIR"
        elif [ "$RECREATE_VENV" = "yes" ]; then
            echo "Removing existing virtual environment (--recreate)."
            rm -rf "$VENV_DIR"
        elif [ "$RECREATE_VENV" = "no" ]; then
            echo "Using existing virtual environment (--no-recreate)."
        else
            read -p "Do you want to recreate it? (y/N): " -n 1 -r
            echo
            if [[ $REPLY =~ ^[Yy]$ ]]; then
                echo "Removing existing virtual environment..."
                rm -rf "$VENV_DIR"
            else
                echo "Using existing virtual environment."
            fi
        fi
    fi

    if [ ! -d "$VENV_DIR" ]; then
        echo "Creating virtual environment at $VENV_DIR..."
        $PYTHON_CMD -m venv "$VENV_DIR"
    fi

    if [ -f /etc/nv_tegra_release ]; then
        local SITE_PACKAGES="$VENV_DIR/lib/python$REQUIRED_MAJOR.$REQUIRED_MINOR/site-packages"
        local SYS_PYTHON_PATH
        SYS_PYTHON_PATH=$(find_system_tensorrt_dist_packages "$REQUIRED_MAJOR" "$REQUIRED_MINOR")
        if [ -z "$SYS_PYTHON_PATH" ]; then
            echo "Error: no dist-packages directory contains the TensorRT bindings."
            echo "Continuing would leave every 'import tensorrt' in the venv broken, which shows up later as a model-load failure."
            echo "Install python3-libnvinfer (it is in install/jetson_packages.txt) and re-run."
            return 1
        fi
        echo "Jetson: adding $SYS_PYTHON_PATH to venv for TensorRT..."
        echo "$SYS_PYTHON_PATH" > "$SITE_PACKAGES/jetson_system_packages.pth"
        local ACTIVATE_SH="$VENV_DIR/bin/activate"
        if ! grep -q 'jetson.*LD_LIBRARY_PATH' "$ACTIVATE_SH" 2>/dev/null; then
            echo "Jetson: adding CUDA library path to venv activate script..."
            cat >> "$ACTIVATE_SH" << 'JETSON_ACTIVATE_EOF'

# Jetson: prepend CUDA/cuDNN paths so PyTorch in venv sees CUDA (detect installed version)
if [ -f /etc/nv_tegra_release ]; then
    _jetson_ld_path=""
    # nvcc is off PATH on a stock JetPack 6 shell; `|| true` keeps a pipefail caller alive.
    _cuda_ver=$( (nvcc --version || /usr/local/cuda/bin/nvcc --version) 2>/dev/null \
        | grep -oP "release \\K[0-9]+\\.[0-9]+" | head -1 || true)
    for _p in $( [ -n "$_cuda_ver" ] && echo "/usr/local/cuda-$_cuda_ver/lib64" ) /usr/local/cuda/lib64 /usr/lib/aarch64-linux-gnu; do
        [ -d "$_p" ] && _jetson_ld_path="${_jetson_ld_path:+$_jetson_ld_path:}$_p"
    done
    [ -n "$_jetson_ld_path" ] && export LD_LIBRARY_PATH="${_jetson_ld_path}${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
    unset _p _jetson_ld_path _cuda_ver
fi
JETSON_ACTIVATE_EOF
        fi
    fi

    echo "Activating virtual environment..."
    source "$VENV_DIR/bin/activate"

    echo "Upgrading pip, setuptools, and wheel..."
    pip install --upgrade pip setuptools wheel

    if [ -f /etc/nv_tegra_release ]; then
        source "$SCRIPT_DIR/install_pytorch_jetson.sh"
        ensure_jetson_torch_in_venv
    fi

    local PYPROJECT_FILE="$PROJECT_ROOT/pyproject.toml"
    if [ ! -f "$PYPROJECT_FILE" ]; then
        echo "Error: pyproject.toml not found at $PYPROJECT_FILE"
        return 1
    fi

    echo "Installing project dependencies from pyproject.toml..."
    if [ -f /etc/nv_tegra_release ]; then
        pip_install_project_keeping_torch "$PROJECT_ROOT"
        if [ "$(get_l4t_major)" = "36" ]; then
            link_system_opencv_into_venv "$VENV_DIR" "$REQUIRED_MAJOR.$REQUIRED_MINOR" || return 1
        fi
    else
        pip install -e "$PROJECT_ROOT" -c "$PROJECT_ROOT/install/python_constraints.txt"
    fi

    echo ""
    echo "=========================================="
    echo "Virtual environment setup complete!"
    echo "=========================================="
    echo ""
    echo "To activate the virtual environment, run:"
    echo "  source $VENV_DIR/bin/activate"
    echo ""
    echo "Installed packages:"
    pip list
}
