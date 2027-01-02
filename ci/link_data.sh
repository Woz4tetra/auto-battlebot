#!/bin/bash
set -euo pipefail

checkout="$PWD"
harness="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
data="$HOME/ci-data"
venvs="$HOME/venvs"
keep_venvs="${CI_KEEP_VENVS:-3}"
lock_lifetime=3h

venv_key() {
    {
        cat pyproject.toml install/python_constraints.txt scripts/setup_python.sh \
            install/install_python_environment.sh install/install_pytorch_jetson.sh \
            install/install_platformio.sh
        uname -m
        sed -n 's/^VERSION_ID=//p' /etc/os-release
        head -n 1 "${NV_TEGRA_RELEASE_FILE:-/etc/nv_tegra_release}" 2>/dev/null || true
        if [ -f "${DOCKERENV_FILE:-/.dockerenv}" ]; then
            grep '^FROM ' docker/ci.Dockerfile
        fi
    } | sha256sum | cut -c1-16
}

build_venv() {
    local dir="$1" log="$1.log"
    echo "Building venv $(basename "$dir"); log in $log"
    rm -rf "$dir"
    if [ -d /usr/local/cuda ]; then
        export PATH="/usr/local/cuda/bin:$PATH" CUDA_ROOT=/usr/local/cuda CPATH=/usr/local/cuda/include
    fi
    if ! AUTO_BATTLEBOT_VENV_DIR="$dir" scripts/setup_python.sh --no-recreate >"$log" 2>&1; then
        tail -n 50 "$log"
        rm -rf "$dir"
        echo "venv build failed; $HOME/venv still points at the last good venv" >&2
        return 1
    fi
    touch "$dir/.complete"
}

hold_venv_while_checkout_exists() {
    local dir="$1" in_use
    exec {in_use}>"$dir.lock"
    flock -s "$in_use"
    setsid --fork timeout "$lock_lifetime" bash -c 'cd / && while [ -L "$1" ]; do sleep 1; done' \
        ci-venv-lock "$checkout/venv" </dev/null >/dev/null 2>&1 9>&-
    exec {in_use}>&-
}

delete_unused_venv() {
    local dir="$1" in_use
    exec {in_use}>"$dir.lock"
    if flock -n -x "$in_use"; then
        rm -rf "$dir" "$dir.log" "$dir.lock"
    else
        echo "Keeping venv $(basename "$dir"): a running job uses it"
    fi
    exec {in_use}>&-
}

prune_venvs() {
    local current="$1" dir kept=0
    for dir in $(ls -1dt "$venvs"/*/ 2>/dev/null); do
        dir="${dir%/}"
        if [ "$dir" = "$current" ]; then
            continue
        fi
        if [ ! -f "$dir/.complete" ] || [ "$kept" -ge "$((keep_venvs - 1))" ]; then
            delete_unused_venv "$dir"
        else
            kept=$((kept + 1))
        fi
    done
}

link_venv() {
    mkdir -p "$venvs"
    local dir
    dir="$venvs/$(venv_key)"
    exec 9>"$venvs/.lock"
    flock 9
    if [ ! -f "$dir/.complete" ]; then
        build_venv "$dir"
    fi
    touch "$dir"
    ln -sfn "$dir" "$HOME/venv"
    ln -sfn "$dir" venv
    hold_venv_while_checkout_exists "$dir"
    prune_venvs "$dir"
    flock -u 9
}

import_from_this_checkout() {
    export PYTHONPATH="$checkout"
    if [ -n "${GITHUB_ENV:-}" ]; then
        echo "PYTHONPATH=$checkout" >>"$GITHUB_ENV"
    fi
    (cd / && "$checkout/venv/bin/python" -c \
        "import auto_battlebot, sys; sys.exit(not auto_battlebot.__file__.startswith('$checkout/'))")
}

rm -rf data/svo data/models third_party/foxglove
mkdir -p data third_party
ln -s "$data/svo" data/svo
ln -s "$data/models" data/models
ln -s "$data/third_party/foxglove" third_party/foxglove

if [ "${1:-}" = --data-only ]; then
    ln -sfn "$harness/venv" venv
    exit 0
fi

link_venv
import_from_this_checkout
npm ci --prefix web --cache "$data/npm" --no-audit --no-fund
