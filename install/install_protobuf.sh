#!/bin/bash

PROTOBUF_SHA256="3d9642a662d10e68ebae5e53f14dcce5105684212d5078f8e0d47d1ab3ae6b64"
PROTOBUF_BUILD_JOBS=6

protobuf_pinned_version() {
    local project_root
    project_root=$(dirname "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")")
    tr -d '[:space:]' < "$project_root/.protobuf-version"
}

protobuf_install_prefix() {
    echo "${PROTOBUF_PREFIX:-/opt/protobuf-$1}"
}

installed_protoc_version() {
    local protoc="$1/bin/protoc"
    [ -x "$protoc" ] || return 0
    "$protoc" --version | sed -n 's/^libprotoc //p'
}

run_with_memory_cap() {
    if systemd-run --user --scope --quiet true 2>/dev/null; then
        systemd-run --user --scope --quiet -p MemoryMax=16G "$@"
    else
        "$@"
    fi
}

build_protobuf() {
    local version="$1" prefix="$2" work_dir="$3"
    local tarball="protobuf-${version}.tar.gz"
    local url="https://github.com/protocolbuffers/protobuf/releases/download/v${version}/${tarball}"
    echo "Downloading ${url}..."
    curl -fsSL "$url" -o "${work_dir}/${tarball}" || return 1
    echo "${PROTOBUF_SHA256}  ${work_dir}/${tarball}" | sha256sum -c - || return 1
    tar xzf "${work_dir}/${tarball}" -C "$work_dir" || return 1

    echo "Building protobuf $version and abseil as shared libraries for $prefix..."
    cmake -S "${work_dir}/protobuf-${version}" -B "${work_dir}/build" \
        -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_CXX_STANDARD=20 \
        -DABSL_PROPAGATE_CXX_STD=ON \
        -DCMAKE_INSTALL_PREFIX="$prefix" \
        -DCMAKE_INSTALL_LIBDIR=lib \
        -Dprotobuf_BUILD_SHARED_LIBS=ON \
        -Dprotobuf_BUILD_TESTS=OFF \
        -Dprotobuf_WITH_ZLIB=OFF \
        -Dprotobuf_FORCE_FETCH_DEPENDENCIES=ON || return 1
    run_with_memory_cap cmake --build "${work_dir}/build" -j"$PROTOBUF_BUILD_JOBS" || return 1
    sudo cmake --install "${work_dir}/build"
}

install_protobuf() {
    local version prefix
    version=$(protobuf_pinned_version) || return 1
    prefix=$(protobuf_install_prefix "$version")

    if [ "$(installed_protoc_version "$prefix")" = "$version" ]; then
        echo "protobuf $version already installed at $prefix"
        return 0
    fi

    local work_dir rc=0
    work_dir=$(mktemp -d) || return 1
    build_protobuf "$version" "$prefix" "$work_dir" || rc=1
    rm -rf "$work_dir"
    [ "$rc" -eq 0 ] || return 1

    local installed
    installed=$(installed_protoc_version "$prefix")
    if [ "$installed" != "$version" ]; then
        echo "Error: protobuf install finished but $prefix/bin/protoc reports '${installed:-nothing}'."
        return 1
    fi
    echo "protobuf $installed installed to $prefix"
}

if [ "${BASH_SOURCE[0]}" = "$0" ]; then
    set -e
    install_protobuf
fi
