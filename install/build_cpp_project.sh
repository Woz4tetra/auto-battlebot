#!/bin/bash

build_cpp_project() {
    set -e

    local SCRIPT_DIR
    SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
    
    local BUILD_TESTING_FLAG
    local BUILD_TYPE
    local BUILD_DEBUG_FLAG
    BUILD_TESTING_FLAG="OFF"
    BUILD_TYPE="Release"
    BUILD_DEBUG_FLAG="OFF"
    for arg in "$@"; do
        case "$arg" in
            --test)
                BUILD_TESTING_FLAG="ON"
                BUILD_TYPE="Debug"
                BUILD_DEBUG_FLAG="ON"
                ;;
            --debug)
                BUILD_TYPE="Debug"
                BUILD_DEBUG_FLAG="ON"
                ;;
        esac
    done

    echo "Creating build directory..."
    cd "${SCRIPT_DIR}/../"
    local BUILD_DIR
    if [ -n "${AUTO_BATTLEBOT_BUILD_DIR:-}" ]; then
        BUILD_DIR="${AUTO_BATTLEBOT_BUILD_DIR}"
    elif [ "$BUILD_TESTING_FLAG" = "ON" ]; then
        BUILD_DIR="build-test"
    elif [ "$BUILD_DEBUG_FLAG" = "ON" ]; then
        BUILD_DIR="build-debug"
    else
        BUILD_DIR="build"
    fi
    mkdir -p "${BUILD_DIR}"
    cd "${BUILD_DIR}/"

    if [ ! -f "Makefile" ]; then
        echo "Running cmake with BUILD_TESTING=${BUILD_TESTING_FLAG}, BUILD_DEBUG=${BUILD_DEBUG_FLAG} and BUILD_TYPE=${BUILD_TYPE}..."
        cmake .. -DCMAKE_BUILD_TYPE="${BUILD_TYPE}" -DBUILD_TESTING="${BUILD_TESTING_FLAG}" -DBUILD_DEBUG="${BUILD_DEBUG_FLAG}" \
            -DAUTO_BATTLEBOT_SANITIZER="${AUTO_BATTLEBOT_SANITIZER:-none}"
    fi

    echo "Building project..."
    make -j"$(nproc)" ${AUTO_BATTLEBOT_MAKE_TARGET:-}

    echo "Build complete!"
    BUILT_DIR="$PWD"
}
