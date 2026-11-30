#!/bin/bash

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(dirname "$SCRIPT_DIR")"
source "$PROJECT_ROOT/install/fail_loudly.sh"

source "$PROJECT_ROOT/install/check_jetson_orin.sh"
source "$PROJECT_ROOT/install/install_packages.sh"
source "$PROJECT_ROOT/install/install_llvm_toolchain.sh"
source "$PROJECT_ROOT/install/install_protobuf.sh"
source "$PROJECT_ROOT/install/install_opencv.sh"
source "$PROJECT_ROOT/install/install_pytorch_jetson.sh"
source "$PROJECT_ROOT/install/install_python_environment.sh"
source "$PROJECT_ROOT/install/install_foxglove_sdk.sh"
source "$PROJECT_ROOT/install/build_cpp_project.sh"
source "$PROJECT_ROOT/install/install_node.sh"
source "$PROJECT_ROOT/install/install_mcap_cli.sh"
source "$PROJECT_ROOT/install/install_taplo.sh"
source "$PROJECT_ROOT/install/install_clang_tidy_cache.sh"
source "$PROJECT_ROOT/install/install_udev_rules.sh"
source "$PROJECT_ROOT/install/install_ds3231_rtc.sh"
source "$PROJECT_ROOT/install/install_pstore_ramoops.sh"
source "$PROJECT_ROOT/install/install_jetson_stability.sh"
source "$PROJECT_ROOT/install/install_jetson_clocks.sh"
source "$PROJECT_ROOT/install/install_uvcvideo_rt.sh"
source "$PROJECT_ROOT/install/install_dashboard_network.sh"

check_jetson_orin
install_packages "$PROJECT_ROOT/install/jetson_packages.txt"
install_packages "$PROJECT_ROOT/install/base_packages.txt"
install_packages "$PROJECT_ROOT/install/jetson_r$(get_l4t_major)_packages.txt"
install_llvm_toolchain
install_protobuf
install_opencv --cuda --cuda-arch 8.7 --gstreamer --python-bindings \
    --python-version "$(get_jetson_python_version)"
install_python_environment -n
install_pytorch_jetson
install_foxglove_sdk
install_mcap_cli
install_taplo
install_clang_tidy_cache
install_node
install_udev_rules
install_ds3231_rtc
install_pstore_ramoops
install_jetson_stability
install_jetson_clocks
install_uvcvideo_rt
install_dashboard_network || echo "Dashboard network not set up; see the message above."

build_cpp_project "$@"
"$PROJECT_ROOT/scripts/build_web.sh"
