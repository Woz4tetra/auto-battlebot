#!/bin/bash
set -euo pipefail

dockerfile=docker/ci.Dockerfile
inputs=(
    "$dockerfile"
    .llvm-version
    .protobuf-version
    install/base_packages.txt
    install/install_llvm_toolchain.sh
    install/install_opencv.sh
    install/install_packages.sh
    install/install_protobuf.sh
    install/install_taplo.sh
    install/ubuntu_24_packages.txt
)
repository=auto-battlebot-ci
keep_images="${CI_KEEP_IMAGES:-3}"

delete_old_images() {
    docker image ls --format '{{.Tag}}' "$repository" | sed "/^$tag\$/d" | tail -n "+$keep_images" |
        while read -r old; do
            docker image rm "$repository:$old" || echo "Keeping $repository:$old: a job uses it"
        done
}

tag="$(cat "${inputs[@]}" | sha256sum | cut -c1-16)"
mkdir -p "$HOME/ci-data"
exec 9>"$HOME/ci-data/.image.lock"
flock 9
if docker image inspect "$repository:$tag" >/dev/null 2>&1; then
    echo "Using $repository:$tag"
else
    echo "Building $repository:$tag"
    tar -c "${inputs[@]}" | docker build --progress plain -t "$repository:$tag" -f "$dockerfile" -
    delete_old_images
fi
echo "image=$repository:$tag" >>"${GITHUB_OUTPUT:-/dev/stdout}"
