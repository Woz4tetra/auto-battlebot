FROM node:24.24.0-bookworm-slim AS node

FROM stereolabs/zed:5.4.1-devel-cuda13.0-ubuntu24.04

ARG TENSORRT_VERSION=10.14.1.48-1+cuda13.0
ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-c"]

RUN apt-get update \
    && apt-get install -y --no-install-recommends \
    ca-certificates \
    ffmpeg \
    file \
    git \
    lsb-release \
    rsync \
    "libnvinfer-dev=${TENSORRT_VERSION}" \
    "libnvinfer-headers-dev=${TENSORRT_VERSION}" \
    "libnvinfer-plugin10=${TENSORRT_VERSION}" \
    "libnvinfer10=${TENSORRT_VERSION}" \
    "libnvonnxparsers10=${TENSORRT_VERSION}" \
    && apt-mark hold libnvinfer-dev libnvinfer-headers-dev libnvinfer-plugin10 libnvinfer10 libnvonnxparsers10 \
    && rm -f /usr/local/cuda/targets/x86_64-linux/lib/libnv{infer,onnxparser}* \
    /usr/local/cuda/targets/x86_64-linux/include/Nv{Infer,Onnx}*.h \
    && ldconfig

COPY install/install_opencv.sh /install/
RUN source /install/install_opencv.sh \
    && install_opencv --build-folder /tmp/opencv_build \
    && [ -n "$(opencv_installed_version)" ] \
    && rm -rf /tmp/opencv_build

COPY install/install_packages.sh install/base_packages.txt install/ubuntu_24_packages.txt /install/
RUN apt-get update \
    && source /install/install_packages.sh \
    && install_packages /install/base_packages.txt \
    && install_packages /install/ubuntu_24_packages.txt

COPY .llvm-version .protobuf-version /
COPY install/install_llvm_toolchain.sh install/install_protobuf.sh install/install_taplo.sh /install/
RUN apt-get update \
    && source /install/install_llvm_toolchain.sh \
    && source /install/install_protobuf.sh \
    && source /install/install_taplo.sh \
    && install_llvm_toolchain \
    && install_protobuf \
    && install_taplo

COPY --from=node /usr/local/bin/node /usr/local/bin/
COPY --from=node /usr/local/lib/node_modules /usr/local/lib/node_modules
RUN ln -s ../lib/node_modules/npm/bin/npm-cli.js /usr/local/bin/npm \
    && ln -s ../lib/node_modules/npm/bin/npx-cli.js /usr/local/bin/npx

ENV HOME=/home/ci
ENV USER=root
ENV PLATFORMIO_CORE_DIR=/home/ci/ci-data/platformio
RUN mkdir -p /home/ci
