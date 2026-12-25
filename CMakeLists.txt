cmake_minimum_required(VERSION 3.14)
project(auto_battlebot)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(BUILD_TESTING "Build tests" OFF)

option(BUILD_DEBUG "Build with debug flags" OFF)

if(BUILD_TESTING)
    message("Building tests")
endif()

if(BUILD_DEBUG)
    message("Building with debug flags")
endif()
set(AUTO_BATTLEBOT_SANITIZER "none" CACHE STRING "Sanitizer for every target: none, address or thread")
set_property(CACHE AUTO_BATTLEBOT_SANITIZER PROPERTY STRINGS none address thread)
if(NOT AUTO_BATTLEBOT_SANITIZER MATCHES "^(none|address|thread)$")
    message(FATAL_ERROR
        "AUTO_BATTLEBOT_SANITIZER='${AUTO_BATTLEBOT_SANITIZER}' is invalid. Valid values: none, address, thread")
endif()
if(NOT AUTO_BATTLEBOT_SANITIZER STREQUAL "none")
    set(SANITIZER_FLAGS "-fsanitize=${AUTO_BATTLEBOT_SANITIZER}")
    if(AUTO_BATTLEBOT_SANITIZER STREQUAL "address")
        list(APPEND SANITIZER_FLAGS "-fsanitize=undefined")
    endif()
    list(TRANSFORM SANITIZER_FLAGS PREPEND "-Xcompiler=" OUTPUT_VARIABLE CUDA_SANITIZER_FLAGS)
    message("Building with ${SANITIZER_FLAGS}")
    add_compile_options(
        "$<$<COMPILE_LANGUAGE:CXX>:${SANITIZER_FLAGS}>"
        "$<$<COMPILE_LANGUAGE:CXX>:-fno-omit-frame-pointer>"
        "$<$<AND:$<COMPILE_LANGUAGE:CXX>,$<CXX_COMPILER_ID:GNU>>:-Wno-error=maybe-uninitialized>"
        "$<$<COMPILE_LANGUAGE:CUDA>:${CUDA_SANITIZER_FLAGS}>"
        "$<$<COMPILE_LANGUAGE:CUDA>:-Xcompiler=-fno-omit-frame-pointer>"
    )
    add_compile_definitions(AUTO_BATTLEBOT_SANITIZED)
    if(AUTO_BATTLEBOT_SANITIZER STREQUAL "thread")
        add_compile_definitions(AUTO_BATTLEBOT_THREAD_SANITIZED)
    elseif(AUTO_BATTLEBOT_SANITIZER STREQUAL "address")
        add_compile_definitions(PROTOBUF_MESSAGE_GLOBALS_TEMPORARY_OPTOUT)
    endif()
    add_link_options(${SANITIZER_FLAGS} -fno-omit-frame-pointer)
endif()


include(FetchContent)

FetchContent_Declare(
    tomlplusplus
    GIT_REPOSITORY https://github.com/marzer/tomlplusplus.git
    GIT_TAG v3.4.0
    GIT_SHALLOW TRUE
    UPDATE_DISCONNECTED TRUE
)

FetchContent_Declare(
    cli11
    GIT_REPOSITORY https://github.com/CLIUtils/CLI11.git
    GIT_TAG v2.4.1
    GIT_SHALLOW TRUE
    UPDATE_DISCONNECTED TRUE
)

FetchContent_Declare(
    magic_enum
    GIT_REPOSITORY https://github.com/Neargye/magic_enum.git
    GIT_TAG v0.9.6
    GIT_SHALLOW TRUE
    UPDATE_DISCONNECTED TRUE
)

FetchContent_Declare(
    crow
    GIT_REPOSITORY https://github.com/CrowCpp/Crow.git
    GIT_TAG v1.2.1.2
    GIT_SHALLOW TRUE
    UPDATE_DISCONNECTED TRUE
    SOURCE_SUBDIR include
)
FetchContent_Declare(
    asio
    GIT_REPOSITORY https://github.com/chriskohlhoff/asio.git
    GIT_TAG asio-1-30-2
    GIT_SHALLOW TRUE
    UPDATE_DISCONNECTED TRUE
    SOURCE_SUBDIR asio/include
)

FetchContent_Declare(
    mcap
    GIT_REPOSITORY https://github.com/foxglove/mcap.git
    GIT_TAG releases/cpp/v1.4.0
    GIT_SHALLOW TRUE
    UPDATE_DISCONNECTED TRUE
)

set(NLOHMANN_JSON_URL_OPTS)
if(CMAKE_VERSION VERSION_GREATER_EQUAL 3.24)
    set(NLOHMANN_JSON_URL_OPTS DOWNLOAD_EXTRACT_TIMESTAMP TRUE)
endif()
FetchContent_Declare(
    nlohmann_json
    URL https://github.com/nlohmann/json/releases/download/v3.11.3/json.tar.xz
    ${NLOHMANN_JSON_URL_OPTS}
)

FetchContent_Declare(
    spdlog
    GIT_REPOSITORY https://github.com/gabime/spdlog.git
    GIT_TAG v1.14.1
    GIT_SHALLOW TRUE
    UPDATE_DISCONNECTED TRUE
)
set(SPDLOG_BUILD_PIC ON CACHE BOOL "" FORCE)

if(BUILD_TESTING)
    FetchContent_Declare(
        googletest
        GIT_REPOSITORY https://github.com/google/googletest.git
        GIT_TAG v1.14.0
        GIT_SHALLOW TRUE
        UPDATE_DISCONNECTED TRUE
    )

    FetchContent_MakeAvailable(tomlplusplus cli11 magic_enum spdlog nlohmann_json googletest)
else()
    FetchContent_MakeAvailable(tomlplusplus cli11 magic_enum spdlog nlohmann_json)
endif()

FetchContent_MakeAvailable(mcap)
FetchContent_MakeAvailable(crow asio)
add_library(mcap_reader STATIC "${CMAKE_CURRENT_SOURCE_DIR}/src/rgbd_camera/mcap_impl.cpp")
set_target_properties(mcap_reader PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(mcap_reader SYSTEM PUBLIC "${mcap_SOURCE_DIR}/cpp/mcap/include")
target_compile_options(mcap_reader PRIVATE -w)
find_package(PkgConfig REQUIRED)
pkg_check_modules(LZ4 REQUIRED IMPORTED_TARGET liblz4)
pkg_check_modules(ZSTD REQUIRED IMPORTED_TARGET libzstd)
target_link_libraries(mcap_reader PUBLIC PkgConfig::LZ4 PkgConfig::ZSTD)

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")
find_package(Threads REQUIRED)
find_package(OpenCV 4.10 REQUIRED COMPONENTS core imgproc highgui dnn objdetect calib3d)
find_package(Eigen3 REQUIRED)

FetchContent_Declare(
    rtneural
    GIT_REPOSITORY https://github.com/jatinchowdhury18/RTNeural.git
    GIT_TAG 95c3c0f987a6fe903e7eec71e797405dbed7caf7
    GIT_SUBMODULES ""
    SOURCE_SUBDIR populate-only
    UPDATE_DISCONNECTED TRUE
)
FetchContent_MakeAvailable(rtneural)
add_library(rtneural INTERFACE)
target_include_directories(rtneural SYSTEM INTERFACE "${rtneural_SOURCE_DIR}")
target_compile_definitions(rtneural INTERFACE
    RTNEURAL_USE_EIGEN=1
    RTNEURAL_DEFAULT_ALIGNMENT=16
    RTNEURAL_NAMESPACE=RTNeural
)
target_link_libraries(rtneural INTERFACE Eigen3::Eigen)
find_package(PCL REQUIRED COMPONENTS common sample_consensus)

find_package(PkgConfig REQUIRED)
pkg_check_modules(FFMPEG REQUIRED IMPORTED_TARGET libavcodec libavutil libswscale)
pkg_check_modules(GST IMPORTED_TARGET gstreamer-1.0 gstreamer-app-1.0)

include(cmake/ZedProbe.cmake)
message(STATUS "BUILD_WITH_ZED: ${BUILD_WITH_ZED}")
set(CUDA_USE_STATIC_CUDA_RUNTIME ON CACHE BOOL "Link the static CUDA runtime" FORCE)
find_package(CUDA REQUIRED)
find_package(TensorRT REQUIRED)

if(NOT CMAKE_CUDA_COMPILER)
    set(CMAKE_CUDA_COMPILER "${CUDA_TOOLKIT_ROOT_DIR}/bin/nvcc")
endif()
set(CMAKE_CUDA_RUNTIME_LIBRARY Static)
if(NOT DEFINED CMAKE_CUDA_ARCHITECTURES)
    if(CMAKE_SYSTEM_PROCESSOR STREQUAL "aarch64")
        set(CMAKE_CUDA_ARCHITECTURES 87)
    else()
        set(CMAKE_CUDA_ARCHITECTURES 86-real 89)
    endif()
endif()
enable_language(CUDA)
set(CMAKE_CUDA_STANDARD 17)
set(CMAKE_CUDA_STANDARD_REQUIRED ON)

if(BUILD_WITH_ZED)
    include_directories(SYSTEM ${ZED_INCLUDE_DIRS})
endif()
include_directories(SYSTEM ${CUDA_INCLUDE_DIRS})
include_directories(SYSTEM ${TensorRT_INCLUDE_DIRS})
include_directories(SYSTEM ${PCL_INCLUDE_DIRS})
include_directories(SYSTEM ${OpenCV_INCLUDE_DIRS})
include_directories(SYSTEM ${EIGEN3_INCLUDE_DIRS})

set(FOXGLOVE_SDK_DIR "${CMAKE_CURRENT_SOURCE_DIR}/third_party/foxglove")
if(NOT EXISTS "${FOXGLOVE_SDK_DIR}/include/foxglove/schemas.hpp")
    message(FATAL_ERROR
        "Foxglove SDK not found at ${FOXGLOVE_SDK_DIR}. Run install/install_foxglove_sdk.sh")
endif()
file(GLOB FOXGLOVE_SDK_SOURCES CONFIGURE_DEPENDS
    "${FOXGLOVE_SDK_DIR}/src/*.cpp"
    "${FOXGLOVE_SDK_DIR}/src/server/*.cpp"
)
add_library(foxglove_sdk STATIC ${FOXGLOVE_SDK_SOURCES})
set_target_properties(foxglove_sdk PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(foxglove_sdk SYSTEM PUBLIC "${FOXGLOVE_SDK_DIR}/include")
target_compile_options(foxglove_sdk PRIVATE -w -O2)
target_link_libraries(foxglove_sdk PUBLIC
    "${FOXGLOVE_SDK_DIR}/lib/libfoxglove.a"
    Threads::Threads
    ${CMAKE_DL_LIBS}
    m
)

include_directories(${CMAKE_CURRENT_SOURCE_DIR}/include)

if(BUILD_WITH_ZED)
    link_directories(${ZED_LIBRARY_DIR})
endif()
link_directories(${CUDA_LIBRARY_DIRS})

file(GLOB_RECURSE AUTO_BATTLEBOT_SOURCES CONFIGURE_DEPENDS
    "src/*.cpp"
    "src/**/*.cpp"
    "src/*.cu"
    "src/**/*.cu"
)
list(FILTER AUTO_BATTLEBOT_SOURCES EXCLUDE REGEX ".*main\\.cpp$")
list(FILTER AUTO_BATTLEBOT_SOURCES EXCLUDE REGEX ".*/rgbd_camera/mcap_impl\\.cpp$")
if(NOT BUILD_WITH_ZED)
    list(FILTER AUTO_BATTLEBOT_SOURCES EXCLUDE REGEX ".*/rgbd_camera/zed_.*\\.cpp$")
    list(FILTER AUTO_BATTLEBOT_SOURCES EXCLUDE REGEX ".*/rgbd_camera/svo_recorder\\.cpp$")
    list(FILTER AUTO_BATTLEBOT_SOURCES EXCLUDE REGEX ".*/field_filter/point_cloud_.*\\.cpp$")
endif()

set(JETSON_MMAPI_DIR "/usr/src/jetson_multimedia_api" CACHE PATH "Jetson Multimedia API root")
find_path(JETSON_MMAPI_INCLUDE_DIR NvJpegEncoder.h
    PATHS "${JETSON_MMAPI_DIR}/include" NO_DEFAULT_PATH)
find_library(L4T_NVJPEG_LIBRARY nvjpeg
    PATHS /usr/lib/aarch64-linux-gnu/nvidia /usr/lib/aarch64-linux-gnu/tegra NO_DEFAULT_PATH)
find_library(L4T_NVBUFSURFACE_LIBRARY nvbufsurface
    PATHS /usr/lib/aarch64-linux-gnu/nvidia /usr/lib/aarch64-linux-gnu/tegra NO_DEFAULT_PATH)
list(FILTER AUTO_BATTLEBOT_SOURCES EXCLUDE REGEX ".*/viz/nvjpg_plugin/.*")
if(JETSON_MMAPI_INCLUDE_DIR AND L4T_NVJPEG_LIBRARY AND AUTO_BATTLEBOT_SANITIZER STREQUAL "none")
    set(HAVE_NVJPG ON)
else()
    set(HAVE_NVJPG OFF)
    list(FILTER AUTO_BATTLEBOT_SOURCES EXCLUDE REGEX ".*/viz/nvjpg_jpeg_encoder\\.cpp$")
endif()
message(STATUS "NVJPG JPEG encoder: ${HAVE_NVJPG}")

if(NOT GST_FOUND)
    list(FILTER AUTO_BATTLEBOT_SOURCES EXCLUDE REGEX ".*/rgbd_camera/gst_h264_backend\\.cpp$")
endif()
message(STATUS "GStreamer H.264 encoder (nvv4l2h264enc): ${GST_FOUND}")

set(ESPNOW_PROTOCOL_DIR "${CMAKE_CURRENT_SOURCE_DIR}/firmware/shared/espnow_protocol/src")
list(APPEND AUTO_BATTLEBOT_SOURCES "${ESPNOW_PROTOCOL_DIR}/espnow_protocol.cpp")

file(READ "${CMAKE_CURRENT_SOURCE_DIR}/.protobuf-version" AUTO_BATTLEBOT_PROTOBUF_VERSION)
string(STRIP "${AUTO_BATTLEBOT_PROTOBUF_VERSION}" AUTO_BATTLEBOT_PROTOBUF_VERSION)
list(PREPEND CMAKE_PREFIX_PATH "/opt/protobuf-${AUTO_BATTLEBOT_PROTOBUF_VERSION}")
find_package(Protobuf ${AUTO_BATTLEBOT_PROTOBUF_VERSION}.0 EXACT CONFIG)
if(NOT Protobuf_FOUND)
    message(FATAL_ERROR "protobuf ${AUTO_BATTLEBOT_PROTOBUF_VERSION} not found in /opt/protobuf-${AUTO_BATTLEBOT_PROTOBUF_VERSION}. Run: bash install/install_protobuf.sh")
endif()
set(AUTO_BATTLEBOT_MSG_DIR "${CMAKE_CURRENT_BINARY_DIR}/msg")
file(MAKE_DIRECTORY "${AUTO_BATTLEBOT_MSG_DIR}")
file(GLOB_RECURSE AUTO_BATTLEBOT_PROTOS CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/proto/*.proto")
list(FILTER AUTO_BATTLEBOT_PROTOS EXCLUDE REGEX "/hello\\.proto$")
add_library(auto_battlebot_msg OBJECT ${AUTO_BATTLEBOT_PROTOS})
set_target_properties(auto_battlebot_msg PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_link_libraries(auto_battlebot_msg PUBLIC protobuf::libprotobuf)
target_include_directories(auto_battlebot_msg SYSTEM PUBLIC "${AUTO_BATTLEBOT_MSG_DIR}")
protobuf_generate(
    TARGET auto_battlebot_msg
    LANGUAGE cpp
    IMPORT_DIRS "${CMAKE_CURRENT_SOURCE_DIR}/proto"
    PROTOC_OUT_DIR "${AUTO_BATTLEBOT_MSG_DIR}"
)

add_library(auto_battlebot_lib SHARED
    ${AUTO_BATTLEBOT_SOURCES}
)
target_link_libraries(auto_battlebot_lib PUBLIC auto_battlebot_msg)
if(GST_FOUND)
    target_link_libraries(auto_battlebot_lib PUBLIC PkgConfig::GST)
    target_compile_definitions(auto_battlebot_lib PUBLIC AUTO_BATTLEBOT_HAVE_GSTREAMER)
endif()

if(HAVE_NVJPG)
    set(JETSON_MMAPI_CLASSES "${JETSON_MMAPI_DIR}/samples/common/classes")
    add_library(auto_battlebot_nvjpg MODULE
        src/viz/nvjpg_plugin/nvjpg_plugin.cpp
        "${JETSON_MMAPI_CLASSES}/NvJpegEncoder.cpp"
        "${JETSON_MMAPI_CLASSES}/NvBuffer.cpp"
        "${JETSON_MMAPI_CLASSES}/NvElement.cpp"
        "${JETSON_MMAPI_CLASSES}/NvElementProfiler.cpp"
        "${JETSON_MMAPI_CLASSES}/NvLogging.cpp"
    )
    set_target_properties(auto_battlebot_nvjpg PROPERTIES
        CXX_VISIBILITY_PRESET hidden VISIBILITY_INLINES_HIDDEN ON)
    target_include_directories(auto_battlebot_nvjpg PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/include")
    target_include_directories(auto_battlebot_nvjpg SYSTEM PRIVATE
        "${JETSON_MMAPI_INCLUDE_DIR}" "${JETSON_MMAPI_INCLUDE_DIR}/libjpeg-8b")
    set_source_files_properties(
        "${JETSON_MMAPI_CLASSES}/NvJpegEncoder.cpp"
        "${JETSON_MMAPI_CLASSES}/NvBuffer.cpp"
        "${JETSON_MMAPI_CLASSES}/NvElement.cpp"
        "${JETSON_MMAPI_CLASSES}/NvElementProfiler.cpp"
        "${JETSON_MMAPI_CLASSES}/NvLogging.cpp"
        PROPERTIES COMPILE_OPTIONS "-w")
    target_link_libraries(auto_battlebot_nvjpg PRIVATE "${L4T_NVJPEG_LIBRARY}" Threads::Threads)
    if(L4T_NVBUFSURFACE_LIBRARY)
        target_link_libraries(auto_battlebot_nvjpg PRIVATE "${L4T_NVBUFSURFACE_LIBRARY}")
    endif()
    add_dependencies(auto_battlebot_lib auto_battlebot_nvjpg)
    target_compile_definitions(auto_battlebot_lib PUBLIC AUTO_BATTLEBOT_HAVE_NVJPG
        AUTO_BATTLEBOT_NVJPG_PLUGIN="$<TARGET_FILE_NAME:auto_battlebot_nvjpg>")
endif()

add_custom_target(generate_git_version
    COMMAND ${CMAKE_COMMAND}
        -DGIT_SOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR}
        -DGIT_OUTPUT=${CMAKE_CURRENT_BINARY_DIR}/git_version.txt
        -P ${CMAKE_CURRENT_SOURCE_DIR}/cmake/git_version.cmake
    BYPRODUCTS ${CMAKE_CURRENT_BINARY_DIR}/git_version.txt
    COMMENT "Generating git version stamp"
)
set_target_properties(auto_battlebot_lib PROPERTIES
    OUTPUT_NAME auto_battlebot
    VERSION 1.0.0
    SOVERSION 1
)

target_include_directories(auto_battlebot_lib PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${ESPNOW_PROTOCOL_DIR}
)
target_link_libraries(auto_battlebot_lib PUBLIC
    foxglove_sdk
    tomlplusplus::tomlplusplus
    magic_enum::magic_enum
    Eigen3::Eigen
    ${OpenCV_LIBS}
    Threads::Threads
    PkgConfig::FFMPEG
    mcap_reader
    ${ZED_LIBRARIES}
    ${CUDA_LIBRARIES}
    ${TensorRT_LIBRARIES}
    ${PCL_LIBRARIES}
    spdlog::spdlog
    nlohmann_json::nlohmann_json
)
target_link_libraries(auto_battlebot_lib PRIVATE rtneural)

set(COMMON_COMPILE_FLAGS
    -Wall
    -Wextra
    -Werror
    -O2
)

set(DEBUG_COMPILE_FLAGS
    -g
)

set(RELEASE_COMPILE_FLAGS
    -DNDEBUG
)

if(BUILD_WITH_ZED)
    target_compile_definitions(auto_battlebot_lib PUBLIC BUILD_WITH_ZED)
endif()

set(CUDA_COMPILE_FLAGS
    -Xcompiler=-Wall,-Wextra,-Werror
    --Werror=all-warnings
)

if(BUILD_DEBUG)
    target_compile_options(auto_battlebot_lib PRIVATE
        "$<$<COMPILE_LANGUAGE:CXX>:${COMMON_COMPILE_FLAGS};${DEBUG_COMPILE_FLAGS}>"
        "$<$<COMPILE_LANGUAGE:CUDA>:${CUDA_COMPILE_FLAGS};${DEBUG_COMPILE_FLAGS}>"
    )
else()
    target_compile_options(auto_battlebot_lib PRIVATE
        "$<$<COMPILE_LANGUAGE:CXX>:${COMMON_COMPILE_FLAGS};${RELEASE_COMPILE_FLAGS}>"
        "$<$<COMPILE_LANGUAGE:CUDA>:${CUDA_COMPILE_FLAGS};${RELEASE_COMPILE_FLAGS}>"
    )
endif()

if(BUILD_DEBUG AND BUILD_WITH_ZED)
    set(ZED_SOURCES_COMPILED_WITHOUT_DEBUG_MACRO
        src/rgbd_camera/zed_rgbd_camera.hpp
        src/rgbd_camera/zed_rgbd_camera.cpp
        src/rgbd_camera/zed_device.cpp
        src/rgbd_camera/zed_svo_playback_camera.cpp
        src/rgbd_camera/zed_one_rgb_camera.cpp
        src/rgbd_camera/svo_recorder.cpp
        src/rgbd_camera/config.cpp
    )
    set_source_files_properties(${ZED_SOURCES_COMPILED_WITHOUT_DEBUG_MACRO}
        PROPERTIES COMPILE_FLAGS "-U_DEBUG")
endif()

add_executable(auto_battlebot
    src/main.cpp
)

target_link_libraries(auto_battlebot
    auto_battlebot_lib
    CLI11::CLI11
)
add_dependencies(auto_battlebot generate_git_version)

add_executable(viz_relay
    src/viz_relay/main.cpp
    src/viz/relay_app_link.cpp
)
target_include_directories(viz_relay PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_include_directories(viz_relay SYSTEM PRIVATE
    "${crow_SOURCE_DIR}/include"
    "${asio_SOURCE_DIR}/asio/include"
)
target_compile_definitions(viz_relay PRIVATE ASIO_STANDALONE ASIO_NO_DEPRECATED)
target_link_libraries(viz_relay
    foxglove_sdk
    CLI11::CLI11
    spdlog::spdlog
    Threads::Threads
)

add_executable(remote_protocol_dump
    tools/remote_protocol_dump.cpp
)
target_link_libraries(remote_protocol_dump auto_battlebot_lib)
target_compile_options(remote_protocol_dump PRIVATE ${COMMON_COMPILE_FLAGS})

add_executable(verify_mcap
    tools/verify_mcap.cpp
)
target_link_libraries(verify_mcap auto_battlebot_lib CLI11::CLI11)
target_compile_options(verify_mcap PRIVATE ${COMMON_COMPILE_FLAGS})

if(BUILD_DEBUG)
    target_compile_options(auto_battlebot PRIVATE
        ${COMMON_COMPILE_FLAGS}
        ${DEBUG_COMPILE_FLAGS}
    )
    target_compile_options(viz_relay PRIVATE
        ${COMMON_COMPILE_FLAGS}
        ${DEBUG_COMPILE_FLAGS}
    )
else()
    target_compile_options(auto_battlebot PRIVATE
        ${COMMON_COMPILE_FLAGS}
        ${RELEASE_COMPILE_FLAGS}
    )
    target_compile_options(viz_relay PRIVATE
        ${COMMON_COMPILE_FLAGS}
        ${RELEASE_COMPILE_FLAGS}
    )
endif()

add_custom_target(link_config_files ALL
    COMMAND ${CMAKE_COMMAND} -E rm -rf ${CMAKE_BINARY_DIR}/config
    COMMAND ${CMAKE_COMMAND} -E create_symlink
    ${CMAKE_SOURCE_DIR}/config
    ${CMAKE_BINARY_DIR}/config
    COMMENT "Linking config directory into build directory"
)
add_dependencies(auto_battlebot link_config_files)
foreach(nvjpeg_checked_target auto_battlebot viz_relay)
    add_custom_command(TARGET ${nvjpeg_checked_target} POST_BUILD
        COMMAND ${CMAKE_CURRENT_SOURCE_DIR}/scripts/check_no_nvjpeg_link.sh
            $<TARGET_FILE:${nvjpeg_checked_target}>
        COMMENT "Checking ${nvjpeg_checked_target} does not link libnvjpeg")
endforeach()

add_custom_command(TARGET auto_battlebot POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E create_symlink
    ${CMAKE_SOURCE_DIR}/data
    ${CMAKE_BINARY_DIR}/data
    COMMENT "Creating symlink to data directory"
)

set(AUTO_BATTLEBOT_PROTOBUF_LIBDIR "/opt/protobuf-${AUTO_BATTLEBOT_PROTOBUF_VERSION}/lib")
set(CMAKE_INSTALL_RPATH "\$ORIGIN/../lib;\$ORIGIN/../lib64;${AUTO_BATTLEBOT_PROTOBUF_LIBDIR}")
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH FALSE)
set_target_properties(auto_battlebot auto_battlebot_lib PROPERTIES INSTALL_RPATH "\$ORIGIN/../lib;\$ORIGIN/../lib64;${AUTO_BATTLEBOT_PROTOBUF_LIBDIR}")

install(TARGETS auto_battlebot auto_battlebot_lib viz_relay
    RUNTIME DESTINATION bin
    LIBRARY DESTINATION lib
)
if(HAVE_NVJPG)
    install(TARGETS auto_battlebot_nvjpg LIBRARY DESTINATION lib)
endif()
install(FILES ${CMAKE_CURRENT_BINARY_DIR}/git_version.txt DESTINATION bin)
install(DIRECTORY config/ DESTINATION share/auto_battlebot/config
    USE_SOURCE_PERMISSIONS
    FILES_MATCHING PATTERN "*.toml"
)

install(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/web/dist/ DESTINATION bin/web OPTIONAL)

if(BUILD_TESTING)
    enable_testing()

    file(GLOB_RECURSE AUTO_BATTLEBOT_TEST_SOURCES CONFIGURE_DEPENDS
        "tests/*.cpp"
        "tests/**/*.cpp"
    )

    add_executable(auto_battlebot_test
        ${AUTO_BATTLEBOT_TEST_SOURCES}
    )

    target_link_libraries(auto_battlebot_test
        GTest::gtest_main
        auto_battlebot_lib
    )

    string(REPLACE "." ";" EIGEN3_VERSION_PARTS "${Eigen3_VERSION}")
    list(GET EIGEN3_VERSION_PARTS 0 EIGEN3_WORLD)
    list(GET EIGEN3_VERSION_PARTS 1 EIGEN3_MAJOR)
    list(GET EIGEN3_VERSION_PARTS 2 EIGEN3_MINOR)
    target_link_libraries(auto_battlebot_test rtneural)
    add_dependencies(auto_battlebot_test link_config_files)
    target_compile_definitions(auto_battlebot_test PRIVATE
        SYSTEM_EIGEN_WORLD_VERSION=${EIGEN3_WORLD}
        SYSTEM_EIGEN_MAJOR_VERSION=${EIGEN3_MAJOR}
        SYSTEM_EIGEN_MINOR_VERSION=${EIGEN3_MINOR}
    )

    target_include_directories(auto_battlebot_test PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/tests
    )

    if(AUTO_BATTLEBOT_SANITIZER STREQUAL "address")
        set_source_files_properties(tests/msg/test_proto_schema.cpp PROPERTIES COMPILE_OPTIONS
            "-fno-sanitize=null,nonnull-attribute,returns-nonnull-attribute")
    endif()

    include(GoogleTest)
    if(NOT AUTO_BATTLEBOT_SANITIZER STREQUAL "none")
        gtest_discover_tests(auto_battlebot_test DISCOVERY_MODE PRE_TEST PROPERTIES TIMEOUT 300)
    else()
        gtest_discover_tests(auto_battlebot_test PROPERTIES TIMEOUT 300)
    endif()

    add_test(NAME ZedForcedWithoutSdkFailsAtConfigure
        COMMAND ${CMAKE_COMMAND}
            -S ${CMAKE_CURRENT_SOURCE_DIR}/tests/cmake_fixtures/zed_forced_without_sdk
            -B ${CMAKE_CURRENT_BINARY_DIR}/zed_forced_without_sdk
            -DBUILD_WITH_ZED=ON
            -DCMAKE_IGNORE_PATH=/usr/local/zed
            -DCMAKE_IGNORE_PREFIX_PATH=/usr/local/zed
            -DCMAKE_FIND_USE_PACKAGE_REGISTRY=OFF
            -DCMAKE_FIND_USE_SYSTEM_PACKAGE_REGISTRY=OFF)
    set_tests_properties(ZedForcedWithoutSdkFailsAtConfigure PROPERTIES
        PASS_REGULAR_EXPRESSION "Could not find a package configuration file provided by \"ZED\""
        FAIL_REGULAR_EXPRESSION "Configuring done")

    add_test(NAME CudaCompileFlagsAcceptedByNvcc
        COMMAND ${CMAKE_CUDA_COMPILER} ${CUDA_COMPILE_FLAGS} -O3 -c
            ${CMAKE_CURRENT_SOURCE_DIR}/tests/cmake_fixtures/cuda_flags/k.cu
            -o ${CMAKE_CURRENT_BINARY_DIR}/cuda_flags_k.o)
    set_tests_properties(CudaCompileFlagsAcceptedByNvcc PROPERTIES
        FAIL_REGULAR_EXPRESSION "nvcc fatal;nvcc warning")

    add_test(NAME NoNvjpegLink
        COMMAND ${CMAKE_CURRENT_SOURCE_DIR}/scripts/check_no_nvjpeg_link.sh
            $<TARGET_FILE:auto_battlebot_lib> $<TARGET_FILE:auto_battlebot_test>)
endif()

