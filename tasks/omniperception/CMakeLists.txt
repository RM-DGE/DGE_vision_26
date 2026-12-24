cmake_minimum_required(VERSION 3.16)

set(OpenVINO_DIR "/opt/intel/openvino_2024.6.0/runtime/cmake")

find_package(OpenVINO REQUIRED COMPONENTS Runtime)

# OBJECT 库：只生成目标文件，不单独产出 .a/.so
add_library(omniperception OBJECT
    decider.cpp
    perceptron.cpp
    visualizer.cpp
)
target_link_libraries(omniperception openvino::runtime)
