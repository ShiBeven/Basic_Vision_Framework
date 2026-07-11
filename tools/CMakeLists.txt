cmake_minimum_required(VERSION 3.16)

add_library(tools OBJECT
    crc.cpp
    exiter.cpp
    extended_kalman_filter.cpp
    img_tools.cpp
    logger.cpp
    math_tools.cpp
    path.cpp
    pid.cpp
)

target_compile_definitions(tools PRIVATE
    SP_VISION_SOURCE_DIR="${PROJECT_SOURCE_DIR}"
    # 包名随顶层 project() 走，path.cpp 用它反推安装空间 share/<pkg> 目录。
    # 换项目时只改顶层 CMakeLists 的 project(名字)，底层框架无需改动。
    SP_VISION_PACKAGE_NAME="${PROJECT_NAME}"
)
target_include_directories(tools PRIVATE ${PROJECT_SOURCE_DIR}/io/serial/include)

# tools 直接使用 spdlog/fmt (logger)、Eigen (math/ekf)、OpenCV (img_tools/CV_PI)。
# 全部以 PUBLIC 显式链接，让任何复用 tools 的新项目自动继承这些依赖，
# 不必在每个可执行文件里重复 find_package/link，也避免 spdlog 非默认安装路径时链接失败。
target_link_libraries(tools PUBLIC
    yaml-cpp
    spdlog::spdlog
    fmt::fmt
    Eigen3::Eigen
    ${OpenCV_LIBS}
)
