cmake_minimum_required(VERSION 3.10)

project(rknn_glassobstacle_offline_vis)

# 复用玻璃障碍物工程源码（不复制业务逻辑）
set(GLASS_SRC_ROOT
    ${CMAKE_CURRENT_SOURCE_DIR}/../../yolov8_glassobstacleSegmentProject/cpp
)

if (ENABLE_ASAN)
    message(STATUS "BUILD WITH ADDRESS SANITIZER")
    set(CMAKE_C_FLAGS_DEBUG "${CMAKE_C_FLAGS_DEBUG} -fno-omit-frame-pointer -fsanitize=address")
    set(CMAKE_CXX_FLAGS_DEBUG "${CMAKE_CXX_FLAGS_DEBUG} -fno-omit-frame-pointer -fsanitize=address")
    set(CMAKE_LINKER_FLAGS_DEBUG "${CMAKE_LINKER_FLAGS_DEBUG} -fno-omit-frame-pointer -fsanitize=address")
endif ()

if(ANDROID)
    set(OpenCV_DIR
        ${CMAKE_CURRENT_SOURCE_DIR}/../../../3rdparty/opencv/opencv-android-sdk-build/sdk/native/jni/abi-arm64-v8a
    )
else()
    set(OpenCV_DIR
        ${CMAKE_CURRENT_SOURCE_DIR}/../../../3rdparty/opencv/opencv-linux-aarch64/share/OpenCV
    )
endif()

find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)

set(rknpu_yolov8_file ${GLASS_SRC_ROOT}/src/rknpu2/yolov8_detect.cc)

if (TARGET_SOC STREQUAL "rv1106" OR TARGET_SOC STREQUAL "rv1103")
    add_definitions(-DRV1106_1103)
    set(rknpu_yolov8_file ${GLASS_SRC_ROOT}/src/rknpu2/yolov8_rv1106_1103.cc)
    include_directories(${CMAKE_CURRENT_SOURCE_DIR}/../../../3rdparty/allocator/dma)
endif()

if (TARGET_SOC STREQUAL "rk1808" OR TARGET_SOC STREQUAL "rv1109" OR TARGET_SOC STREQUAL "rv1126")
    add_definitions(-DRKNPU1)
    set(rknpu_yolov8_file ${GLASS_SRC_ROOT}/src/rknpu1/yolov8.cc)
endif()

add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../../../3rdparty/ 3rdparty.out)
add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../../../utils/ utils.out)

set(CMAKE_INSTALL_RPATH "$ORIGIN/../lib")

add_executable(${PROJECT_NAME}
    src/main_offline_vis.cc
    ${GLASS_SRC_ROOT}/src/postprocess.cc
    ${GLASS_SRC_ROOT}/src/transform_coordinates.cc
    ${rknpu_yolov8_file}
)

target_include_directories(${PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${GLASS_SRC_ROOT}
    ${GLASS_SRC_ROOT}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/../../../3rdparty/timer
    ${LIBRKNNRT_INCLUDES}
    ${OpenCV_INCLUDE_DIRS}
    ${EIGEN3_INCLUDE_DIRS}
)

target_link_libraries(${PROJECT_NAME}
    imageutils
    fileutils
    imagedrawing
    ${OpenCV_LIBS}
    ${LIBRKNNRT}
    dl
)

if (CMAKE_SYSTEM_NAME STREQUAL "Android")
    target_link_libraries(${PROJECT_NAME} log)
endif()

if (CMAKE_SYSTEM_NAME STREQUAL "Linux")
    set(THREADS_PREFER_PTHREAD_FLAG ON)
    find_package(Threads REQUIRED)
    target_link_libraries(${PROJECT_NAME} Threads::Threads)
endif()

install(TARGETS ${PROJECT_NAME} DESTINATION .)
install(FILES ${CMAKE_CURRENT_SOURCE_DIR}/../config/cfg.txt DESTINATION config)

# 从玻璃工程安装真实模型文件（避免软链接打包到板端失效）
set(GLASS_MODEL_DIR
    ${CMAKE_CURRENT_SOURCE_DIR}/../../yolov8_glassobstacleSegmentProject/model
)
install(FILES
    ${GLASS_MODEL_DIR}/coco_80_labels_list.txt
    ${GLASS_MODEL_DIR}/glassobstacle-seg_v001_date_20261120_yolov8s_p0.85-r0.83-map0.76_release-20261123.rknn
    DESTINATION model
)
