cmake_minimum_required(VERSION 3.10)

project(rknn_glassobstacle_offline_vis)

# 解码/推理对齐 examples/yolov8_seg_glassobstacle（官方正确接码）
set(EXAMPLE_SRC_ROOT
    ${CMAKE_CURRENT_SOURCE_DIR}/../../../examples/yolov8_seg_glassobstacle/cpp
)

# 模型文件仍从玻璃业务工程安装
set(GLASS_MODEL_DIR
    ${CMAKE_CURRENT_SOURCE_DIR}/../../yolov8_glassobstacleSegmentProject/model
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

# dma / drm（example postprocess 依赖）
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/../../../3rdparty/allocator/dma)
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/../../../3rdparty/allocator/drm)

if (TARGET_SOC STREQUAL "rk1808" OR TARGET_SOC STREQUAL "rv1109" OR TARGET_SOC STREQUAL "rv1126")
    set(postprocess_file ${EXAMPLE_SRC_ROOT}/rknpu1/postprocess.cc)
    set(yolov8_seg_file ${EXAMPLE_SRC_ROOT}/rknpu1/yolov8_seg.cc)
else()
    set(postprocess_file ${EXAMPLE_SRC_ROOT}/rknpu2/postprocess.cc)
    set(yolov8_seg_file ${EXAMPLE_SRC_ROOT}/rknpu2/yolov8_seg.cc)
endif()

add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../../../3rdparty/ 3rdparty.out)
add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../../../utils/ utils.out)

set(CMAKE_INSTALL_RPATH "$ORIGIN/../lib")

add_executable(${PROJECT_NAME}
    src/main_offline_vis.cc
    ${postprocess_file}
    ${yolov8_seg_file}
)

target_include_directories(${PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${EXAMPLE_SRC_ROOT}
    ${CMAKE_CURRENT_SOURCE_DIR}/../../../3rdparty/timer
    ${LIBRKNNRT_INCLUDES}
    ${LIBTIMER_INCLUDES}
    ${OpenCV_INCLUDE_DIRS}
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

install(FILES
    ${GLASS_MODEL_DIR}/coco_80_labels_list.txt
    ${GLASS_MODEL_DIR}/glassobstacle-seg_v001_date_20261120_yolov8s_p0.85-r0.83-map0.76_release-20261123.rknn
    DESTINATION model
)
