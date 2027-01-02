# Add all relative components of slam utility.
set( SLAM_UTILITY_PATH ${PROJECT_SOURCE_DIR}/../Slam_Utility )
if( NOT TARGET lib_slam_utility_basic_type )
    add_subdirectory( ${SLAM_UTILITY_PATH}/src/basic_type ${PROJECT_SOURCE_DIR}/build/lib_slam_utility_basic_type )
endif()
if( NOT TARGET lib_slam_utility_operate )
    add_subdirectory( ${SLAM_UTILITY_PATH}/src/operate ${PROJECT_SOURCE_DIR}/build/lib_slam_utility_operate )
endif()
if( NOT TARGET lib_slam_utility_log )
    add_subdirectory( ${SLAM_UTILITY_PATH}/src/log ${PROJECT_SOURCE_DIR}/build/lib_slam_utility_log )
endif()

# Add all relative components of slam utility data type.
if( NOT TARGET lib_image )
    add_subdirectory( ${SLAM_UTILITY_PATH}/src/data_type/image ${PROJECT_SOURCE_DIR}/build/lib_image )
endif()

# Package target lib_onnx_run_time_for_cxx.
aux_source_directory( . AUX_SRC_LIB_ONNX_RUN_TIME_FOR_CXX )
add_library( lib_onnx_run_time_for_cxx STATIC
    ${AUX_SRC_LIB_ONNX_RUN_TIME_FOR_CXX}
)
target_link_libraries( lib_onnx_run_time_for_cxx
    lib_slam_utility_basic_type
    lib_slam_utility_operate
    lib_slam_utility_log
    lib_image
    -lonnxruntime
)

target_include_directories( lib_onnx_run_time_for_cxx PUBLIC . )
find_path( ONNXRUNTIME_ROOT_PATH include/onnxruntime_cxx_api.h
    HINTS
        ENV ONNXRUNTIME_ROOT_PATH
        "$ENV{HOME}/Desktop/dependence/onnxruntime-linux-x64-gpu-1.20.1"
        "$ENV{HOME}/dependence/onnxruntime-linux-x64-gpu-1.20.1"
        "$ENV{HOME}/Desktop/dependence/onnxruntime-linux-x64-gpu-1.20.0"
)
if( ONNXRUNTIME_ROOT_PATH )
    target_include_directories( lib_onnx_run_time_for_cxx PUBLIC "${ONNXRUNTIME_ROOT_PATH}/include" )
    target_link_directories( lib_onnx_run_time_for_cxx PUBLIC "${ONNXRUNTIME_ROOT_PATH}/lib" )
endif()
