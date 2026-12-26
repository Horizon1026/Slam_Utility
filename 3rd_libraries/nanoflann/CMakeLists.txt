# The local NanoFlannKdTree alias uses Vec3 from basic_type.h.
if( NOT TARGET lib_slam_utility_basic_type )
    add_subdirectory( ../../src/basic_type ${CMAKE_CURRENT_BINARY_DIR}/lib_slam_utility_basic_type )
endif()

add_library( lib_nanoflann INTERFACE )
target_include_directories( lib_nanoflann INTERFACE ${CMAKE_CURRENT_SOURCE_DIR} )
target_link_libraries( lib_nanoflann INTERFACE lib_slam_utility_basic_type )
