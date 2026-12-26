aux_source_directory( . AUX_SRC_IMPLOT )

# Add dependence imgui.
if( NOT TARGET lib_imgui_glfw_opengl )
    add_subdirectory( ../imgui ${CMAKE_CURRENT_BINARY_DIR}/lib_imgui_glfw_opengl )
endif()

add_library( lib_implot ${AUX_SRC_IMPLOT} )
target_include_directories( lib_implot PUBLIC . )
target_link_libraries( lib_implot
    lib_imgui_glfw_opengl
)
