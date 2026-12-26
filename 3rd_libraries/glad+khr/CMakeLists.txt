add_library( lib_glad_khr glad.c )
target_include_directories( lib_glad_khr PUBLIC . )
# GLAD supplies the OpenGL declarations even when GLFW is included first.
target_compile_definitions( lib_glad_khr PUBLIC GLFW_INCLUDE_NONE )

# This glad.h includes GLFW/glfw3.h, so consumers need GLFW as well.
if( "${COMPILE_ENV}" STREQUAL "windows" )
    target_include_directories( lib_glad_khr PUBLIC "E:/glfw-3.3.8.bin.WIN64/include" )
    target_link_libraries( lib_glad_khr PUBLIC "E:/glfw-3.3.8.bin.WIN64/lib-mingw-w64/glfw3.dll" )
else()
    target_link_libraries( lib_glad_khr PUBLIC glfw ${CMAKE_DL_LIBS} )
endif()
