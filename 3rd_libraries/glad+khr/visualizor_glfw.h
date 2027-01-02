#pragma once

#include "glad.h"
#include "slam_operations.h"

#include "cstdlib"

namespace slam_visualizor::glfw_support {

// Both visualizers use GLFW on the main thread and own independent contexts.
inline int window_count = 0;

inline void DestroyWindow(GLFWwindow *handle) {
    glfwMakeContextCurrent(nullptr);
    glfwDestroyWindow(handle);
    if (--window_count == 0) {
        glfwTerminate();
    }
}

inline GLFWwindow *CreateWindow(const char *title, int width, int height, bool resizable, bool gpu, GLFWerrorfun on_error, void (*cleanup)()) {
    if (window_count == 0) {
        glfwSetErrorCallback(on_error);
        RETURN_NULL_IF(!glfwInit());
    }

    glfwDefaultWindowHints();
    glfwWindowHint(GLFW_RESIZABLE, resizable ? GLFW_TRUE : GLFW_FALSE);
    if (gpu) {
        // The scene uses shaders and the fullscreen quad uses the compatibility profile.
        glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
        glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
        glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_COMPAT_PROFILE);
    }
    auto *handle = glfwCreateWindow(width, height, title, nullptr, nullptr);
    glfwDefaultWindowHints();
    if (!handle) {
        if (window_count == 0) {
            glfwTerminate();
        }
        return nullptr;
    }

    ++window_count;
    glfwMakeContextCurrent(handle);
    // Each visualizer registers its cleanup once, after driver initialization.
    if (!gladLoadGLLoader((GLADloadproc)glfwGetProcAddress) || (cleanup && std::atexit(cleanup) != 0)) {
        DestroyWindow(handle);
        return nullptr;
    }
    glfwSwapInterval(0);
    glfwShowWindow(handle);
    return handle;
}

}  // namespace slam_visualizor::glfw_support
