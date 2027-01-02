#include "onnx_run_time.h"
#include "slam_log_reporter.h"
#include "slam_operations.h"
#include "tick_tock.h"
#include "visualizor_2d.h"

using namespace slam_utility;
using namespace slam_visualizor;

int main(int argc, char **argv) {
    const bool headless = argc > 1 && std::string(argv[1]) == "--headless";
    GrayImage image;
    OnnxRuntime runtime;
    RETURN_VALUE_IF(!Visualizor2D::LoadImage("../examples/image.png", image), 1);
    RETURN_VALUE_IF(!runtime.Initialize({"../examples/superpoint.onnx"}), 1);
    RETURN_VALUE_IF(!runtime.SetInput("input", image), 1);

    TickTock timer;
    for (int32_t i = 0; i < 6; ++i) {
        RETURN_VALUE_IF(!runtime.Inference(), 1);
        ReportInfo("Inference took " << timer.TockTickInMillisecond() << " ms.");
    }

    OnnxRuntime::Output<float> scores;
    OnnxRuntime::Output<float> descriptors;
    RETURN_VALUE_IF(!runtime.GetOutput("scores", scores), 1);
    RETURN_VALUE_IF(!runtime.GetOutput("descriptors", descriptors), 1);
    RETURN_VALUE_IF(scores.size() != 1 || descriptors.size() != 256, 1);
    RETURN_VALUE_IF(!scores.front().allFinite(), 1);

    if (!headless) {
        Visualizor2D::ShowImage("raw image", image);
        Visualizor2D::ShowMatrix("scores", scores.front(), 1, 1.0f, 1);
        for (int32_t i = 0; i < 2; ++i) {
            Visualizor2D::ShowMatrix("descriptors " + std::to_string(i), descriptors[i], 1, 1.0f, 8);
        }
        Visualizor2D::WaitKey(0);
    }
    return 0;
}
