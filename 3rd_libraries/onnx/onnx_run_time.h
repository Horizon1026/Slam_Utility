#ifndef _ONNX_RUN_TIME_H_
#define _ONNX_RUN_TIME_H_

#include "basic_type.h"
#include "datatype_image.h"
#include "onnxruntime_cxx_api.h"
#include "slam_operations.h"

#include "span"
#include "string"
#include "string_view"
#include "vector"

class OnnxRuntime {

public:
    struct Options {
        std::string kModelFileNameWithPath;
        bool kEnableCuda = true;
        int32_t kDeviceId = 0;
        int32_t kIntraOpNumThreads = 4;
        OrtLoggingLevel kLogSeverityLevel = ORT_LOGGING_LEVEL_ERROR;
    };

    template <typename T>
    using Output = std::vector<Eigen::Map<const TMatImg<T>>>;

    bool Initialize(const Options &options);
    bool SetInput(std::string_view name, const GrayImage &image);
    bool SetInput(std::string_view name, const RgbImage &image);
    bool SetInput(std::string_view name, std::span<const float> values);
    bool SetInput(std::string_view name, const Eigen::Ref<const MatImgF> &matrix);
    template <int32_t N>
    bool SetInput(std::string_view name, const std::vector<TVec<float, N>> &vectors) {
        static_assert(N > 0);
        float *data = PrepareInput(name, {1, static_cast<int64_t>(vectors.size()), N});
        RETURN_FALSE_IF(data == nullptr);
        Eigen::Map<MatImgF> input(data, vectors.size(), N);
        for (size_t i = 0; i < vectors.size(); ++i) {
            input.row(i) = vectors[i].transpose();
        }
        return true;
    }

    bool Inference();

    // Output maps borrow the session's buffers until the next inference or initialization.
    template <typename T>
    bool GetOutput(std::string_view name, Output<T> &matrices) const;

    bool using_cuda() const { return using_cuda_; }
    const std::vector<std::string> &input_names() const { return input_names_; }
    const std::vector<std::string> &output_names() const { return output_names_; }

private:
    float *PrepareInput(std::string_view name, const std::vector<int64_t> &shape);

    Ort::Session session_ {nullptr};
    bool using_cuda_ = false;
    std::vector<std::string> input_names_;
    std::vector<std::string> output_names_;
    std::vector<const char *> input_name_ptrs_;
    std::vector<const char *> output_name_ptrs_;
    std::vector<Ort::Value> inputs_;
    std::vector<Ort::Value> outputs_;
};

#endif  // end of _ONNX_RUN_TIME_H_
