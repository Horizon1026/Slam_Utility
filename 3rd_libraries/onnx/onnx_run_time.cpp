#include "onnx_run_time.h"

#include "slam_log_reporter.h"

#include "algorithm"

bool OnnxRuntime::Initialize(const Options &options) {
    *this = OnnxRuntime();
    const auto CreateSession = [&](bool enable_cuda) {
        static Ort::Env environment(ORT_LOGGING_LEVEL_WARNING, "OnnxRuntime");
        Ort::SessionOptions session_options;
        session_options.SetLogSeverityLevel(options.kLogSeverityLevel);
        session_options.SetGraphOptimizationLevel(ORT_ENABLE_EXTENDED);
        session_options.SetIntraOpNumThreads(options.kIntraOpNumThreads);
        if (enable_cuda) {
            OrtCUDAProviderOptions cuda_options {};
            cuda_options.device_id = options.kDeviceId;
            cuda_options.cudnn_conv_algo_search = OrtCudnnConvAlgoSearchHeuristic;
            session_options.AppendExecutionProvider_CUDA(cuda_options);
        }
        session_ = Ort::Session(environment, options.kModelFileNameWithPath.c_str(), session_options);
        using_cuda_ = enable_cuda;
    };

    if (options.kEnableCuda) {
        try {
            CreateSession(true);
        } catch (const Ort::Exception &e) {
            ReportWarn("[OnnxRuntime] CUDA session failed, retrying on CPU. " << e.what());
        }
    }

    try {
        if (!session_) {
            CreateSession(false);
        }
        Ort::AllocatorWithDefaultOptions allocator;
        for (size_t i = 0; i < session_.GetInputCount(); ++i) {
            input_names_.emplace_back(session_.GetInputNameAllocated(i, allocator).get());
            inputs_.emplace_back(nullptr);
        }
        for (size_t i = 0; i < session_.GetOutputCount(); ++i) {
            output_names_.emplace_back(session_.GetOutputNameAllocated(i, allocator).get());
        }
        for (const auto &name: input_names_) {
            input_name_ptrs_.push_back(name.c_str());
        }
        for (const auto &name: output_names_) {
            output_name_ptrs_.push_back(name.c_str());
        }
    } catch (const Ort::Exception &e) {
        ReportError("[OnnxRuntime] Failed to load " << options.kModelFileNameWithPath << ". " << e.what());
        *this = OnnxRuntime();
        return false;
    }
    ReportInfo("[OnnxRuntime] Loaded " << options.kModelFileNameWithPath << (using_cuda_ ? " on CUDA." : " on CPU."));
    return true;
}

float *OnnxRuntime::PrepareInput(std::string_view name, const std::vector<int64_t> &shape) {
    if (!session_) {
        ReportError("[OnnxRuntime] Initialize the session before setting an input.");
        return nullptr;
    }
    const auto it = std::find(input_names_.begin(), input_names_.end(), name);
    if (it == input_names_.end()) {
        ReportError("[OnnxRuntime] Unknown input " << name);
        return nullptr;
    }
    const size_t index = it - input_names_.begin();
    auto &tensor = inputs_[index];
    if (std::any_of(shape.begin(), shape.end(), [](int64_t dim) {
            return dim <= 0;
        })) {
        tensor = Ort::Value(nullptr);
        return nullptr;
    }
    try {
        if (!tensor || tensor.GetTensorTypeAndShapeInfo().GetShape() != shape) {
            const auto type = session_.GetInputTypeInfo(index);
            const auto info = type.GetTensorTypeAndShapeInfo();
            if (!info || info.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT) {
                tensor = Ort::Value(nullptr);
                ReportError("[OnnxRuntime] Expected a float tensor for " << name);
                return nullptr;
            }
            const auto dims = info.GetShape();
            if (!std::equal(dims.begin(), dims.end(), shape.begin(), shape.end(), [](int64_t dim, int64_t n) {
                    return dim < 0 || dim == n;
                })) {
                tensor = Ort::Value(nullptr);
                ReportError("[OnnxRuntime] Unexpected shape for " << name);
                return nullptr;
            }
            Ort::AllocatorWithDefaultOptions allocator;
            tensor = Ort::Value::CreateTensor<float>(allocator, shape.data(), shape.size());
        }
        return tensor.GetTensorMutableData<float>();
    } catch (const Ort::Exception &e) {
        tensor = Ort::Value(nullptr);
        ReportError("[OnnxRuntime] Failed to prepare " << name << ". " << e.what());
        return nullptr;
    }
}

bool OnnxRuntime::SetInput(std::string_view name, const GrayImage &image) {
    float *data = PrepareInput(name, {1, 1, image.data() ? image.rows() : 0, image.cols()});
    RETURN_FALSE_IF(data == nullptr);
    Eigen::Map<MatImgF> input(data, image.rows(), image.cols());
    input = Eigen::Map<const MatImg>(image.data(), image.rows(), image.cols()).cast<float>() / 255.0f;
    return true;
}

bool OnnxRuntime::SetInput(std::string_view name, const RgbImage &image) {
    float *data = PrepareInput(name, {1, 3, image.data() ? image.rows() : 0, image.cols()});
    RETURN_FALSE_IF(data == nullptr);
    const int64_t pixels = static_cast<int64_t>(image.rows()) * image.cols();
    Eigen::Map<MatImgF> input(data, 3, pixels);
    input = Eigen::Map<const MatImg>(image.data(), pixels, 3).transpose().cast<float>() / 255.0f;
    return true;
}

bool OnnxRuntime::SetInput(std::string_view name, std::span<const float> values) {
    float *data = PrepareInput(name, {1, static_cast<int64_t>(values.size())});
    RETURN_FALSE_IF(data == nullptr);
    std::copy(values.begin(), values.end(), data);
    return true;
}

bool OnnxRuntime::SetInput(std::string_view name, const Eigen::Ref<const MatImgF> &matrix) {
    float *data = PrepareInput(name, {1, matrix.rows(), matrix.cols()});
    RETURN_FALSE_IF(data == nullptr);
    Eigen::Map<MatImgF>(data, matrix.rows(), matrix.cols()) = matrix;
    return true;
}

bool OnnxRuntime::Inference() {
    outputs_.clear();
    if (!session_ || std::any_of(inputs_.begin(), inputs_.end(), [](const auto &input) {
            return !input;
        })) {
        ReportError("[OnnxRuntime] Missing session or input tensor.");
        return false;
    }
    try {
        outputs_ = session_.Run(Ort::RunOptions {nullptr}, input_name_ptrs_.data(), inputs_.data(), inputs_.size(), output_name_ptrs_.data(),
                                output_name_ptrs_.size());
    } catch (const Ort::Exception &e) {
        ReportError("[OnnxRuntime] Inference failed. " << e.what());
        return false;
    }
    return true;
}

template <typename T>
bool OnnxRuntime::GetOutput(std::string_view name, Output<T> &matrices) const {
    matrices.clear();
    const auto it = std::find(output_names_.begin(), output_names_.end(), name);
    if (it == output_names_.end() || outputs_.empty()) {
        ReportError("[OnnxRuntime] Missing output " << name);
        return false;
    }
    try {
        const auto &tensor = outputs_[it - output_names_.begin()];
        if (!tensor.IsTensor()) {
            ReportError("[OnnxRuntime] Expected a tensor for " << name);
            return false;
        }
        const auto info = tensor.GetTensorTypeAndShapeInfo();
        if (info.GetElementType() != Ort::TypeToTensorType<T>::type) {
            ReportError("[OnnxRuntime] Unexpected data type for " << name);
            return false;
        }
        const auto shape = info.GetShape();
        const int64_t cols = shape.empty() ? 1 : shape.back();
        const int64_t rows = shape.size() < 2 ? 1 : shape[shape.size() - 2];
        int64_t planes = 1;
        for (size_t i = 0; i + 2 < shape.size(); ++i) {
            planes *= shape[i];
        }
        const T *data = tensor.GetTensorData<T>();
        matrices.reserve(planes);
        for (int64_t i = 0; i < planes; ++i) {
            matrices.emplace_back(data, rows, cols);
            if (rows && cols) {
                data += rows * cols;
            }
        }
    } catch (const Ort::Exception &e) {
        ReportError("[OnnxRuntime] Failed to read " << name << ". " << e.what());
        return false;
    }
    return true;
}

template bool OnnxRuntime::GetOutput<float>(std::string_view, Output<float> &) const;
template bool OnnxRuntime::GetOutput<double>(std::string_view, Output<double> &) const;
template bool OnnxRuntime::GetOutput<int32_t>(std::string_view, Output<int32_t> &) const;
template bool OnnxRuntime::GetOutput<int64_t>(std::string_view, Output<int64_t> &) const;
