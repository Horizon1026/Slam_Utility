# OnnxRuntime

`lib_onnx_run_time_for_cxx` 封装 ONNX Runtime 的 C++ 会话。每个实例管理一个模型、输入缓冲和最近一次推理的输出。

## 编译和运行

本仓库使用 ONNX Runtime 1.20.1 验证。安装目录下需包含 `include/onnxruntime_cxx_api.h` 和 `lib/libonnxruntime.so`。在 Slam_Utility 仓库根目录执行

```bash
cmake -S . -B build -DONNXRUNTIME_ROOT_PATH="$HOME/Desktop/dependence/onnxruntime-linux-x64-gpu-1.20.1"
cmake --build build --target test_onnx --parallel
cd build
./test_onnx --headless
```

默认尝试 CUDA 设备 0，创建 CUDA 会话失败时会重新创建 CPU 会话。可通过 `kDeviceId` 指定设备，或将 `kEnableCuda` 设为 `false` 直接使用 CPU。用 `using_cuda()` 查询当前会话是否启用了 CUDA。部分模型仅能在特定后端运行，调用方应检查推理返回值。

## 会话日志

`OnnxRuntime::Options::kLogSeverityLevel` 默认为 `ORT_LOGGING_LEVEL_ERROR`，只显示 ONNX Runtime 会话的错误和致命错误。需要查看节点分配警告时，在 `Initialize()` 前将对应实例的级别设为 `ORT_LOGGING_LEVEL_WARNING`。

```cpp
detector.options().onnx.kLogSeverityLevel = ORT_LOGGING_LEVEL_WARNING;
matcher.options().onnx.kLogSeverityLevel = ORT_LOGGING_LEVEL_ERROR;
```

各会话独立配置。封装层仍会报告 CUDA 回退和推理失败。

## 接口

- `Initialize(options)` 加载模型并缓存输入、输出名称。通过 `input_names()` 和 `output_names()` 查看名称。
- `SetInput(name, data)` 将数据写入实例持有的 float 缓冲区。灰度和 RGB 图像转为归一化到 [0, 1] 的 NCHW 张量，浮点分数序列转为 [1, N] 张量，矩阵和定长向量数组转为 [1, 行数, 列数] 张量。
- `Inference()` 使用当前输入执行推理。输入尺寸不变时复用缓冲区，推理失败时清空输出。
- `GetOutput(name, maps)` 按类型读取只读的 Eigen 矩阵视图，支持 float、double、int32_t 和 int64_t。最后两维对应行列，前面的维度按顺序展开为多张矩阵，一维张量映射为行向量。

输出视图在下次推理、重新初始化或实例销毁后失效。跨帧保留数据时，应先复制到自己的矩阵中。完整示例见 [test_onnx.cpp](../../test/test_onnx.cpp)。
