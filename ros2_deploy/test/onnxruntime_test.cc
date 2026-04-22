#include <onnxruntime_cxx_api.h>
#include <iostream>
#include <numeric>
#include <vector>

int main() {
  // 0. 初始化环境
  Ort::Env env(ORT_LOGGING_LEVEL_WARNING, "TestOnnxRuntime");
  Ort::SessionOptions session_options;

  // 如果需要使用 CUDA，在这里添加:
  // OrtSessionOptionsAppendExecutionProvider_CUDA(session_options, 0);

  const char* model_path = "test_model.onnx";

  try {
    // 1. 创建 Session 加载模型
    std::cout << "正在加载模型: " << model_path << "..." << std::endl;
    Ort::Session session(env, model_path, session_options);

    // 2. 定义输入数据的 Shape (Batch=1, RGB=3, H=224, W=224)
    std::vector<int64_t> input_shape = {1, 3, 224, 224};
    size_t input_tensor_size = 1 * 3 * 224 * 224;

    // 3. 准备输入数据 (这里填充全 1.0f)
    std::vector<float> input_tensor_values(input_tensor_size);
    for (size_t i = 0; i < input_tensor_size; i++) {
      input_tensor_values[i] = 1.0f;
    }

    // 4. 获取输入输出节点的名称
    Ort::AllocatorWithDefaultOptions allocator;

    // 获取输入名称
    auto input_name = session.GetInputNameAllocated(0, allocator);
    const char* input_names[] = {input_name.get()};

    // 获取输出名称
    auto output_name = session.GetOutputNameAllocated(0, allocator);
    const char* output_names[] = {output_name.get()};

    // 5. 创建输入 Tensor 对象
    auto memory_info =
        Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
    Ort::Value input_tensor = Ort::Value::CreateTensor<float>(
        memory_info, input_tensor_values.data(), input_tensor_size,
        input_shape.data(), input_shape.size());

    // 6. 执行推理 (Run)
    std::cout << "开始推理..." << std::endl;
    auto output_tensors =
        session.Run(Ort::RunOptions{nullptr}, input_names, &input_tensor,
                    1,  // 输入数量
                    output_names,
                    1  // 输出数量
        );

    // 7. 处理输出结果
    float* floatarr = output_tensors[0].GetTensorMutableData<float>();

    // 验证结果: 输入是 1.0，模型是 x * 2.0，所以输出应该是 2.0
    std::cout << "推理完成! output[0] = " << floatarr[0] << std::endl;

    if (floatarr[0] == 2.0f) {
      std::cout << "测试成功: 结果正确。" << std::endl;
    } else {
      std::cout << "测试失败: 结果不符合预期。" << std::endl;
    }

  } catch (const Ort::Exception& e) {
    std::cerr << "ONNX Runtime 错误: " << e.what() << std::endl;
    return -1;
  }

  return 0;
}