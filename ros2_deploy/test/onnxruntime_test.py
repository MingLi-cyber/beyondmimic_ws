import torch
import torch.nn as nn


# 定义一个简单的模型
class SimpleModel(nn.Module):
    def forward(self, x):
        return x * 2.0  # 输出是输入的2倍


model = SimpleModel()
model.eval()

# 导出为 ONNX
dummy_input = torch.randn(1, 3, 224, 224)
torch.onnx.export(
    model,
    dummy_input,
    "test_model.onnx",
    input_names=["input_node"],
    output_names=["output_node"],
    opset_version=18,
)

print("模型已生成: test_model.onnx")
