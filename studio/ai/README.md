# PanelNet 离线灯条检测模型

`panel.onnx` 是一个单类别全卷积网络，供 OpenCV DNN 在本地回放时标注二维像素框。推理只需要 C++ 和 OpenCV，无需 Python、在线服务或额外下载。每个回放会话使用一个 `ai::Model` 实例。

训练数据全部由 `train.py` 合成。固定种子 2020，默认 1,000 步，每步生成 32 张 64 × 48 的色差图块。正例包含一对竖直灯条，随机改变间距、倾斜、亮度和模糊程度。负例包括单灯条、散点和横向亮线。随机添加低对比度的背景色块，模拟画面偏色。训练未使用比赛录像或演示场景的截图。

## 输入与输出

- 输入为 8 位三通道 BGR 图像。缩放至 160 × 120 后，选红色时计算 `max(0, R - max(G, B)) / 255`，选蓝色时交换 R、B。模型接收形状为 `[1, 1, 120, 160]` 的 float32 张量。
- 输出为 `[1, 5, 30, 40]`。每个网格位置的五个值分别是前景 logit、中心横纵偏移和归一化宽高。具体解码见 [model.cpp](model.cpp)。模型分数经过 sigmoid，保留超过 0.70 的候选，以 0.35 的交并比阈值做非极大值抑制。最终的框裁剪到原图范围。
- 分数没有经过概率校准。模型只学习了有限尺寸和角度的发光图案。大幅倾斜、遮挡、反光、色偏和长宽比变化都可能导致误检或漏检。演示结果无法推算真实比赛录像中的精度。

## 重新训练

以下命令在仓库根目录执行，使用 Python 3.12 和 CPU。输出写到独立文件，保留仓库内的模型。

```bash
python3 -m venv .venv
. .venv/bin/activate
python -m pip install torch==2.6.0 --index-url https://download.pytorch.org/whl/cpu
python -m pip install numpy==2.3.5 opencv-python-headless==4.11.0.86 onnx==1.17.0
python studio/ai/train.py --output panel-retrained.onnx
```

脚本使用 ONNX opset 12 导出并检查模型结构，然后在一张测试图上对比 OpenCV 和 PyTorch 的输出。不同处理器或依赖版本可能产生数值差异。
