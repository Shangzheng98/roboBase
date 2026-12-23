# 自带 ONNX 模型 / Custom ONNX model

给本地录像换用自己导出的模型。以下命令假设你已将 `roboBase3` 加入 PATH，并且输出文件名尚未使用。

```sh
roboBase3 --input clip.mp4 --yolo detector.onnx --size 640 \
  --class -1 --confidence 0.5 --out custom.html
```

| 项目 | 导出约定 |
|---|---|
| 输入 | 单张 RGB 图，float32，形状 `[1,3,S,S]`，数值 0 到 1。按比例缩放并居中补灰边，填充值为 114。`--size` 设为模型输入边长。 |
| 输出 | 单个 float32 张量，形状 `[1,N,6]` 或 `[1,N,6+3*K]`，每行依次为 `x1,y1,x2,y2,score,class` 和可选的 K 组关键点。坐标按补边后的输入图像素表示。 |
| 过滤 | 置信度为 0 的填充行会被丢弃。`--class -1` 保留全部类别，指定整数则只保留该类别。`--color` 不会替外部模型选择类别。 |
| 回放 | 仅显示原图上的二维矩形和置信度。忽略关键点，超出画面的部分会裁掉。 |

使用已经完成后处理的导出。程序检查输出形状、有限数值、置信度范围、类别整数以及框的几何顺序。仅凭形状和数值不能证明输出语义正确，导入前请核对模型约定。

**Export contract.** Supply a trusted local ONNX graph supported by your OpenCV DNN version. Use one square RGB float32 NCHW input with centered 114 padding, scaled to [0, 1]. Return one postprocessed float32 tensor `[1,N,6+3*K]` containing pixel xyxy boxes, probabilities and integer class IDs. Optional keypoints are ignored. The adapter does no NMS and cannot decode raw prediction heads, normalized boxes or separate output tensors.

## 本地测试 / Smoke test

以下生成器仅需 NumPy 与 ONNX。生成的模型固定返回测试框，不包含训练结果。请在仓库根目录使用新文件名运行。

```sh
python3 studio/import/make_fixture.py fixture.onnx
roboBase3 --frames 1 --yolo fixture.onnx --size 64 --class 1 --out fixture.html
```

在内置 640 × 480 画面中，应看到一个左上角为 (80, 120)、宽 480、高 240 的框，分数为 0.90。`--kind keypoints` 生成含关键点的等价输出。`--kind raw`、`--kind invalid` 和 `--kind shape` 分别生成非整数类别、非有限数值及错误形状，加载这些测试输出时应报错。
