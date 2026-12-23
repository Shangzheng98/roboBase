# roboBase 3.0 · 视觉回放

2020 年的代码会根据前几帧的位置缩小搜索区域。打开 **ROI** 后逐帧向前走，就能看到搜索框怎样跟着装甲板移动。切到 **叠加** 模式，对比橙色四角点和青色检测框的位置。

## 第一次运行

在仓库根目录操作。需要 C++17、CMake 3.13 以上和带 DNN、视频解码的 OpenCV 4.x。在 Linux 上用 GCC 14.2 和 OpenCV 4.10 验证过。Debian 或 Ubuntu 可用下面的命令安装依赖。

```bash
sudo apt install build-essential cmake libopencv-dev python3 ffmpeg
cmake -S studio -B build-studio -DCMAKE_BUILD_TYPE=Release
cmake --build build-studio --parallel 2
./build-studio/roboBase3
```

用浏览器打开仓库根目录的 `roboBase3.html`。页面包含全部画面、检测结果和播放器，可以单独复制到另一台电脑。请注意，分享 HTML 也会分享片段画面和输入文件名。生成报告的程序从构建时的源码目录读取模型和播放器，移动仓库后请重新配置构建。仅运行演示可在配置时加 `-DBUILD_TESTING=OFF`，省去 Python 和测试用的 FFmpeg 命令行工具。

演示用代码绘制了 144 帧合成画面，24 帧/秒。点 **01 平稳移动** 看两边同时检出，再点 **02 亮点干扰** 查看源帧 75，最后点 **03 短时遮挡** 观察恢复过程。可用空格播放或暂停，方向键逐帧查看，`D` 跳到下一差异帧，`R` 切换搜索框，`V` 切换分屏与叠加。

## 换成自己的录像

```bash
./build-studio/roboBase3 --input match.mp4 --color red --out match.html
./build-studio/roboBase3 --input match.mp4 --color blue --start 600 --frames 240 --out blue.html
```

- 选择本机 OpenCV 能解码的固定尺寸彩色视频。默认检测红色灯条，可改用 `blue`。仅对录像做二维分析，无需连接比赛设备。
- 源帧号从 0 开始。每份报告最多 600 帧，长录像可按终端提示的 `--start` 继续。每次请指定新文件名，已有文件会保留。为重现历史 ROI，程序先从头顺序处理起点前的帧，所以越靠后启动越慢。
- 两个算法读取同一帧原始 BGR 数据。推理后才生成 JPEG 预览，最大 960 × 720，JSON 中的坐标仍对应原图。片段时间按视频报告的帧率计算，变帧率录像以源帧号为准。
- 右侧默认使用仓库内的 [PanelNet 权重和训练脚本](ai/README.md)。要换模型，使用 `--yolo detector.onnx --size 640`。请先核对[输入输出约定](import/README.md)，只接受已完成后处理、输出为 `[1,N,6+3*K]` 的兼容模型。外部模型按 `--class` 过滤类别。

## 看懂两边的差异

| 观察项 | 含义 |
| --- | --- |
| 左侧橙色 | [2020 年版](legacy/README.md)的轮廓、灯条配对、角点和逐帧搜索区域。保留历史阈值，单独处理了退化输入。 |
| 右侧青色 | 默认模型在 32,000 个合成图块上训练，用 OpenCV DNN 在 CPU 上推理。分数没有经过概率校准。 |
| 时间轴与差异帧 | 亮色表示该帧有检出。仅一边有结果才记为差异帧。两边都检出时仍可能标在不同位置。 |
| P50 和 P95 | 本机预热后逐帧测得的算法耗时中位数和第 95 百分位，含各自的预处理、后处理，排除视频解码、报告生成和浏览器显示。 |

**检出帧数不能衡量准确率。** 演示场景和训练图块都由程序生成。评估真实录像时，可用「导出」保存双屏 PNG、逐帧 CSV 或含坐标的 JSON，另用人工标注核对误检、漏检与定位偏差。

## 验证

```bash
(cd build-studio && ctest -V)
```

[端到端测试](tests/compare.py)覆盖两种颜色、ROI 连续性、分段回放和错误输入。MP4 用例需要 FFmpeg，外部模型用例需要 Python 的 NumPy 和 ONNX 包，缺少对应依赖时会跳过。还可使用 Playwright 对完整默认红色演示做[浏览器测试](tests/player.py)。

```bash
python3 -m pip install playwright
python3 -m playwright install chromium
python3 studio/tests/player.py roboBase3.html
```
