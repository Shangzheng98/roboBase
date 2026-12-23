# roboBase 4.0 · 四面装甲实验室

同一辆车在转弯时，画面里可能同时出现两块板。看[第 43 帧](comparison.jpg)的左边，2020 年的配对规则把两个面的灯条连到了一起。右边从同一帧分别提取两对灯条，用它们共同估计一个车心。两条轨迹在下方与蓝色真值对照。

![旋转平移场景的第 43 帧，带俯视轨迹和逐帧误差](comparison.jpg)

## 本地运行

从仓库根目录执行。需要 C++17、CMake 3.13 以上、OpenCV 4.x 以及 Python 3.9 以上。生成回放只用 Python 标准库。已在 Linux、GCC 14.2、OpenCV 4.10 和 Python 3.12 上验证。针对 Debian 或 Ubuntu，可先运行 `sudo apt install build-essential cmake libopencv-dev python3`。

```bash
cmake -S twin -B build-twin -DCMAKE_BUILD_TYPE=Release
cmake --build build-twin --parallel 2
python3 twin/lab.py --out roboBase4.html
```

用浏览器打开 `roboBase4.html`。所有帧和测量值都在文件中，断网可看。报告使用指定文件名且拒绝覆盖。移动源码后请重新配置构建，程序在运行时读取源码树里的 [PanelNet 权重](../studio/ai/panel.onnx)。

### 自定义运动

```bash
python3 twin/lab.py --scene travel --rpm 45 --travel 80 --out turn.html
python3 twin/lab.py --scene spin --rpm 0 --out still.html
```

`--rpm` 是第一台车每分钟转数的绝对值，整数 0 到 90，默认 27。`--travel` 是四秒片段的横向行程，整数 0 到 108 cm，默认 104。省略 `--scene` 生成全部六段，每段 96 帧，24 fps。可用 `--engine` 指定其他构建目录中的可执行文件。

| 场景 | 参数 | 值得观察的地方 |
| --- | --- | --- |
| 旋转平移 | travel | 车心横移并带有正弦起伏，按 F 跳到最正对相机的面发生变化的时刻。 |
| 原地旋转 | spin | 车心固定，观察单板配对对估计位置的影响。忽略横移参数。 |
| 突然换向 | reverse | 第 48 帧反转，切换到朝向误差曲线。转速为零时不计恢复时间。 |
| 交替遮挡 | cover | 两次前景遮挡，比较完全缺测和短时插值。 |
| 双车交会 | cross | 两车在不同车道反向通过，第二台车反向自转，速率为第一台的 72%。 |
| 暗光拖影 | light | 亮度逐渐降至 25%，同时叠加最宽 19 像素的水平模糊。 |

空格播放或暂停，左右键逐帧查看。点击误差曲线可以定位原始帧。打开 ROI 查看 2020 年算法的搜索区，打开「候选框」查看经神经网络筛选的图像区域。关闭「真值」可单独检查检测结果。选择「导出」保存当前双屏与轨迹 PNG、逐帧 CSV 或本场景完整 JSON（不含图片）。

## 这些数字如何得到

1. [场景](scene.cpp)用[已知的正交投影](geometry.hpp)绘制四面车体。板心距车心 25 cm，两灯条中心间距 24 cm，灯条高 12 cm。地面坐标的 x 向右、y 朝观察者，角度从 +y 开始。四面相隔 90°。仿真真值 R1、R2 与面编号 A–D 只供显示和评分。可见掩码要求该面朝向观察者、四个灯条端点都在画面内且未被其他车或柱体挡住。
2. [两路检测](pipeline.cpp)共享同一张未经 JPEG 压缩的 BGR 图像。左侧直接编译 [2020 年离线检测器](../studio/legacy/README.md)，沿用原有 ROI 与选板逻辑。单板外角点到车心的换算和 ID 关联是 4.0 额外添加的评估步骤，历史版只提供四个外角点，最多一块板。
3. 右侧复用[合成数据训练的 PanelNet](../studio/ai/README.md)提供候选框。由[图像几何模块](fit.cpp)在候选区域提取灯条端点，以已知高度反投影，筛选灯条间距。可见相邻面互相印证时做双面刚体最小二乘拟合，否则尝试单面拟合。按像素重投影残差排除不一致结果。端点由图像处理计算，模型本身只输出框和分数。
4. [轨迹处理](tracks.py)只接收估计位置与角度。两路各自按距离和间隔匹配车体 ID，每个观测只使用一次。左右两边的 T1 不保证是同一台车。4.0 利用前后观测做对称平滑，并对同一条轨迹两端之间至多 12 帧的空缺插值。超过半秒保留空白。相位展开使用相邻观测的角度变化，无法排除长时间遮挡中多转了若干个 90°。图中空心误差点和 T 编号后的波浪号表示插值。
5. [评分](score.py)在两路轨迹完成后才接收真值。每帧在 30 cm 内先最大化匹配数量，再最小化距离总和。没有匹配的真值降低覆盖率，未匹配估计单列。误差是匹配车次的平均欧氏距离及平均绝对朝向差，含插值。朝向按 90° 等价，误差范围 0° 到 45°。断线代表无匹配，不按零误差处理。双车同帧有两个匹配时曲线显示两者平均值，片段统计按每个匹配车次加权。
6. 直接观测率等于有当帧视觉测量的匹配车次占全部真值车次的比例。覆盖率还包含插值。ID 切换计数比较每台真值车当前和上一次成功匹配的轨迹号，含消失后的重现。换向恢复以连续 3 帧均有直接观测且车心误差 ≤ 5 cm、朝向误差 ≤ 5° 的最后一帧为准，最快为 83 ms。

### 使用边界

这是特定几何条件下的离线合成实验。双方共用标定和尺寸。4.0 使用未来帧做平滑和插值，旧版保留原始单板输出。因此结果比较的是两条完整处理流程，无法单独归因于神经网络，也无法推算实赛精度或在线延时。低照度、遮挡和相同外观仍可导致丢失或换号。真实录像使用 [3.0 回放](../studio/README.md)，其中没有这些仿真真值。4.0 不读取相机或串口。

### 数据格式

导出的 JSON 包含 meta、frames 和 scores。每帧的 truth 按物理车顺序保存 `[x_cm,y_cm,yaw_rad,visible_mask]`，掩码从低到高对应 A–D。old、roi、boxes 分别保存旧版四角点、搜索区和网络候选框。fits 保存平滑前的 `[x_cm,y_cm,yaw_rad,rms_px,measured_corners]`。classic 与 modern 各自保存 `[track_id,x_cm,y_cm,yaw_rad,observed]`。角度是对称等价类的代表值。CSV 每个源帧有两行，空误差表示无匹配。

## 测试

```bash
(cd build-twin && ctest --output-on-failure)
python3 -m unittest discover -s twin/tests
```

包含 90° 对称图像检查、遮挡、已知投影、跨零度的角度变化、插值边界、ID 关联、打乱真值不改变估计、真实 ONNX 推理和报告导出。可另装 Playwright 运行浏览器测试，输入为默认六场景报告。

```bash
python3 -m pip install playwright
python3 -m playwright install chromium
python3 twin/tests/browser.py roboBase4.html
```
