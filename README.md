# roboBase · VT Robogrinder

## 4.0 · 四面装甲实验室

当车体边旋转边平移，灯条会从画面的一侧移到另一侧。回放第 43 帧，左边能看到当年的 OpenCV 检测器跨面配对，右边能看到 PanelNet 和几何拟合如何用两块板估计同一个车心。

![第 43 帧的双屏回放、俯视轨迹和车心误差](twin/comparison.jpg)

从仓库根目录运行以下命令，用浏览器打开 `roboBase4.html`。需要 C++17、CMake、OpenCV 4.x 和 Python 3.9 以上。

```bash
cmake -S twin -B build-twin -DCMAKE_BUILD_TYPE=Release
cmake --build build-twin --parallel 2
python3 twin/lab.py
```

[自定义转速、场景及评分说明](twin/README.md) · [3.0 真实录像回放](studio/README.md)

4.0 使用正交投影的合成场景，按 90° 对称性评分。短时缺测可以用前后帧插值，直接观测率单独列出。这里的误差不能代表真实比赛表现。

## 3.0 · 让两代视觉算法看同一帧

左边是 2020 年比赛代码里的装甲板检测，右边是轻量卷积网络 PanelNet。打开回放，按 `R` 看旧算法当时搜索的范围，按 `D` 跳到只有一边检出的帧。

![3.0 合成演示第 75 帧，左侧经典算法未检出，右侧 PanelNet 标出灯条对](studio/demo/comparison.jpg)

上图来自合成演示。模型用合成灯条训练，得分不能代表实赛准确率。用下面的命令生成离线回放，浏览器打开 `roboBase3.html` 即可。运行时无需相机、串口或网络。

```bash
cmake -S studio -B build-studio -DCMAKE_BUILD_TYPE=Release
cmake --build build-studio --parallel 2
./build-studio/roboBase3
```

[安装依赖和回放自己的录像](studio/README.md) · [旧算法出处](studio/legacy/README.md) · [重新训练模型](studio/ai/README.md) · [接入其他 ONNX 模型](studio/import/README.md)

## 当年的 roboBase

这是 VT Robogrinder 参加 DJI RoboMaster 时写的 C++ 视觉程序。大恒相机负责采图，OpenCV 处理图像，STM32 通过串口与程序通信。

2020 年 2 月 22 日凌晨 1 点 51 分，`jsz` 用[七行 printf](https://github.com/Shangzheng98/roboBase/blob/d2adc55250df89397fededcc37c762bde7a9e81a/RobotBase/main.cpp#L19-L25)给队名画了个框。那七行又回到了 [main.cpp](RobotBase/main.cpp)。编译后运行 `./build/RobotBase --welcome`，就能看到当年的启动画面。

[2020 年最后一版源码](https://github.com/Shangzheng98/roboBase/tree/8cb68560f4e078aa1a2e3ffd07bce89d8d100c54) · [原版 README](https://github.com/Shangzheng98/roboBase/blob/8cb68560f4e078aa1a2e3ffd07bce89d8d100c54/README.md) · [本次整理前的版本](https://github.com/Shangzheng98/roboBase/tree/397b01d43b5f32a54250e767403126fde9e61f25)

## 在普通电脑上跑一遍

以下命令在仓库根目录执行。离线构建只需要 Linux、C++17、CMake、OpenCV 4.1 以上的 4.x 开发包、Boost 头文件和 Python 3。无需大恒 SDK、相机、显示器或 STM32。

> 仓库里的 `setUp_in_Nano.sh`、`setUp_NOT_in_Nano.sh` 和 `evn_setup_test.sh` 是当年的安装记录。它们会尝试卸载系统 OpenCV，请勿直接运行。

在较新的 Debian / Ubuntu 上可以安装发行版提供的开发包。

```bash
sudo apt install build-essential cmake libopencv-dev libboost-dev python3
```

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DROBOBASE_WITH_DAHENG=OFF
cmake --build build --parallel 2
./build/RobotBase --welcome
./build/RobotBase --check config.json
(cd build && ctest --output-on-failure)
```

上面的命令使用 CMake 3.13 及以上的命令行语法。使用 CMake 3.10 至 3.12 时，可以先建好并进入 `build`，再运行 `cmake .. -DROBOBASE_WITH_DAHENG=OFF` 和 `cmake --build .`。

`--check` 只检查标定数据的结构和数值，不会打开设备。它无法判断这套参数是否适合手上的镜头。测试会另外启动带模拟相机的程序，通过 Linux 伪终端收发数据。

## 这次改了什么

| 位置 | 行为 |
| --- | --- |
| [采图](RobotBase/vision/cam/Daheng.cpp) | 直接把转换结果写入每帧独立的 `cv::Mat`，去掉临时 RGB 缓冲和两次整帧复制。按 640 × 480 × 3 计算，每帧少复制 1,843,200 字节。初始化失败时只释放已取得的资源。 |
| [帧队列](RobotBase/ThreadManagement/FrameQueue.h) | 保留 30 帧环形队列。空队列上阻塞等待，满时覆盖最旧帧。两种模式由主线程依次处理，避免两个线程同时访问窗口和串口输出。 |
| [模式切换](RobotBase/ThreadManagement/Thread_management.cpp) | 启动时处于 IDLE，第一条大符模式消息也能生效。切换时丢弃排队帧和切换前开始采集的帧。保留原来的一秒等待，期间仍可接收消息。已经进入处理函数的一帧可能会完成。 |
| [串口](RobotBase/Robogrinder_SDK/serial_port.cpp) | 描述符由一个对象持有。按原 [message.h](RobotBase/Robogrinder_SDK/message.h) 约定接收 10 字节、帧头 `0xaf`、消息 ID `3` 的数据。连续空闲 100 ms 后丢弃半包，超时本身不会切换模式。 |
| [配置](RobotBase/Calibration.cpp) | 两个模块使用同一份标定。缺文件、维度不符或数值异常时报告错误并退出。保留原 `config.json`，只读取 `cameraMatrix` 和 `distCoeffs`。 |

装甲板和大符算法、相机尺寸与曝光参数、串口发送格式沿用旧版。[2026 年 2 月的审阅笔记](CLAUDE.md)记录的是当时的实现。

## 有原来的硬件时

先确认大恒 Galaxy SDK 与仓库内的头文件兼容，且下位机的帧长度、消息 ID 和模式字段与代码一致。构建时会查找 `libgxiapi.so`。如果图像转换库单独安装，可用 `-DDXIMAGEPROC_LIBRARY=/实际路径/libdximageproc.so` 指定。

```bash
cmake -S . -B build-device -DCMAKE_BUILD_TYPE=Release -DROBOBASE_WITH_DAHENG=ON
cmake --build build-device --parallel 2
./build-device/RobotBase --check config.json
```

- 需要调试窗口时，配置 CMake 时加 `-DROBOBASE_GUI=ON`。默认关闭窗口，适合没有显示器的环境。
- 硬件版无参数启动会使用当前目录的 `config.json` 和 `/dev/ttyUSB0`。路径可用 `--config FILE` 和 `--serial DEVICE` 覆盖。首次联调请先断开执行机构。
- 按 Ctrl+C 或发送 SIGTERM 可退出。串口断开、写入失败或连续两秒没有有效图像时，程序会报错退出。排除故障后需重新启动。
- [测试](tests)覆盖设备初始化、坏帧、串口拆包与断连、切换模式、配置错误和进程退出。实际帧率、标定精度和 STM32 固件兼容性仍需实机确认。

## 再翻几页提交记录

日期采用提交者记录的当地时间。

| 日期 | 代码里留下的片段 |
| --- | --- |
| 2019-11-30 | [第一次上传](https://github.com/Shangzheng98/roboBase/blob/83a23cb987f7daf82e0d2747e8a640dfcc8372a8/RobotBase/main.cpp#L26-L30)就留了不接开发板的测试开关。 |
| 2020-01-11 | [release 1.0](https://github.com/Shangzheng98/roboBase/blob/b2cd148a86c82038295337d043733ffe083c88c3/RobotBase/main.cpp#L29-L32) 的调试窗口有三个滑块。 |
| 2020-02-22 | [add welcome page in the code](https://github.com/Shangzheng98/roboBase/commit/d2adc55250df89397fededcc37c762bde7a9e81a)，同一次提交还给空帧加上了提醒。 |
| 2020-05-27 | [线程管理第一次出现](https://github.com/Shangzheng98/roboBase/blob/507c7e677d1e736bb4058614eddd0c39a8753ad8/RobotBase/main.cpp#L8-L23)，终端里能看到输入、输出计数和耗时。 |
| 2020-06-29 | [键盘切换](https://github.com/Shangzheng98/roboBase/blob/516d3c7e1a0435350d8c56039187654670a82c2a/RobotBase/ThreadManagement/Thread_management.cpp#L105-L124)那一版，用 `a`、`b` 切换，按 `q` 退出键盘循环。 |
