# 山猫 S10 低速轮腿协调

[云深处开源悬赏 1](https://developer.deeprobotics.cn/community/t/1-20-000-s10/336) 的仿真协测申请。基于 [DeepRoboticsLab/sdk_deploy 固定版本](https://github.com/DeepRoboticsLab/sdk_deploy/tree/aebe93a7db39ecfec01af40ba269b8456b733d94)，在原厂 C++ 策略运行器内增加可选的平地低速控制。实现、测试和文档由 OpenAI Codex 辅助完成。已完成 MuJoCo 离线闭环和原生 ARM64 环境的 ROS 2 接口回环。整机状态切换和实物验收仍待复核。

[30 秒同机位回放](results/paired.mp4) · [完整测试说明](REPORT.md) · [低速数据](results/paired.csv) · [启停和切换](results/transitions.csv) · [台阶](results/curbs.csv) · [官方赛道入口](results/track.csv)

![第 7.2 秒横移对照，左侧为原厂，右侧为低速辅助，虚线为指令积分](results/preview.png)

## 本次复测

请使用同一提交内的控制器、数据和回放。此前中间提交 `73d17ce` 的结果目录沿用了[初版数据](https://github.com/windsup516/s10-precision-gait/tree/3f10372bef3a457957d74cae9decdbdce9af5694/results)，本次已重新生成并核对。快速复算可在安装依赖、激活环境后执行 `sh tools/quickcheck.sh`。

## 补充验证

- [ROS 2 接口回环](tests/ros/README.md) · [逐组数值](tests/ros/results.csv) · [原始日志](https://github.com/windsup516/sdk_deploy/actions/runs/50593304161)。在独立的 ARM64 容器里，原厂接口分别收到前进、横移和转向 0.05 时，策略选中了对应模式。静止、反向、双轴和超范围四组未接管。7 组末帧的 560 个输出字段中，最大绝对误差为 1.95 × 10⁻⁷。测试直接调用策略，未启动整机状态机。
- [30 秒关节负载和六份原始轨迹](https://github.com/windsup516/s10-precision-gait/tree/c277a32dfceb4f59e4d028fee71f3beb0e42f326/loads)。转向时左前髋的峰值扭矩为 14.77 N·m。横移时右后膝和右前膝的扭矩均方根分别为原厂的 1.46 倍和 1.44 倍，实机协测时需重点关注这些关节的温度。

## 核心结果

在 UserCommand 入口分别保持一个正向轴为 0.05，另外两轴为零。每次独立预热 4 秒，从发出指令起完整计时 10 秒。计入起步偏差，未扣除静止漂移。

| 指令 | 10 秒目标 | 原厂 | 低速辅助 | 低速辅助的其他两轴终值 |
|---|---:|---:|---:|---|
| x | 0.500 m | 0.2778 m | **0.4989 m** | y −0.0001 m，偏航 −0.0027 rad |
| y | 0.500 m | 0.0039 m | **0.4982 m** | x −0.0012 m，偏航 −0.0002 rad |
| yaw | 0.500 rad | −0.0520 rad | **0.4913 rad** | x +0.0002 m，y −0.0015 m |

横移的最大偏航为 0.0098 rad，约 0.56°。横移时四轮都有卸载和离地段，接地仍有侧滑。附加载重 3 kg 时横移约 0.504 m。低速正向未越过 4 cm 台阶。实机温度、真实拖轮、步态观感和复杂地形需由官方复核。

## 控制和接入

- [控制器](include/precision_gait.hpp)使用原有关节位置、陀螺仪、重力投影、上一帧动作及指令。前向靠滚轮驱动，横向和转向使用对角相位交替卸载、抬腿、摆动、轮速补偿和偏航反馈。足端几何使用官方 S10 模型尺寸。所有反馈都来自 SDK 输入，真值位置只用于统计。
- [参数](include/calibration.hpp)来自离线数值筛选，未训练新网络。原厂模型、PD 增益、16 关节顺序、动作缩放、站起流程及 DDS 通信保持不变。保留原厂推理，并在写入动作历史之前叠加低速逻辑。无额外运行时依赖。
- 默认关闭。显式开启后，前三秒仍用原厂逻辑。仅接管一个正轴处于 0.022 至 0.074、其余两轴绝对值小于 0.001 的指令。接管后归零会在 0.38 秒内收步并保持姿态。横移转直行时，若正向指令在 (0.074, 0.6] 且另外两轴绝对值小于 0.001，轮速用 12 帧、腿部用 26 帧回到原厂输出。中途退出上述直行区间时立刻交回原厂。其他超范围指令通常用 10 帧交接。全程在范围外的正常指令直接使用原厂结果。
- 姿态、角速度、关节速度或辅助输出超限时退出辅助并暂缓重入 40 帧。这个判断不能替代整机的限位、急停和传感器故障处置。未改动原系统失效保护。

## 复现

使用支持 C++17 的编译器、Git 和 Python 3.13。以下命令从本仓库根目录运行。模型、网格和 SDK 由脚本向官方源获取。代码核对策略运行器、权重、构建文件与 MJCF 的 SHA-256。已有相同版本的 SDK 时可用其路径替换 build/sdk，省去下载。

~~~sh
python3.13 -m venv .venv
. .venv/bin/activate
python -m pip install -r requirements.txt
sh tools/fetch.sh build/sdk
python tools/build.py build/sdk
c++ -O2 -std=c++17 -Wall -Wextra -Iinclude tests/controller.cpp -o build/controller
./build/controller
python eval/evaluate.py build/sdk --full
python eval/track.py build/sdk
python tests/verify.py build/traces
~~~

只核对本次提交的六份原始平地轨迹和数据表时，可在安装依赖后直接运行以下命令。

~~~sh
python tests/verify.py results
(cd results && shasum -a 256 -c SHA256SUMS)
~~~

回放按 25 帧每秒输出，使用 MuJoCo 离屏渲染、Pillow 和系统 ffmpeg。无显示器的 Linux 机器可按 MuJoCo 环境选择 EGL。

~~~sh
python -m pip install Pillow==11.3.0
python eval/replay.py build/sdk build/traces build/paired.mp4
python eval/replay.py build/sdk build/traces build/preview.png --still
~~~

## 独立工作区和回退

[生成脚本](tools/overlay.py)把原厂两个包复制到新目录，原始检出保持不变。在 Linux ROS 2 工作站上使用官方依赖和同一编译环境，参考下面的构建步骤。平台值 x86 适用于官方仿真编译，机载构建使用 arm。这里给出集成方法，实际跑过的环境见 [REPORT.md](REPORT.md)。请先在仿真环境复核。

~~~sh
python tools/overlay.py build/sdk build/precision_ws
cd build/precision_ws
source /opt/ros/humble/setup.bash
colcon build --packages-up-to s10_sdk_deploy --cmake-args -DBUILD_PLATFORM=x86 -DS10_PRECISION_GAIT=ON
~~~

入口使用原有 UserCommand 的三个量，分别对应 DDS Steer 消息中的 x、y、yaw。若评测以缩放后的策略网络输入为准，增加 `-DS10_PRECISION_POLICY_UNITS=ON`，详见报告。原厂 main.cpp 默认输入方式保持不变，离线测试直接构造 UserCommand。回退可切换回未改的原厂工作区，或将上述两个开关设为 OFF 重新构建。

代码按 [BSD-3-Clause](LICENSE) 发布。官方 SDK、模型、网格及其渲染涉及的原始资产归上游所有，[原厂许可](LICENSE.upstream) 随附。上游第三方依赖遵循各自条款。
