# 低速指令与 ROS 2 回环

沿用 [608a255 的控制器与参数](https://github.com/windsup516/s10-precision-gait/tree/608a255f2037d51cdede29b5796c1862d36a138f)。新增测试由 OpenAI Codex 辅助实现。目标是区分传输和坐标转换偏差、控制器运动表现、实机表现这三件事。

仅在独立、断网的原生 Linux ARM64 Docker 容器里运行。请勿直连机器人，勿挂载设备或使用宿主机的网络和 IPC。原厂接口构造时会发复位指令。测试进程检查网络仅有回环设备，并把全部六个话题改映射到 `/fixture/` 下。测试副本不会修改原始 SDK。

将上游 SDK 固定为 `aebe93a7db39ecfec01af40ba269b8456b733d94`，完整检出到本项目旁边的 sdk_deploy 目录。在本项目根目录执行以下命令。

```sh
python3 -B tests/ros/check_test.py
docker run --rm --network none --cpus 4 \
  -v "$PWD:/project:ro" -v "$PWD/../sdk_deploy:/sdk:ro" \
  ros:jazzy-ros-base bash /project/tests/ros/run.sh /sdk
```

脚本生成新工作区，显式启用低速模块，构建 `rl_deploy` 并检查动态依赖。另编译测试程序，通过真实的 SDK 接口与独立的 Python ROS 2 进程交换消息。测试程序直接调用策略，未启动整机状态机。

1. Python 端合成关节、IMU、电池、轴指令和按键数据。C++ 端通过原厂接口解码，检查位置、速度、力矩、温度、状态字、姿态、时间戳、指令和电池电量。
2. 测试静止、前进、横移、正转、负向、双轴和超范围七组输入。每组重置策略，前 150 次推理不应接管，再核对 32 次选择结果。模型和原厂动作缩放保持不变。
3. 每组最后一次推理后，把 16 行目标矩阵交给原厂关节接口。Python 端从收到的命令恢复关节坐标，逐项检查 kp、位置、kd、速度、力矩和控制字。绝对误差上限为 0.000002，单位随列而定。

这些检查使用固定的合成姿态。它们不测实时吞吐、实体通信兼容性、闭环轨迹、刹停距离、温升或越障能力。运动指标另见本仓库的 MuJoCo 仿真报告。
