# AERIS Native Swarm Simulator

面向多智能体机器人研究的混合精度仿真环境。主执行栈为 **Gazebo Harmonic + ArduPilot SITL + ROS 2 Jazzy + MAVROS**，千架任务级集群与少量高保真飞控实例共享任务、传感器、通信和评分状态。

## 架构

- **群控层**：每方 12 个编队；编队本地出价，通过带时延、距离限制和丢包的无线网络交换赢家信息，采用 gossip 收敛的分布式拍卖分配任务。动态观测先进入探测编队的本地认知表，再通过直连和 gossip 传播。
- **机载自治层**：每架无人机拥有独立状态机、预测避障、地理围栏、风超限返航和基于返航距离的能量储备计算。
- **目标跟踪层**：恒速卡尔曼滤波融合带噪观测，估计目标位置和速度，并为自治程序提供有限时间预测。
- **任务级动力学**：点质量模型、有界加速度、空气阻力、机型速度包线和速度/垂直运动相关能耗。
- **高保真层**：ArduPilot 执行 Guided 模式速度控制和底层姿态/电机控制，Gazebo 执行刚体、旋翼和传感器仿真，MAVROS 通过各实例独立目录和 TCP 串口回传里程计与电池状态。准备阶段依次等待 MAVLink 连接、10 Hz 数据流、GPS/位置就绪、飞控预检和约 43 m 起飞高度。
- **对抗表达**：区域勘测、巡逻和持续非动能标记，不包含实机连接或武器效果模型。

## 公开机型参数

| 参数 | Matrice 350 RTK | Mavic 3E |
|---|---:|---:|
| 质量 | 6.47 kg | 0.915 kg |
| 最大水平速度 | 23 m/s | 21 m/s |
| 最大上升速度 | 6 m/s | 8 m/s |
| 最大下降速度 | 5 m/s | 6 m/s |
| 最大抗风 | 12 m/s | 12 m/s |
| 电池能量 | 526.4 Wh（双 TB65） | 77 Wh |
| 厂家最长飞行时间 | 55 min | 45 min |

厂家参数来源：[Matrice 350 RTK](https://enterprise.dji.com/mobile/matrice-350-rtk/specs)、[Mavic 3 Enterprise](https://www.dji.com/global/mobile/mavic-3-enterprise/specs)。`config/airframes.yaml` 中 `estimated` 下的加速度、阻力面积、协同感知距离、无线距离和伴随计算机质量/功耗为研究假设，不是厂家数据。任务级动力学使用产品质量与伴随计算机质量之和，并检查不超过最大起飞重量。

## 运行千架任务级场景

需要 Python 3.11：

```bash
cd simulator
python3.11 -m venv .venv
source .venv/bin/activate
pip install .
aeris-sim --progress
```

也可使用隔离 Python 容器：

```bash
docker run --rm -v "$PWD:/work:ro" -w /work \
  -e PYTHONDONTWRITEBYTECODE=1 -e PYTHONPATH=/work/src \
  python:3.11-slim sh -c \
  "pip install -q 'numpy>=1.24,<2' 'scipy>=1.10,<2' 'PyYAML>=6,<7' && python -m aeris_swarm.cli --progress"
```

## 构建高保真环境

完整镜像会编译 ArduPilot SITL 和官方 `ardupilot_gazebo` 插件。Dockerfile 默认检出 `Copter-4.6.3` 稳定标签，可通过 `--build-arg ARDUPILOT_REF=<标签>` 覆盖：

```bash
cd simulator
docker build -f docker/Dockerfile -t aeris-swarm .
```

启动共享 Gazebo world、两架 SITL 和 MAVROS：

```bash
docker run --rm -it --name aeris-sitl aeris-swarm scripts/start_sitl.sh
```

另一个终端启动混合精度群控：

```bash
docker exec -it aeris-sitl bash -lc \
  'source /opt/ros/jazzy/setup.bash && aeris-sim --high-fidelity 1 --ros2 --prepare-sitl --progress'
```

默认每方各有一架外部高保真实例，其余 1,198 架使用任务级动力学。`AERIS_SIMULATION_ONLY=1` 是 MAVROS 适配器的强制保护条件。

## 正式结果三维回放

`viewer/` 提供 React + Three.js 回放器，直接读取正式核心导出的全部 1,200 架轨迹和事件。页面不运行独立的简化模拟，也不重新计算 Agent 决策。已包含的 `viewer/public/replay/aeris-a07.replay` 可直接回放：

```bash
cd viewer
npm ci
npm run dev
```

访问 `http://localhost:3000/`，支持暂停、倍速、时间轴拖动、单机详情、事件筛选和 CSV 导出。

生成新记录时，在仓库根目录启动高保真环境并挂载前端输出目录：

```bash
docker run --rm --name aeris-sitl \
  -v "$PWD/viewer/public:/output" \
  aeris-swarm scripts/start_sitl.sh
```

另一个终端运行完整场景：

```bash
docker exec aeris-sitl bash -lc \
  'source /opt/ros/jazzy/setup.bash && AERIS_SIMULATION_ONLY=1 aeris-sim --high-fidelity 1 --ros2 --prepare-sitl --trace /output/replay/aeris-a07.replay --progress'
```

`--trace` 每 200 ms 记录位置、速度、电量、飞行模式、任务统计和 SITL 遥测，文件采用 gzip 压缩 JSON Lines。元数据保留种子、步长、机型和运行环境；真实任务事件追加在记录末尾。原生场景也可通过 `aeris-sim --trace <路径>` 导出。

## 主要文件

- `src/aeris_swarm/allocation.py`：分布式拍卖和赢家一致性。
- `src/aeris_swarm/autonomy.py`：单机状态机、预测避障和安全约束。
- `src/aeris_swarm/communications.py`：时延、丢包和无线距离模型。
- `src/aeris_swarm/tracking.py`：恒速卡尔曼目标跟踪。
- `src/aeris_swarm/dynamics.py`：任务级动力学和能耗。
- `src/aeris_swarm/replay.py`：正式状态、统计和事件的压缩轨迹导出。
- `viewer/`：正式记录的三维回放界面。
- `worlds/aeris_sitl.sdf`：双方共享的 Gazebo 高保真场景。

## 验证边界

原生任务级引擎已完成 180 秒全程回归：红方完成 279 架次区域任务，蓝方完成 42 次非动能标记；兵力守恒、电池、地面高度、速度包线和动态任务本地认知来源断言均通过，运行约 3.08 倍实时。三个独立种子的 60 秒对照实验均产生双方任务结果，通信丢包率约 4%。同种子状态重放一致，超抗风、低储备电量、电量耗尽和地理围栏测试均通过。

正式 `aeris-swarm` 镜像已通过完全不挂载源码的冷启动验证：启动 Gazebo、两架 ArduPilot SITL 和 MAVROS 后，运行 `aeris-sim --high-fidelity 1 --ros2 --prepare-sitl --max-steps 200 --progress`，红方实例进入 TRANSIT，位置为 `[-707.01, 2.09, 56.01] m`，速度为 `[13.18, 0.53, 6.37] m/s`；蓝方实例进入 SEARCH，位置为 `[512.16, 0.66, 67.63] m`，速度为 `[7.51, 1.2, 5.78] m/s`。10 秒群控墙钟耗时 10.132 秒，为 0.987 倍实时；准备阶段包含连接稳定性确认、传感器就绪、预检、瞬态服务重试和起飞，耗时随 SITL 启动状态变化。

完整混合精度回放也已生成：180 秒、901 帧、压缩后约 20.91 MB，红方完成 279 架次任务，蓝方完成 46 次非动能标记。红方 SITL 位移约 1,109 m 并进入 COMPLETE，蓝方 SITL 位移约 34 m。轨迹采样与 gzip 导出开启时，1,200 架群控墙钟耗时 292.142 秒，为 0.616 倍实时。

Gazebo 高保真模型目前复用 ArduPilot 官方 Iris 旋翼模型作为飞控动力学代理；公开产品参数约束任务级包线，但不能据此声称已精确复现 DJI 气动、电机或电池曲线。精确机型模型需要实测惯量、电机拉力系数和系统辨识数据。

官方集成参考：[ArduPilot + Gazebo](https://ardupilot.org/dev/docs/sitl-with-gazebo.html)、[ArduPilot ROS 2 + Gazebo](https://ardupilot.org/dev/docs/ros2-gazebo.html)、[Gazebo/ROS 版本组合](https://gazebosim.org/docs/harmonic/ros_installation/)、[MIT CBBA](https://acl.mit.edu/projects/consensus-based-bundle-algorithm)。
