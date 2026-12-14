# AERIS Native Swarm Simulator

面向多智能体机器人研究的混合精度仿真环境。主执行栈为 **Gazebo Harmonic + ArduPilot SITL + ROS 2 Jazzy + MAVROS**，千架任务级集群与少量高保真飞控实例共享任务、传感器、通信和评分状态。

## 架构

- **群控层**：每方 12 个编队；编队本地出价，通过带时延、距离限制、有限带宽、序列化排队和丢包的无线网络交换赢家信息，采用 gossip 收敛的分布式拍卖分配任务。动态观测先进入探测编队的本地认知表，过期观测会被清理，再通过直连和限量 gossip 传播。
- **机载自治层**：每架无人机拥有独立状态机、带噪声的导航位置估计、预测避障、地理围栏、预测制动、风超限返航和基于返航距离的能量储备计算。
- **目标跟踪层**：恒速卡尔曼滤波融合带噪观测，估计目标位置和速度，并为自治程序提供有限时间预测。
- **任务级动力学**：全机群六自由度刚体模型，包含四元数姿态、机体系角速度、惯量与力矩、推力响应滞后、总倾角约束、空气阻力和风场。能耗包含旋翼诱导功率、悬停标定功率、爬升功率、阻力和伴随计算机功耗；悬停功率标定到厂家公开续航。
- **高保真层**：ArduPilot 执行 Guided 模式速度控制和底层姿态/电机控制，Gazebo 执行刚体、旋翼和传感器仿真，MAVROS 通过各实例独立目录和 TCP 串口回传里程计与电池状态。准备阶段依次等待 MAVLink 连接、10 Hz 数据流、GPS/位置就绪、飞控预检和约 43 m 起飞高度。
- **对抗表达**：区域勘测、巡逻和持续非动能标记，不包含实机连接或武器效果模型。

## 层级 LLM 控制

团队、编队和单机均可由 LLM 控制。两个团队 Agent 每 30 秒生成编队任务指令；24 个编队 Agent 每 20 秒为各自 50 架无人机生成独立的速度、模式和任务意图。为降低推理量，每个编队响应使用 1–5 个显式无人机 ID 分组，引擎展开后逐架校验成员、重复 ID、任务、模式和速度范围，每架仅执行模型分配给自己的指令。刚体动力学与安全控制器仍以 20 Hz 执行预测避障、返航、地理围栏、最低高度、加减速和姿态限制，LLM 不能关闭这些约束。

默认使用本机 Ollama 的原生 `/api/chat` 接口（兼容 OpenAI 的远程端点也可配置）：

```bash
aeris-sim \
  --llm-model qwen3-vl:8b-ms \
  --llm-bootstrap \
  --llm-timeout 180 \
  --strict-physics
```

`--llm-bootstrap` 会先等待两个团队和全部 24 个编队的真实响应，只有 1,200 架均收到合法 LLM 指令才开始仿真，适合验证完整覆盖。常规异步模式不阻塞物理步进，响应未完成、超时或非法时保留上一指令并按需回退到规则自治，摘要记录覆盖率、回退数、失败、延迟和 token 用量。

默认端点为 `http://127.0.0.1:11434/api/chat`，可通过 `--llm-endpoint` 修改；远程兼容服务如需鉴权，在运行环境中设置 `AERIS_LLM_API_KEY`。`--llm-workers` 控制并发请求数。在 Docker 中使用真实 LLM 时，端点必须从容器网络可达；使用本机 Ollama 时推荐按上述方式运行原生 Python。

`offline-contract` 是显式的合约测试替身，只验证调度、覆盖和安全接口，不能当作真实 LLM 结果：

```bash
aeris-sim --llm-model offline-contract --llm-bootstrap --max-steps 20 --strict-physics
```

真实千架引导已完成验收：Ollama `qwen3-vl:8b-ms` 完成 26 次调用，产生 24 个团队指令和 1,200 条有效单机指令，失败、非法指令和回退均为 0；使用 80,585 个输入 token 和 7,198 个输出 token，严格物理检查通过。末帧 1,050 架为 TRANSIT、150 架为 SEARCH，全部 1,200 架水平速度超过 0.1 m/s。该短时长覆盖记录可通过页面 `http://localhost:3000/?trace=llm` 查看，默认页面仍保留完整 180 秒物理演练。

真实模型输出具有随机性，且异步响应受推理延迟影响，因此使用真实 LLM 时不承诺同种子完全重放；轨迹会记录模型、提供商、延迟和指令覆盖统计。

## Agent 与传统 CV 协同

`--vision` 启用真实 OpenCV 图像处理。每个蓝方编队领队的虚拟相机会生成带噪声的透视图像；检测器只能读取像素，不能读取目标全局位置。管线包括颜色分割、形态学闭运算、连通域候选、连续帧数据关联、批量 Lucas–Kanade 光流补跟、单目尺寸测距和三维卡尔曼滤波。

团队与编队 Agent 只接收本团队/编队认知中的 CV 航迹，并分配任务。非动能标记同时要求 CV 连续锁定和模拟空间条件；遮挡会降低置信度，补跟超过时限会删除航迹并撤销锁定。真实身份仅在评分端核对，不提供给 Agent 作为感知输入。

```bash
python3 -m venv .venv
.venv/bin/pip install -e '.[vision]'
.venv/bin/aeris-sim --vision --llm-model offline-contract --llm-bootstrap --strict-physics
```

将 `offline-contract` 替换为 `qwen3-vl:8b-ms` 即可使用真实本地 LLM。近距端到端验证中，CV 航迹 `21001` 被团队 LLM 和编队 LLM 同时分配，单机进入 SEARCH，并成功锁定对应红方。默认页面 `?trace=vision` 可查看独立的 Agent+CV 正式回放，包括相机帧、检测、活动航迹、锁定和补跟统计。

完整 Agent+CV 回归完成 180 秒、901 帧和 10,800 个相机帧，共 106,951 次检测。末帧包含 629 条活动航迹、306 条锁定航迹和 296 条补跟航迹；红方完成 205 架次区域任务，蓝方完成 1 次非动能标记。零碰撞、零地面接触，最低活动高度 13.868 m，电量守恒误差约 6.6×10⁻¹² Wh。大量近距目标会显著增加 CV 计算量，本次含轨迹导出运行约 0.308 倍实时。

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

厂家参数来源：[Matrice 350 RTK](https://enterprise.dji.com/mobile/matrice-350-rtk/specs)、[Mavic 3 Enterprise](https://www.dji.com/global/mobile/mavic-3-enterprise/specs)。`config/airframes.yaml` 中 `estimated` 下的加速度、阻力面积、推重比、倾角、旋翼半径、惯量关联参数、响应时间常数、升力/电机效率、导航误差、协同感知距离、无线距离和伴随计算机质量/功耗为研究假设，不是厂家数据。惯量由质量与轮距估算，姿态力矩随最大推力与轮距变化。任务级动力学使用产品质量与伴随计算机质量之和，并检查不超过最大起飞重量。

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
- `src/aeris_swarm/llm.py`：团队、编队和单机 LLM 调用、结构化校验、异步调度与回退指标。
- `src/aeris_swarm/autonomy.py`：单机状态机、预测避障和安全约束。
- `src/aeris_swarm/communications.py`：时延、丢包和无线距离模型。
- `src/aeris_swarm/tracking.py`：恒速卡尔曼目标跟踪。
- `src/aeris_swarm/dynamics.py`：六自由度刚体动力学、姿态力矩和旋翼能耗。
- `src/aeris_swarm/physics_checks.py`：间距、姿态、高度、数值与能量守恒监控。
- `scripts/compare_sitl_step.py`：任务级模型与双机 SITL 的速度阶跃对照。
- `src/aeris_swarm/replay.py`：正式状态、统计和事件的压缩轨迹导出。
- `viewer/`：正式记录的三维回放界面。
- `worlds/aeris_sitl.sdf`：双方共享的 Gazebo 高保真场景。

## 验证边界

运行 `aeris-sim --strict-physics` 可对碰撞、最小活动高度、姿态/速度包线、四元数归一化和电量守恒执行强制验收。

最终六自由度原生回归结果：红方完成 81 架次区域任务，蓝方完成 360 次非动能标记；最近机间距离 1.176 m，最小旋翼间距余量 0.642 m，零碰撞、零地面接触；最大倾角 12.389°，最大角速度 78.164°/s，最高实际水平速度为公开包线的 0.5535 倍，最大水平加速度为估计物理上限的 0.6908 倍，最低活动高度 12.387 m，电量守恒误差约 6.7×10⁻¹² Wh。无轨迹导出的严格原生回归约 2.391 倍实时。网络按每编队网关 250 kbps 运行，本次记录有 249,107 次带宽拥塞丢弃和 32,880 次链路丢失，通信容量直接影响任务结果。

三个独立种子的 60 秒严格回归均通过：最低活动高度分别为 25.392 / 28.711 / 27.678 m，最小旋翼间距余量分别为 0.642 / 1.499 / 1.661 m，均为零碰撞，电量守恒误差均低于 6.3×10⁻¹² Wh。

`scripts/compare_sitl_step.py` 对任务级模型和两架 SITL 施加相同的 10 m/s 速度阶跃。最终 63% 响应时间：红方参考 4.30 s / SITL 4.05 s，蓝方参考 4.40 s / SITL 3.80 s；制动时间差分别为 0.70 s 和 1.15 s；全程速度 RMSE 分别为 1.277 和 1.578 m/s。该对照验证 Iris 代理飞控响应的一致性，不构成 DJI 气动认证。

此前的点质量版本已完成 180 秒回归；红方完成 279 架次区域任务，蓝方完成 42 次非动能标记；兵力守恒、电池、地面高度、速度包线和动态任务本地认知来源断言均通过，运行约 3.08 倍实时。三个独立种子的 60 秒对照实验均产生双方任务结果，通信丢包率约 4%。同种子状态重放一致，超抗风、低储备电量、电量耗尽和地理围栏测试均通过。

正式 `aeris-swarm` 镜像已通过完全不挂载源码的冷启动验证：启动 Gazebo、两架 ArduPilot SITL 和 MAVROS 后，运行 `aeris-sim --high-fidelity 1 --ros2 --prepare-sitl --max-steps 200 --progress`，红方实例进入 TRANSIT，位置为 `[-707.01, 2.09, 56.01] m`，速度为 `[13.18, 0.53, 6.37] m/s`；蓝方实例进入 SEARCH，位置为 `[512.16, 0.66, 67.63] m`，速度为 `[7.51, 1.2, 5.78] m/s`。10 秒群控墙钟耗时 10.132 秒，为 0.987 倍实时；准备阶段包含连接稳定性确认、传感器就绪、预检、瞬态服务重试和起飞，耗时随 SITL 启动状态变化。

最终六自由度混合精度回放：180 秒、901 帧、压缩后约 34.91 MB，红方完成 79 架次任务，蓝方完成 399 次非动能标记。最大倾角 28.49°，最低活动高度 12.519 m，最小旋翼间距余量 0.642 m，零碰撞、零地面接触，电量守恒误差约 6.6×10⁻¹² Wh。红方 SITL 在对抗中被标记并退出任务，蓝方 SITL 末帧继续 TRANSIT。开启姿态、推力轨迹导出和物理监控时，1,200 架群控墙钟耗时 183.717 秒，为 0.98 倍实时。

Gazebo 高保真模型目前复用 ArduPilot 官方 Iris 旋翼模型作为飞控动力学代理；公开产品参数约束任务级包线，但不能据此声称已精确复现 DJI 气动、电机或电池曲线。精确机型模型需要实测惯量、电机拉力系数和系统辨识数据。

官方集成参考：[ArduPilot + Gazebo](https://ardupilot.org/dev/docs/sitl-with-gazebo.html)、[ArduPilot ROS 2 + Gazebo](https://ardupilot.org/dev/docs/ros2-gazebo.html)、[Gazebo/ROS 版本组合](https://gazebosim.org/docs/harmonic/ros_installation/)、[MIT CBBA](https://acl.mit.edu/projects/consensus-based-bundle-algorithm)。
