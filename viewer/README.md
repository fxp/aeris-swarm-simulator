# AERIS 正式核心三维回放

React、TypeScript 与 Three.js 构成的千架级红蓝自主对抗结果回放器。页面读取正式 AERIS 仿真核心生成的记录，不在浏览器中重新计算物理或 Agent 决策。

## 查看已记录的演练

```bash
cd viewer
npm ci
npm run dev
```

访问 `http://localhost:3000/`。生产构建使用 `npm run build`，轨迹文件会一并复制到 `dist/`。

## 回放操作

- 拖拽旋转相机、滚轮缩放、切换俯视图，点选无人机查看速度、高度、电量、Agent 状态及 SITL 标识。
- 播放、暂停、1×/2×/4× 倍速、任意时间轴定位和从头回放。
- 红方任务完成数、蓝方非动能标记数、通信投递率和事件流随回放时间更新。
- 事件可按红蓝方筛选，并导出当前时刻之前的 CSV 记录。
- “模型说明”展示本次记录的运行环境、精度和物理边界。

## 数据来源

`public/replay/aeris-a07.replay` 是 gzip 压缩的 JSON Lines 文件：

1. `metadata`：场景、随机种子、物理与决策周期、双方机型、队伍、外部 SITL 槽位和通信参数。
2. `frame`：每个控制周期的全部无人机位置、速度、电量百分比、飞行模式、任务统计及外部实例遥测。
3. `events`：正式核心产生的任务完成、安全返航和非动能标记事件。

默认采样周期为 200 ms。正式状态使用东、北、天坐标，Three.js 显示层转换为 X、Z、负 Y。无人机图元为便于观察而放大，位置保持原始米制记录。

`public/replay/aeris-llm.replay` 存放真实 Ollama `qwen3-vl:8b-ms` 的千架分组引导验证记录，通过 `http://localhost:3000/?trace=llm` 查看；该记录明确标注为短时长模型覆盖验收，不替代默认的完整 180 秒物理演练。实际记录包含 26 次调用、24 个团队指令和 1,200 条有效单机指令，零失败、零非法、零回退。

`public/replay/aeris-vision.replay` 存放 Agent+CV 对抗记录，通过 `http://localhost:3000/?trace=vision` 查看。CV 使用真实 OpenCV 检测、批量 Lucas–Kanade 光流和三维卡尔曼跟踪，页面可查看相机帧、检测、活动/锁定航迹与补跟统计。完整记录包含 180 秒、901 帧、10,800 个相机帧和 106,951 次检测，末帧有 629 条活动航迹和 306 条锁定航迹。

## 从正式核心重新生成

在仓库根目录执行：

```bash
docker build -f docker/Dockerfile -t aeris-swarm .
docker run --rm --name aeris-sitl \
  -v "$PWD/viewer/public:/output" \
  aeris-swarm scripts/start_sitl.sh
```

另一个终端：

```bash
docker exec aeris-sitl bash -lc \
  'source /opt/ros/jazzy/setup.bash && AERIS_SIMULATION_ONLY=1 aeris-sim --high-fidelity 1 --ros2 --prepare-sitl --trace /output/replay/aeris-a07.replay --progress'
```

原生任务级记录不需要 Gazebo，可直接在 Python 环境中执行：

```bash
aeris-sim --trace viewer/public/replay/aeris-a07.replay
```

`.replay` 扩展名用于避免静态服务器把文件自动作为 HTTP gzip 内容解码；读取器再使用浏览器原生 `DecompressionStream` 解压。

## 代码结构

- `src/hooks/useSimulation.ts`：轨迹获取、格式校验、解压、回放时钟、定位与事件映射。
- `src/components/SimulationView.tsx`：Three.js 实例化渲染、轨道相机、单机选择与航迹。
- `src/App.tsx`：想定、实时回放指标、事件、时间轴和模型说明。
- `src/sim/types.ts`：回放元数据、帧与正式飞行状态映射。

## 精度边界

混合精度记录中，双方各一架由 Gazebo 和真实 ArduPilot Copter SITL 驱动，其余无人机使用正式核心的六自由度刚体姿态、惯量与力矩、推力滞后、阻力、风场和旋翼能耗模型。高保真机体复用官方 Iris 旋翼模型作为飞控代理；DJI 精确惯量、电机和电池曲线需要实测标定。对抗结果为区域任务与非动能标记统计。
