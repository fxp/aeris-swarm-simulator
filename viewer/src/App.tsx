import { useCallback, useEffect, useMemo, useState } from 'react'
import {
  Activity, Battery, Camera, CheckCircle2, CircleDot, Cpu, Crosshair, Database,
  Download, Gauge, Grid3X3, Info, LoaderCircle, MousePointer2, Pause, Play,
  Radio, Radar, RotateCcw, Shield, Tags, Wind, X,
} from 'lucide-react'
import SimulationView from './components/SimulationView'
import { useSimulation } from './hooks/useSimulation'
import { STATE_LABELS } from './sim/types'
import type { SimEvent, Team } from './sim/types'
import './App.css'

function formatTime(value: number) {
  const seconds = Math.max(0, Math.floor(value))
  return `${String(Math.floor(seconds / 60)).padStart(2, '0')}:${String(seconds % 60).padStart(2, '0')}`
}

function ForceHeader({ team, title, subtitle, count }: { team: Team; title: string; subtitle: string; count: number }) {
  return (
    <div className={`force-heading ${team}`}>
      <div className="force-icon">{team === 'red' ? <Crosshair size={17} /> : <Shield size={17} />}</div>
      <div><h3>{title}</h3><p>{subtitle}</p></div>
      <strong>{count}<small> 架</small></strong>
    </div>
  )
}

function TrendChart({ history }: { history: { time: number; red: number; blue: number }[] }) {
  const width = 260
  const height = 54
  const points = (team: 'red' | 'blue') => {
    if (history.length < 2) return ''
    const max = Math.max(1, ...history.map((point) => Math.max(point.red, point.blue)))
    return history.map((point, index) => `${(index / (history.length - 1)) * width},${height - (point[team] / max) * (height - 5)}`).join(' ')
  }
  return (
    <svg className="trend-chart" viewBox={`0 0 ${width} ${height}`} preserveAspectRatio="none" aria-label="双方存续数量变化曲线">
      <line x1="0" y1="53" x2="260" y2="53" className="chart-axis" />
      <line x1="0" y1="27" x2="260" y2="27" className="chart-grid" />
      <polyline points={points('red')} className="chart-red" />
      <polyline points={points('blue')} className="chart-blue" />
    </svg>
  )
}

function EventItem({ event }: { event: SimEvent }) {
  return (
    <li className={`event-item ${event.team}`}>
      <div className="event-rail"><span /><time>T+ {formatTime(event.time)}</time></div>
      <div className="event-copy"><strong>{event.title}</strong><p>{event.detail}</p></div>
    </li>
  )
}

export default function App() {
  const simulation = useSimulation()
  const [cameraMode, setCameraMode] = useState<'perspective' | 'top'>('perspective')
  const [showGrid, setShowGrid] = useState(true)
  const [showLabels, setShowLabels] = useState(true)
  const [selected, setSelected] = useState<number | null>(null)
  const [eventFilter, setEventFilter] = useState<'all' | Team>('all')
  const [showModel, setShowModel] = useState(false)
  const [fps, setFps] = useState(60)
  const metadata = simulation.metadata
  const redCount = metadata?.red_count ?? 600
  const blueCount = metadata?.blue_count ?? 600
  const displayStats = simulation.stats
  const currentFrame = simulation.liveFrameRef.current

  const selectedData = useMemo(() => {
    if (selected === null || !currentFrame || selected >= currentFrame.teams.length) return null
    const p = selected * 3
    const team = currentFrame.teams[selected] === 0 ? 'red' : 'blue'
    const localId = team === 'red' ? selected + 1 : selected - redCount + 1
    return {
      team,
      code: `${team === 'red' ? 'R' : 'B'}-${String(localId).padStart(3, '0')}`,
      state: STATE_LABELS[team][currentFrame.states[selected]],
      speed: Math.hypot(currentFrame.velocities[p], currentFrame.velocities[p + 1], currentFrame.velocities[p + 2]),
      altitude: currentFrame.positions[p + 2],
      battery: currentFrame.battery[selected],
      external: metadata?.external_agents.includes(selected) ?? false,
    }
  }, [selected, currentFrame, redCount, metadata])

  useEffect(() => {
    if (!showModel) return
    const close = (event: KeyboardEvent) => { if (event.key === 'Escape') setShowModel(false) }
    window.addEventListener('keydown', close)
    return () => window.removeEventListener('keydown', close)
  }, [showModel])

  const visibleEvents = simulation.events.filter((event) =>
    event.time <= displayStats.time + 1e-6 && (eventFilter === 'all' || event.team === eventFilter || event.team === 'system'),
  )
  const redScore = displayStats.breached
  const blueScore = displayStats.intercepted
  const scoreTotal = Math.max(1, redScore + blueScore)
  const setFpsCallback = useCallback((value: number) => setFps(value), [])
  const selectCallback = useCallback((value: number | null) => setSelected(value), [])
  const inspectNextDrone = () => {
    if (!currentFrame) return
    for (let offset = 1; offset <= currentFrame.teams.length; offset++) {
      const id = ((selected ?? -1) + offset + currentFrame.teams.length) % currentFrame.teams.length
      if (currentFrame.states[id] < 7) {
        setSelected(id)
        return
      }
    }
    setSelected(null)
  }
  const togglePlayback = () => {
    if (displayStats.finished) simulation.reset()
    else simulation.setRunning(!simulation.running)
  }
  const exportEvents = () => {
    const rows = [['time', 'team', 'type', 'event', 'detail'], ...visibleEvents.map((event) => [
      event.time.toFixed(2), event.team, event.kind, event.title, event.detail,
    ])]
    const csv = `\uFEFF${rows.map((row) => row.map((cell) => `"${String(cell).replaceAll('"', '""')}"`).join(',')).join('\n')}`
    const url = URL.createObjectURL(new Blob([csv], { type: 'text/csv;charset=utf-8' }))
    const link = document.createElement('a')
    link.href = url
    link.download = `aeris-formal-events-${Math.floor(displayStats.time)}s.csv`
    link.click()
    URL.revokeObjectURL(url)
  }
  const deliveryRate = displayStats.messagesSent
    ? (100 * (displayStats.messagesDelivered ?? 0) / displayStats.messagesSent).toFixed(1)
    : '—'

  return (
    <div className="app-shell">
      <header className="topbar">
        <div className="brand">
          <div className="brand-mark"><Radar size={25} strokeWidth={1.5} /></div>
          <div><strong>AERIS<span>/空域</span></strong><p>正式仿真核心 · 三维结果回放</p></div>
        </div>
        <div className="exercise-title">
          <span className={`live-indicator ${simulation.running ? 'active' : ''}`} />
          <div><strong>联合演练 · A-07</strong><small>{displayStats.finished ? '本轮记录回放结束' : simulation.running ? '正在播放正式核心记录' : simulation.ready ? '回放已暂停' : '正在读取轨迹记录'}</small></div>
        </div>
        <div className="header-actions">
          <span className="source-badge"><Database size={14} />FORMAL CORE</span>
          <button className="button subtle model-button" onClick={() => setShowModel(true)}><Info size={16} />模型说明</button>
          <button className="button primary" onClick={togglePlayback} disabled={!simulation.ready}>
            {displayStats.finished ? <RotateCcw size={16} /> : simulation.running ? <Pause size={16} /> : <Play size={16} />}
            {displayStats.finished ? '从头回放' : simulation.running ? '暂停回放' : '继续回放'}
          </button>
        </div>
      </header>

      <main className="command-grid">
        <aside className="left-panel panel">
          <div className="panel-title"><div><span>RECORDED SCENARIO</span><h2>演练想定</h2></div><Cpu size={17} /></div>
          <section className="force-section">
            <ForceHeader team="red" title="红方 · 区域任务集群" subtitle={metadata?.airframes[0]?.manufacturer ?? 'DJI'} count={redCount} />
            <div className="airframe-name">{metadata?.airframes[0]?.model ?? 'Matrice 350 RTK'}</div>
            <div className="engine-specs compact">
              <div><span>最高速度</span><strong>{metadata?.airframes[0]?.max_horizontal_speed_mps ?? 23} m/s</strong></div>
              <div><span>电池能量</span><strong>{metadata?.airframes[0]?.battery_wh ?? 526.4} Wh</strong></div>
            </div>
          </section>
          <section className="force-section">
            <ForceHeader team="blue" title="蓝方 · 区域防护集群" subtitle={metadata?.airframes[1]?.manufacturer ?? 'DJI'} count={blueCount} />
            <div className="airframe-name">{metadata?.airframes[1]?.model ?? 'Mavic 3E'}</div>
            <div className="engine-specs compact">
              <div><span>最高速度</span><strong>{metadata?.airframes[1]?.max_horizontal_speed_mps ?? 21} m/s</strong></div>
              <div><span>电池能量</span><strong>{metadata?.airframes[1]?.battery_wh ?? 77} Wh</strong></div>
            </div>
          </section>
          <section className="environment-section recorded-environment">
            <h3><Wind size={15} />环境与通信</h3>
            <div><span>风场向量</span><strong>{metadata ? `[${metadata.wind_mps.join(', ')}] m/s` : '—'}</strong></div>
            <div><span>链路可靠度</span><strong>{metadata ? `${Math.round(metadata.communication.reliability * 100)}%` : '—'}</strong></div>
            <div><span>基础通信时延</span><strong>{metadata ? `${metadata.communication.base_latency_s * 1000} ms` : '—'}</strong></div>
          </section>
          <div className="apply-block">
            <button className="button apply-button" onClick={simulation.reset} disabled={!simulation.ready}><RotateCcw size={15} />从头回放本次记录</button>
            <p>固定想定 · 页面只回放正式核心状态</p>
          </div>
          <div className="engine-specs">
            <div><span>物理步长</span><strong>{metadata ? metadata.time_step_s * 1000 : 50} ms</strong></div>
            <div><span>Agent 决策</span><strong>{metadata ? metadata.control_period_s * 1000 : 200} ms</strong></div>
            <div><span>高保真实例</span><strong>{metadata ? metadata.high_fidelity_per_team * 2 : 0} SITL</strong></div>
            <div><span>随机种子</span><strong>{metadata?.seed ?? '—'}</strong></div>
          </div>
        </aside>

        <section className="center-column">
          <div className="viewport-panel">
            <SimulationView
              subscribe={simulation.subscribe}
              showGrid={showGrid}
              showLabels={showLabels}
              cameraMode={cameraMode}
              selected={selected}
              onSelect={selectCallback}
              onFps={setFpsCallback}
            />
            <div className="viewport-top">
              <div className="viewport-title"><span>RECORDED TACTICAL AIRSPACE</span><strong>A-07 正式核心仿真轨迹</strong><small><MousePointer2 size={12} />拖拽旋转 · 滚轮缩放 · 点选单机</small></div>
              <div className="view-controls">
                <button onClick={inspectNextDrone} aria-label="巡检下一架无人机" title="巡检下一架无人机"><Crosshair size={16} /></button>
                <button className={cameraMode === 'perspective' ? 'selected' : ''} onClick={() => setCameraMode(cameraMode === 'perspective' ? 'top' : 'perspective')} aria-label="切换相机视角" title="切换透视 / 俯视"><Camera size={16} /></button>
                <button className={showGrid ? 'selected' : ''} onClick={() => setShowGrid(!showGrid)} aria-label="切换地面网格" title="地面网格"><Grid3X3 size={16} /></button>
                <button className={showLabels ? 'selected' : ''} onClick={() => setShowLabels(!showLabels)} aria-label="切换区域标签" title="区域标签"><Tags size={16} /></button>
              </div>
            </div>
            <div className="formal-source"><CheckCircle2 size={13} /><span>{metadata?.fidelity === 'mixed' ? '混合精度正式记录' : '正式任务级记录'}</span><small>非浏览器物理重算</small></div>
            {!simulation.ready && (
              <div className="replay-load-state" role="status">
                {simulation.error ? <Info size={24} /> : <LoaderCircle size={26} className="loading-spinner" />}
                <strong>{simulation.error ? '轨迹加载失败' : '正在读取正式仿真轨迹'}</strong>
                <p>{simulation.error ?? `${(simulation.loadedBytes / 1024 / 1024).toFixed(1)} MB 压缩数据 · 解码后将自动播放`}</p>
                {simulation.error && <button className="button primary" onClick={simulation.reload}>重新加载</button>}
              </div>
            )}
            <div className="compass"><span>N</span><i /><small>000°</small></div>
            <div className="scene-legend"><span><i className="red-dot" />红方 {displayStats.redActive}</span><span><i className="blue-dot" />蓝方 {displayStats.blueActive}</span><span><i className="engaged-dot" />持续标记 / 跟踪</span></div>
            {selectedData && (
              <div className={`drone-inspector ${selectedData.team}`}>
                <div className="inspector-heading"><div><span>RECORDED AGENT</span><strong>{selectedData.code}</strong></div><button onClick={() => setSelected(null)} aria-label="关闭单机详情"><X size={15} /></button></div>
                <div className="inspector-state"><CircleDot size={13} />{selectedData.state}{selectedData.external && <em>SITL</em>}</div>
                <div className="inspector-metrics">
                  <div><Gauge size={13} /><span>速度</span><strong>{selectedData.speed.toFixed(1)}<small> m/s</small></strong></div>
                  <div><Activity size={13} /><span>高度</span><strong>{selectedData.altitude.toFixed(0)}<small> m</small></strong></div>
                  <div><Battery size={13} /><span>电量</span><strong>{selectedData.battery.toFixed(0)}<small> %</small></strong></div>
                </div>
              </div>
            )}
            <div className="render-status"><span className={simulation.ready ? 'ok' : ''} />WEBGL · {fps} FPS<small>单位 / m</small></div>
          </div>

          <div className="metric-strip">
            <div className="metric phase"><span>当前阶段</span><strong>{displayStats.phase}</strong><small><Radio size={12} />{displayStats.detected} 个 Agent 持续跟踪</small></div>
            <div className="metric"><span>蓝方非动能标记</span><strong className="blue-text">{String(displayStats.intercepted).padStart(3, '0')}</strong><small>持续满足半径与时间条件</small></div>
            <div className="metric"><span>红方任务完成</span><strong className="red-text">{String(displayStats.breached).padStart(3, '0')}</strong><small>完成区域任务驻留要求</small></div>
            <div className="metric"><span>平均剩余电量</span><strong>{((displayStats.redBattery + displayStats.blueBattery) / 2).toFixed(0)}<em>%</em></strong><small>R {displayStats.redBattery.toFixed(0)}% / B {displayStats.blueBattery.toFixed(0)}%</small></div>
          </div>

          <div className="playback-bar">
            <button className="play-toggle" onClick={togglePlayback} disabled={!simulation.ready} aria-label={simulation.running ? '暂停回放' : '播放回放'}>
              {simulation.running ? <Pause size={17} /> : <Play size={17} />}
            </button>
            <div className="timecode"><span>T+ {formatTime(displayStats.time)}</span><small>/ {formatTime(metadata?.duration_s ?? 180)}</small></div>
            <div className="speed-controls">{[1, 2, 4].map((value) => <button key={value} className={simulation.speed === value ? 'selected' : ''} onClick={() => simulation.setSpeed(value)} disabled={!simulation.ready}>{value}×</button>)}</div>
            <div className="timeline-control">
              <input
                type="range"
                min={0}
                max={Math.max(0, simulation.replayFrames.length - 1)}
                value={simulation.currentIndex}
                disabled={!simulation.ready}
                onChange={(event) => simulation.seek(Number(event.target.value))}
                aria-label="正式仿真回放时间轴"
              />
            </div>
            <button className="button replay-button active" onClick={simulation.reset} disabled={!simulation.ready}><RotateCcw size={14} />从头</button>
          </div>
        </section>

        <aside className="right-panel panel">
          <div className="panel-title"><div><span>RECORDED ASSESSMENT</span><h2>回放评估</h2></div><Activity size={17} /></div>
          <section className="score-section">
            <div className="score-heading"><span>任务结果</span><small>随回放时间更新</small></div>
            <div className="score-values"><div><span>红方完成</span><strong>{redScore}</strong></div><i>:</i><div><span>蓝方标记</span><strong>{blueScore}</strong></div></div>
            <div className="score-track"><span style={{ width: `${(redScore / scoreTotal) * 100}%` }} /><i /></div>
            <div className="score-foot"><span>任务完成架次</span><span>非动能标记次数</span></div>
          </section>
          <section className="trend-section">
            <div className="section-heading"><h3>兵力存续曲线</h3><span>架 / 秒</span></div>
            <TrendChart history={simulation.history.filter((point) => point.time <= displayStats.time)} />
            <div className="trend-legend"><span><i className="red-dot" />红方存续</span><span><i className="blue-dot" />蓝方存续</span></div>
          </section>
          <section className="events-section">
            <div className="section-heading"><h3>正式核心事件流</h3><span className="event-count">{visibleEvents.length}</span></div>
            <div className="event-filters">
              {(['all', 'red', 'blue'] as const).map((filter) => <button key={filter} className={eventFilter === filter ? 'selected' : ''} onClick={() => setEventFilter(filter)}>{filter === 'all' ? '全部' : filter === 'red' ? '红方' : '蓝方'}</button>)}
              <button className="export-button" onClick={exportEvents} title="导出当前事件日志" aria-label="导出当前事件日志"><Download size={14} /></button>
            </div>
            <ul className="event-list">
              {visibleEvents.slice(-8).reverse().map((event) => <EventItem key={event.id} event={event} />)}
              {!visibleEvents.length && <li className="empty-events">等待轨迹事件…</li>}
            </ul>
          </section>
          <div className="system-health">
            <div><span><i className="health-ok" />正式核心轨迹</span><strong>{simulation.ready ? '已载入' : '载入中'}</strong></div>
            <div><span>消息投递 / 发送</span><strong>{deliveryRate}%</strong></div>
            <div><span>渲染实例</span><strong>{redCount + blueCount}</strong></div>
            {displayStats.llm && <div><span>LLM 指令覆盖 / 回退</span><strong>{displayStats.llm.active_agents} / {displayStats.llm.fallback_agents}</strong></div>}
            {displayStats.vision && <div><span>CV 活动 / 锁定航迹</span><strong>{displayStats.vision.active_tracks} / {displayStats.vision.locked_tracks}</strong></div>}
          </div>
        </aside>
      </main>

      <footer className="statusbar"><span>FORMAL CORE REPLAY</span><span>物理 {metadata ? Math.round(1 / metadata.time_step_s) : 20} Hz · 决策 {metadata ? Math.round(1 / metadata.control_period_s) : 5} Hz</span><span>轨迹采样 {metadata ? Math.round(1 / metadata.sample_period_s) : 5} Hz · {simulation.replayFrames.length} 帧</span><span className="statusbar-right">AERIS SIMCORE v0.2.0 · 可复现种子 {metadata?.seed ?? '—'}</span></footer>

      {showModel && (
        <div className="modal-backdrop" onMouseDown={(event) => { if (event.target === event.currentTarget) setShowModel(false) }}>
          <section className="model-modal" role="dialog" aria-modal="true" aria-labelledby="model-title">
            <div className="modal-header"><div><span>FORMAL SIMULATION PROVENANCE</span><h2 id="model-title">正式核心与回放边界</h2></div><button className="icon-button" autoFocus onClick={() => setShowModel(false)} aria-label="关闭模型说明"><X size={18} /></button></div>
            <p className="model-intro">页面中的每架无人机位置、速度、电量、飞行模式和任务结果均来自正式仿真核心的记录。Three.js 只负责显示和时间轴播放，不参与物理或任务计算。</p>
            <div className="model-grid">
              <div><Crosshair size={18} /><h3>分布式群控与单机自治</h3><p>24 个编队通过带时延、距离与丢包约束的通信网络执行分布式拍卖；单机运行状态机、预测避障、卡尔曼跟踪、地理围栏和动态能量储备。</p></div>
              <div><Activity size={18} /><h3>混合精度动力学</h3><p>双方各一架由 Gazebo 与真实 ArduPilot Copter SITL 执行刚体、旋翼和姿态控制；其余 1,198 架也使用六自由度姿态、惯量与力矩、推力滞后、阻力、风场和旋翼能耗模型。</p></div>
              <div><Radio size={18} /><h3>通信与感知</h3><p>动态认知保存在各编队的本地表中，通过直连和多跳 gossip 传播。每编队网关具有有限带宽、序列化排队与拥塞丢包，每架无人机使用独立带噪导航估计。</p></div>
              <div><Shield size={18} /><h3>任务判定与机型边界</h3><p>红方统计区域任务完成架次，蓝方统计持续非动能标记。高保真机体使用官方 Iris 代理，DJI 精确惯量、电机与电池曲线尚未标定。</p></div>
            </div>
            <div className="model-formula provenance-line"><span>运行环境</span><code>{metadata?.runtime ?? '正在读取轨迹元数据'}</code></div>
            {displayStats.vision && (
              <div className="physics-validation">
                <h3>传统 CV 感知与火控锁定</h3>
                <div className="physics-validation-grid">
                  <div><span>相机帧 / 传感器</span><strong>{displayStats.vision.camera_frames} / {displayStats.vision.camera_sensors}</strong></div>
                  <div><span>目标检测</span><strong>{displayStats.vision.detections}</strong></div>
                  <div><span>活动航迹 / 锁定</span><strong>{displayStats.vision.active_tracks} / {displayStats.vision.locked_tracks}</strong></div>
                  <div><span>补跟航迹</span><strong>{displayStats.vision.coasting_tracks}</strong></div>
                  <div><span>未关联候选</span><strong>{displayStats.vision.false_candidates}</strong></div>
                </div>
              </div>
            )}
            {displayStats.llm && (
              <div className="physics-validation llm-validation">
                <h3>LLM 分层控制</h3>
                <div className="physics-validation-grid">
                  <div><span>模型</span><strong>{displayStats.llm.model}</strong></div>
                  <div><span>来源</span><strong>{displayStats.llm.provider === 'offline-contract' ? '合约替身' : '实际模型调用'}</strong></div>
                  <div><span>有效单机指令</span><strong>{displayStats.llm.valid_commands}</strong></div>
                  <div><span>当前覆盖 / 回退</span><strong>{displayStats.llm.active_agents} / {displayStats.llm.fallback_agents}</strong></div>
                  <div><span>团队指令 / 总调用</span><strong>{displayStats.llm.team_directives} / {displayStats.llm.calls}</strong></div>
                  <div><span>最近调用延迟</span><strong>{displayStats.llm.last_call_latency_s.toFixed(2)} s</strong></div>
                </div>
                {displayStats.llm.last_error && <p className="llm-error">{displayStats.llm.last_error}</p>}
              </div>
            )}
            {displayStats.physics && (
              <div className="physics-validation">
                <h3>本次记录累计物理验收</h3>
                <div className="physics-validation-grid">
                  <div><span>碰撞 / 地面接触</span><strong>{displayStats.physics.collision_count} / {displayStats.physics.ground_contacts}</strong></div>
                  <div><span>最小旋翼间距余量</span><strong>{displayStats.physics.minimum_clearance_m === null ? '待采样' : `${displayStats.physics.minimum_clearance_m.toFixed(3)} m`}</strong></div>
                  <div><span>最低活动高度</span><strong>{displayStats.physics.minimum_active_altitude_m.toFixed(3)} m</strong></div>
                  <div><span>最大倾角</span><strong>{displayStats.physics.max_tilt_deg.toFixed(2)}°</strong></div>
                  <div><span>电量守恒误差</span><strong>{displayStats.physics.energy_balance_error_wh.toExponential(2)} Wh</strong></div>
                </div>
              </div>
            )}
            <button className="button primary modal-confirm" onClick={() => setShowModel(false)}>返回回放</button>
          </section>
        </div>
      )}
    </div>
  )
}
