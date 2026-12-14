import { useCallback, useEffect, useRef, useState } from 'react'
import { emptyStats } from '../sim/types'
import type { FrameData, ReplayFrame, ReplayMetadata, SimEvent, SimStats } from '../sim/types'

interface HistoryPoint {
  time: number
  red: number
  blue: number
  intercepted: number
}

interface RawFrame {
  kind: 'frame'
  positions: number[][]
  velocities: number[][]
  orientations?: number[][]
  battery_percent: number[]
  modes: number[]
  stats: Record<string, unknown> & {
    time_s: number
    red_active: number
    blue_active: number
    red_complete: number
    red_disabled: number
    blue_disabled: number
    nonkinetic_tags: number
    red_battery_percent: number
    blue_battery_percent: number
    tracking: number
    messages_sent: number
    messages_delivered: number
    messages_dropped: number
    finished: boolean
  }
}

function mapStats(raw: RawFrame['stats'], frameCount: number): SimStats {
  return {
    time: raw.time_s,
    redActive: raw.red_active,
    blueActive: raw.blue_active,
    redLost: raw.red_disabled,
    blueLost: raw.blue_disabled,
    intercepted: raw.nonkinetic_tags,
    breached: raw.red_complete,
    redBattery: raw.red_battery_percent,
    blueBattery: raw.blue_battery_percent,
    detected: raw.tracking,
    phase: raw.finished ? '演练结束' : raw.tracking > 0 ? '区域任务与协同跟踪' : '分布式编队任务执行',
    finished: raw.finished,
    messagesSent: raw.messages_sent,
    messagesDelivered: raw.messages_delivered,
    messagesDropped: raw.messages_dropped,
    frameCount,
    llm: raw.llm as SimStats['llm'],
    vision: raw.vision as SimStats['vision'],
    physics: raw.physics as SimStats['physics'],
  }
}

function mapEvents(records: Record<string, unknown>[], metadata: ReplayMetadata): SimEvent[] {
  const start: SimEvent = {
    id: 0,
    time: 0,
    team: 'system',
    kind: 'info',
    title: '正式仿真轨迹已载入',
    detail: `${metadata.red_count + metadata.blue_count} 架 · ${metadata.squads_per_team * 2} 个编队 · 种子 ${metadata.seed}`,
  }
  const events = records.map<SimEvent>((record, index) => {
    const kind = String(record.event)
    const agentId = Number(record.agent_id ?? record.red_id ?? 0)
    const team = agentId < metadata.red_count ? 'red' : 'blue'
    const code = `${team === 'red' ? 'R' : 'B'}-${String(team === 'red' ? agentId + 1 : agentId - metadata.red_count + 1).padStart(3, '0')}`
    if (kind === 'nonkinetic_tag') {
      const blueId = Number(record.blue_id)
      return {
        id: index + 1, time: Number(record.time_s), team: 'blue', kind: 'intercept',
        title: '蓝方完成非动能标记',
        detail: `B-${String(blueId - metadata.red_count + 1).padStart(3, '0')} 对 ${code} 持续满足标记条件`,
      }
    }
    if (kind === 'llm_decision') {
      return {
        id: index + 1, time: Number(record.time_s), team: 'system', kind: 'info', title: 'LLM 团队与编队协同决策',
        detail: `${record.scope} · ${record.model} · ${record.latency_s}s · 当前覆盖 ${record.active_agents} 架`,
      }
    }
    if (kind === 'survey_complete') {
      return { id: index + 1, time: Number(record.time_s), team, kind: 'breach', title: '红方区域任务完成', detail: `${code} 完成任务区驻留要求` }
    }
    if (kind === 'safety_return') {
      return { id: index + 1, time: Number(record.time_s), team, kind: 'return', title: '单机安全约束触发返航', detail: `${code} 根据能量、风场或围栏约束返航` }
    }
    return { id: index + 1, time: Number(record.time_s), team, kind: 'info', title: '电量耗尽', detail: `${code} 退出本轮任务` }
  })
  return [start, ...events]
}

export function useSimulation() {
  const framesRef = useRef<ReplayFrame[]>([])
  const liveFrameRef = useRef<FrameData | null>(null)
  const listenersRef = useRef(new Set<(frame: FrameData) => void>())
  const timeRef = useRef(0)
  const indexRef = useRef(0)
  const lastStatsUpdate = useRef(0)
  const [metadata, setMetadata] = useState<ReplayMetadata | null>(null)
  const [stats, setStats] = useState<SimStats>(emptyStats())
  const [events, setEvents] = useState<SimEvent[]>([])
  const [history, setHistory] = useState<HistoryPoint[]>([])
  const [replayFrames, setReplayFrames] = useState<ReplayFrame[]>([])
  const [currentIndex, setCurrentIndex] = useState(0)
  const [running, setRunning] = useState(false)
  const [speed, setSpeed] = useState(1)
  const [ready, setReady] = useState(false)
  const [error, setError] = useState<string | null>(null)
  const [loadedBytes, setLoadedBytes] = useState(0)
  const [loadAttempt, setLoadAttempt] = useState(0)

  const emit = useCallback((index: number, force = false) => {
    const frame = framesRef.current[index]
    if (!frame) return
    indexRef.current = index
    liveFrameRef.current = frame
    listenersRef.current.forEach((listener) => listener(frame))
    const now = performance.now()
    if (force || now - lastStatsUpdate.current >= 100) {
      lastStatsUpdate.current = now
      setStats(frame.stats)
      setCurrentIndex(index)
    }
  }, [])

  useEffect(() => {
    const controller = new AbortController()
    let disposed = false
    const load = async () => {
      setReady(false)
      setRunning(false)
      setError(null)
      setLoadedBytes(0)
      framesRef.current = []
      liveFrameRef.current = null
      try {
        const requestedTrace = new URLSearchParams(window.location.search).get('trace')
        const traceName = requestedTrace === 'llm' ? 'aeris-llm' : requestedTrace === 'vision' ? 'aeris-vision' : 'aeris-a07'
        const response = await fetch(`${import.meta.env.BASE_URL}replay/${traceName}.replay`, { signal: controller.signal })
        if (!response.ok) throw new Error(`轨迹读取失败：HTTP ${response.status}`)
        const compressed = await response.arrayBuffer()
        if (disposed) return
        setLoadedBytes(compressed.byteLength)
        if (typeof DecompressionStream === 'undefined') throw new Error('当前浏览器不支持 gzip 轨迹解压，请使用新版 Chrome 或 Edge')
        const stream = new Blob([compressed]).stream().pipeThrough(new DecompressionStream('gzip'))
        const text = await new Response(stream).text()
        if (disposed) return
        let meta: ReplayMetadata | null = null
        let eventRecords: Record<string, unknown>[] = []
        const frames: ReplayFrame[] = []
        const points: HistoryPoint[] = []
        let teams = new Uint8Array()
        let lastSecond = -1
        for (const line of text.split('\n')) {
          if (!line) continue
          const record = JSON.parse(line)
          if (record.kind === 'metadata') {
            meta = record as ReplayMetadata
            if (meta.format !== 'aeris-formal-replay' || meta.version !== 1) throw new Error('轨迹格式或版本不受支持')
            teams = Uint8Array.from(meta.teams)
          } else if (record.kind === 'events') {
            eventRecords = record.events
          } else if (record.kind === 'frame') {
            if (!meta) throw new Error('轨迹缺少仿真元数据')
            const raw = record as RawFrame
            const second = Math.floor(raw.stats.time_s)
            const frame: ReplayFrame = {
              positions: Float32Array.from(raw.positions.flat()),
              velocities: Float32Array.from(raw.velocities.flat()),
              orientations: raw.orientations ? Float32Array.from(raw.orientations.flat()) : undefined,
              battery: Float32Array.from(raw.battery_percent),
              states: Uint8Array.from(raw.modes),
              teams,
              stats: mapStats(raw.stats, frames.length),
              capturedAt: raw.stats.time_s,
            }
            frames.push(frame)
            if (second !== lastSecond) {
              lastSecond = second
              points.push({ time: second, red: frame.stats.redActive, blue: frame.stats.blueActive, intercepted: frame.stats.intercepted })
            }
          }
        }
        if (!meta || frames.length < 2) throw new Error('轨迹中没有足够的回放帧')
        framesRef.current = frames
        timeRef.current = 0
        indexRef.current = 0
        setMetadata(meta)
        setReplayFrames(frames)
        setHistory(points)
        setEvents(mapEvents(eventRecords, meta))
        setStats(frames[0].stats)
        setCurrentIndex(0)
        liveFrameRef.current = frames[0]
        setReady(true)
        setRunning(true)
      } catch (cause) {
        if (disposed || (cause instanceof DOMException && cause.name === 'AbortError')) return
        setError(cause instanceof Error ? cause.message : '无法读取正式仿真轨迹')
      }
    }
    void load()
    return () => {
      disposed = true
      controller.abort()
    }
  }, [loadAttempt])

  useEffect(() => {
    if (!ready || !running || !metadata) return
    let animation = 0
    let previous = performance.now()
    const tick = (now: number) => {
      const elapsed = Math.min(0.1, (now - previous) / 1000) * speed
      previous = now
      timeRef.current += elapsed
      const frames = framesRef.current
      const lastIndex = frames.length - 1
      const nextIndex = Math.min(lastIndex, Math.floor((timeRef.current + 1e-6) / metadata.sample_period_s))
      if (nextIndex >= lastIndex || timeRef.current >= metadata.duration_s) {
        timeRef.current = frames[lastIndex].stats.time
        emit(lastIndex, true)
        setRunning(false)
        return
      }
      if (nextIndex !== indexRef.current) emit(nextIndex)
      animation = requestAnimationFrame(tick)
    }
    animation = requestAnimationFrame(tick)
    return () => cancelAnimationFrame(animation)
  }, [emit, metadata, ready, running, speed])

  const seek = useCallback((index: number) => {
    const bounded = Math.max(0, Math.min(framesRef.current.length - 1, index))
    const frame = framesRef.current[bounded]
    if (!frame) return
    setRunning(false)
    timeRef.current = frame.stats.time
    emit(bounded, true)
  }, [emit])

  const reset = useCallback(() => {
    timeRef.current = 0
    emit(0, true)
    setRunning(true)
  }, [emit])

  const subscribe = useCallback((listener: (frame: FrameData) => void) => {
    listenersRef.current.add(listener)
    if (liveFrameRef.current) listener(liveFrameRef.current)
    return () => listenersRef.current.delete(listener)
  }, [])

  return {
    stats, events, history, replayFrames, liveFrameRef, metadata, currentIndex,
    running, speed, ready, error, loadedBytes,
    setRunning, setSpeed, reset, seek, subscribe,
    reload: () => setLoadAttempt((value) => value + 1),
  }
}
