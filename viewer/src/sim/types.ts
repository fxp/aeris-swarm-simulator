export type Team = 'red' | 'blue'

export interface SimConfig {
  redCount: number
  blueCount: number
  redAggression: number
  blueResponse: number
  wind: number
  linkQuality: number
  seed: number
}

export interface LLMMetrics {
  provider: string
  model: string
  endpoint: string
  calls: number
  failures: number
  invalid_commands: number
  valid_commands: number
  active_agents: number
  fallback_agents: number
  pending_requests: number
  prompt_tokens: number
  completion_tokens: number
  last_call_latency_s: number
  last_error: string
  team_directives: number
}

export interface VisionMetrics {
  camera_frames: number
  camera_sensors: number
  detections: number
  false_candidates: number
  active_tracks: number
  locked_tracks: number
  coasting_tracks: number
}

export interface PhysicsMetrics {
  max_quaternion_error: number
  max_tilt_deg: number
  max_angular_rate_dps: number
  max_speed_ratio: number
  minimum_altitude_m: number
  minimum_active_altitude_m: number
  minimum_distance_m: number | null
  minimum_clearance_m: number | null
  collision_count: number
  ground_contacts: number
  energy_balance_error_wh: number
}

export interface SimStats {
  time: number
  redActive: number
  blueActive: number
  redLost: number
  blueLost: number
  intercepted: number
  breached: number
  redBattery: number
  blueBattery: number
  detected: number
  phase: string
  finished: boolean
  messagesSent?: number
  messagesDelivered?: number
  messagesDropped?: number
  frameCount?: number
  llm?: LLMMetrics | null
  vision?: VisionMetrics | null
  physics?: PhysicsMetrics
}

export interface SimEvent {
  id: number
  time: number
  team: Team | 'system'
  kind: 'launch' | 'detect' | 'intercept' | 'breach' | 'return' | 'info'
  title: string
  detail: string
}

export interface FrameData {
  positions: Float32Array
  velocities: Float32Array
  orientations?: Float32Array
  teams: Uint8Array
  states: Uint8Array
  battery: Float32Array
  stats: SimStats
}

export interface ReplayFrame extends FrameData {
  capturedAt: number
}

export const DEFAULT_CONFIG: SimConfig = {
  redCount: 600,
  blueCount: 600,
  redAggression: 0.72,
  blueResponse: 0.78,
  wind: 8,
  linkQuality: 0.96,
  seed: 20261212,
}

export const DRONE_STATES = [
  '初始部署', '区域任务', '搜索', '持续标记', '安全返航', '悬停待命', '任务完成', '标记失效',
] as const

export const STATE_LABELS = {
  red: ['初始部署', '区域勘测', '搜索', '协同跟踪', '安全返航', '悬停待命', '任务完成', '失效'],
  blue: ['初始部署', '巡逻转场', '搜索', '非动能标记', '安全返航', '悬停待命', '任务完成', '失效'],
} as const

export interface ReplayMetadata {
  kind: 'metadata'
  format: 'aeris-formal-replay'
  version: 1
  recorded_at: string
  source: string
  runtime: string
  fidelity: 'mixed' | 'task-level'
  scenario: string
  seed: number
  duration_s: number
  time_step_s: number
  control_period_s: number
  sample_period_s: number
  red_count: number
  blue_count: number
  squads_per_team: number
  high_fidelity_per_team: number
  wind_mps: number[]
  communication: { reliability: number; base_latency_s: number }
  teams: number[]
  external_agents: number[]
  llm?: LLMMetrics | null
  vision?: VisionMetrics | null
  airframes: {
    model: string
    manufacturer: string
    battery_wh: number
    max_horizontal_speed_mps: number
    mass_kg: number
  }[]
}

export function emptyStats(config: SimConfig = DEFAULT_CONFIG): SimStats {
  return {
    time: 0,
    redActive: config.redCount,
    blueActive: config.blueCount,
    redLost: 0,
    blueLost: 0,
    intercepted: 0,
    breached: 0,
    redBattery: 100,
    blueBattery: 100,
    detected: 0,
    phase: '集群部署',
    finished: false,
  }
}
