import { rad } from '../math/angles.ts'

export type AcousticMode = 'auto' | 'tdoa' | 'toa'
export type DriveMode = 'route' | 'manual'
export type PresetName = 'all' | 'dead' | 'acoustic' | 'lidar' | 'radar'

export interface SimConfig {
  temperatureC: number
  acoustic: {
    enabled: boolean
    mode: AcousticMode
    vehicleAoa: boolean
    stationAoa: boolean
    ultrasonic: boolean
    sigmaTime: number
    sigmaSync: number
    multipathProb: number
    multipathExcess: number
    maxRange: number
    aoaSigma: number
  }
  radar: {
    enabled: boolean
    doppler: boolean
    sigmaRange: number
    sigmaBearing: number
    sigmaDoppler: number
    maxRange: number
  }
  lidar: {
    enabled: boolean
    sigmaRange: number
    sigmaBearing: number
    fov: number
    maxRange: number
    angleStep: number
  }
  imu: {
    enabled: boolean
    sigmaGyro: number
    sigmaAccel: number
    biasWalk: number
    trueBias: number
  }
  wheel: {
    enabled: boolean
    sigmaV: number
    sigmaW: number
  }
}

export function defaultConfig(): SimConfig {
  return {
    temperatureC: 22,
    acoustic: {
      enabled: true,
      mode: 'auto',
      vehicleAoa: true,
      stationAoa: false,
      ultrasonic: false,
      sigmaTime: 0.00035,
      sigmaSync: 0.00025,
      multipathProb: 0.05,
      multipathExcess: 7,
      maxRange: 130,
      aoaSigma: rad(2.2),
    },
    radar: {
      enabled: true,
      doppler: true,
      sigmaRange: 0.18,
      sigmaBearing: rad(1.4),
      sigmaDoppler: 0.08,
      maxRange: 75,
    },
    lidar: {
      enabled: true,
      sigmaRange: 0.06,
      sigmaBearing: rad(0.45),
      fov: rad(270),
      maxRange: 38,
      angleStep: rad(2),
    },
    imu: {
      enabled: true,
      sigmaGyro: 0.004,
      sigmaAccel: 0.25,
      biasWalk: 0.0006,
      trueBias: 0.01,
    },
    wheel: {
      enabled: true,
      sigmaV: 0.05,
      sigmaW: 0.018,
    },
  }
}

export function applyPreset(base: SimConfig, preset: PresetName): SimConfig {
  const cfg = structuredClone(base)
  const allOff = () => {
    cfg.acoustic.enabled = false
    cfg.acoustic.vehicleAoa = false
    cfg.acoustic.stationAoa = false
    cfg.radar.enabled = false
    cfg.lidar.enabled = false
    cfg.imu.enabled = false
    cfg.wheel.enabled = false
  }
  if (preset === 'all') {
    const fresh = defaultConfig()
    fresh.temperatureC = base.temperatureC
    return fresh
  }
  if (preset === 'dead') {
    allOff()
    cfg.imu.enabled = true
    cfg.wheel.enabled = true
    return cfg
  }
  if (preset === 'acoustic') {
    allOff()
    cfg.acoustic.enabled = true
    cfg.acoustic.vehicleAoa = true
    cfg.wheel.enabled = true
    return cfg
  }
  if (preset === 'lidar') {
    allOff()
    cfg.lidar.enabled = true
    cfg.wheel.enabled = true
    cfg.imu.enabled = true
    return cfg
  }
  allOff()
  cfg.radar.enabled = true
  cfg.imu.enabled = true
  cfg.wheel.enabled = true
  return cfg
}
