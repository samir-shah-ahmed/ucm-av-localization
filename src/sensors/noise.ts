import { speedOfSound } from '../math/enu.ts'

export interface AcousticNoise {
  temperatureC: number
  /** White timing noise, seconds. */
  sigmaTime: number
  /** Per-station fixed clock error, seconds. Included in the filter's R. */
  sigmaSync: number
  ultrasonic: boolean
  maxRange: number
}

export function soundSpeed(cfg: AcousticNoise): number {
  return speedOfSound(cfg.temperatureC)
}

/** Nominal line-of-sight range standard deviation, meters. Grows as the chirp is absorbed. */
export function acousticRangeStd(range: number, cfg: AcousticNoise): number {
  const c = soundSpeed(cfg)
  const alpha = cfg.ultrasonic ? 0.05 : 0.003
  const atten = Math.exp(-alpha * Math.max(range, 1))
  const timing = Math.hypot(cfg.sigmaTime, cfg.sigmaSync)
  return (c * timing) / Math.max(atten, 0.07)
}

export function acousticMaxRange(cfg: AcousticNoise): number {
  return cfg.ultrasonic ? Math.min(cfg.maxRange, 30) : cfg.maxRange
}

export function aoaStd(range: number, base: number, ultrasonic: boolean): number {
  const alpha = ultrasonic ? 0.05 : 0.003
  const atten = Math.exp(-alpha * Math.max(range, 1))
  return base / Math.max(atten, 0.12)
}
