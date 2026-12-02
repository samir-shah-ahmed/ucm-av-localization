import { acousticRangeStd, aoaStd, type AcousticNoise } from '../sensors/noise.ts'
import { bodyBearing, rangeMeas, tdoaMeas, worldBearing } from '../fusion/meas.ts'

export interface GdopStation {
  x: number
  y: number
  enabled: boolean
  heading: number
}

export interface Heatmap {
  minX: number
  minY: number
  cell: number
  cols: number
  rows: number
  /** Position CRLB σ in meters. Infinity where the geometry does not fix a point. */
  sigma: Float32Array
}

/**
 * Conditional position CRLB (meters, √(σx²+σy²)) from the enabled acoustic geometry.
 * Heading is treated as known, so vehicle AoA contributes. Lidar and radar are
 * map-relative and are not part of this station-layout figure.
 */
export function positionSigma(args: {
  x: number
  y: number
  theta: number
  stations: GdopStation[]
  los: (x: number, y: number, sx: number, sy: number) => boolean
  mode: 'auto' | 'tdoa' | 'toa'
  noise: AcousticNoise
  stationAoa: boolean
  vehicleAoa: boolean
  aoaBase: number
}): { sigma: number; count: number } {
  const usable = args.stations.filter((s) => {
    if (!s.enabled) return false
    const r = Math.hypot(args.x - s.x, args.y - s.y)
    if (r > acousticMax(args.noise) || r < 0.5) return false
    return args.los(args.x, args.y, s.x, s.y)
  })
  let fim00 = 0
  let fim01 = 0
  let fim11 = 0
  let count = 0
  const add = (hx: number, hy: number, variance: number) => {
    if (!(variance > 0)) return
    const w = 1 / variance
    fim00 += hx * hx * w
    fim01 += hx * hy * w
    fim11 += hy * hy * w
    count++
  }

  const mode = args.mode === 'auto' ? (usable.length >= 2 ? 'tdoa' : 'toa') : args.mode
  if (mode === 'toa') {
    for (const s of usable) {
      const m = rangeMeas(args.x, args.y, s.x, s.y, 0)
      const r = Math.hypot(args.x - s.x, args.y - s.y)
      add(m.H[0]!, m.H[1]!, acousticRangeStd(r, args.noise) ** 2)
    }
  } else if (usable.length >= 2) {
    const ref = usable[0]!
    const r0 = Math.hypot(args.x - ref.x, args.y - ref.y)
    const v0 = acousticRangeStd(r0, args.noise) ** 2
    for (const s of usable.slice(1)) {
      const m = tdoaMeas(args.x, args.y, s.x, s.y, ref.x, ref.y)
      const r = Math.hypot(args.x - s.x, args.y - s.y)
      add(m.H[0]!, m.H[1]!, acousticRangeStd(r, args.noise) ** 2 + v0)
    }
  }

  if (args.stationAoa) {
    for (const s of usable) {
      const m = worldBearing(args.x, args.y, s.x, s.y, s.heading)
      const r = Math.hypot(args.x - s.x, args.y - s.y)
      add(m.H[0]!, m.H[1]!, aoaStd(r, args.aoaBase, args.noise.ultrasonic) ** 2)
    }
  }
  if (args.vehicleAoa) {
    for (const s of usable) {
      const m = bodyBearing(args.x, args.y, args.theta, s.x, s.y)
      const r = Math.hypot(args.x - s.x, args.y - s.y)
      add(m.H[0]!, m.H[1]!, aoaStd(r, args.aoaBase, args.noise.ultrasonic) ** 2)
    }
  }

  const det = fim00 * fim11 - fim01 * fim01
  if (count < 2 || det < 1e-8) return { sigma: Number.POSITIVE_INFINITY, count }
  const tr = (fim11 + fim00) / det
  return { sigma: Math.sqrt(Math.max(tr, 0)), count }
}

function acousticMax(noise: AcousticNoise): number {
  return noise.ultrasonic ? Math.min(noise.maxRange, 30) : noise.maxRange
}

export function computeHeatmap(args: {
  minX: number
  minY: number
  maxX: number
  maxY: number
  cell: number
  theta: number
  stations: GdopStation[]
  los: (x: number, y: number, sx: number, sy: number) => boolean
  mode: 'auto' | 'tdoa' | 'toa'
  noise: AcousticNoise
  stationAoa: boolean
  vehicleAoa: boolean
  aoaBase: number
}): Heatmap {
  const cols = Math.max(1, Math.ceil((args.maxX - args.minX) / args.cell))
  const rows = Math.max(1, Math.ceil((args.maxY - args.minY) / args.cell))
  const sigma = new Float32Array(cols * rows)
  for (let row = 0; row < rows; row++) {
    for (let col = 0; col < cols; col++) {
      const x = args.minX + (col + 0.5) * args.cell
      const y = args.minY + (row + 0.5) * args.cell
      sigma[row * cols + col] = positionSigma({ ...args, x, y }).sigma
    }
  }
  return { minX: args.minX, minY: args.minY, cell: args.cell, cols, rows, sigma }
}
