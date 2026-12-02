import type { AcousticPath } from './rays.ts'
import type { Vec2 } from '../world/geom.ts'

export type ArrivalLabel = 'LOS' | 'multipath' | 'NLOS'

export interface Arrival {
  range: number
  amplitude: number
  angle: number
  kind: AcousticPath['kind']
  points: Vec2[]
  order: number
}

export interface GateResult {
  accept: boolean
  nis: number
}

export interface SelectResult {
  arrival: Arrival | null
  label: ArrivalLabel
  /** True when this arrival is not the direct line-of-sight path. */
  outlier: boolean
}

/** Loudest peak. This is what a plain matched filter does, and it will lock onto an echo. */
export function pickStrongest(arrivals: Arrival[]): Arrival | null {
  let best: Arrival | null = null
  for (const arrival of arrivals) {
    if (!best || arrival.amplitude > best.amplitude) best = arrival
  }
  return best
}

/**
 * Earliest peak that is still a real lobe, not a sidelobe.
 * `ratio` is the fraction of the loudest amplitude required.
 */
export function pickFirstArrival(arrivals: Arrival[], ratio = 0.2): Arrival | null {
  if (arrivals.length === 0) return null
  let loud = 0
  for (const arrival of arrivals) loud = Math.max(loud, arrival.amplitude)
  const sorted = arrivals.slice().sort((a, b) => a.range - b.range)
  for (const arrival of sorted) {
    if (arrival.amplitude >= ratio * loud) return arrival
  }
  return sorted[0] ?? null
}

export function labelArrival(arrival: Arrival | null, hadDirect: boolean): ArrivalLabel {
  if (!arrival) return hadDirect ? 'LOS' : 'NLOS'
  if (arrival.kind === 'direct') return 'LOS'
  return hadDirect ? 'multipath' : 'NLOS'
}

/**
 * Chi-square gate on a scalar innovation. `variance` is the predicted
 * measurement variance from the pose prior (H P Hᵀ), not the sensor noise.
 * Default threshold is the 0.99 point of chi-square with 1 degree of freedom.
 */
export function innovationGate(measured: number, predicted: number, variance: number, gate = 6.63): GateResult {
  const v = Math.max(variance, 1e-8)
  const nis = ((measured - predicted) ** 2) / v
  return { accept: nis <= gate && Number.isFinite(nis), nis }
}

/**
 * Range and variance implied by a pose covariance. The variance has a floor
 * so a brand-new, very small P does not reject ordinary noise.
 */
export function predictedRange(
  px: number,
  py: number,
  sx: number,
  sy: number,
  pxx: number,
  pxy: number,
  pyy: number,
): { range: number; variance: number } {
  const dx = px - sx
  const dy = py - sy
  const range = Math.hypot(dx, dy)
  const r = Math.max(range, 1e-3)
  const hx = dx / r
  const hy = dy / r
  const variance = hx * hx * pxx + 2 * hx * hy * pxy + hy * hy * pyy
  return { range, variance: Math.max(variance, 0.04) }
}

/** Huber inflation of the measurement variance. Large innovations are down-weighted, not deleted. */
export function huberVariance(rVar: number, innovation: number, k = 1.345): number {
  const sigma = Math.sqrt(Math.max(rVar, 1e-12))
  const abs = Math.abs(innovation)
  if (abs <= k * sigma) return rVar
  return rVar * (abs / (k * sigma))
}

/** Cauchy inflation. Heavier tails than Huber, for arrivals that are merely suspicious. */
export function cauchyVariance(rVar: number, innovation: number): number {
  const sigma = Math.sqrt(Math.max(rVar, 1e-12))
  const u = innovation / sigma
  return rVar * (1 + u * u)
}

export interface StationResidual {
  id: string
  residual: number
  variance: number
}

/**
 * Leave-one-out over a station set. Returns the id of a station whose
 * normalized residual is large while the rest of the set agrees.
 */
export function leaveOneOut(items: StationResidual[]): string | null {
  if (items.length < 3) return null
  const scored = items.map((item) => ({
    id: item.id,
    nis: (item.residual ** 2) / Math.max(item.variance, 1e-8),
  }))
  scored.sort((a, b) => b.nis - a.nis)
  const worst = scored[0]!
  const rest = scored.slice(1).sort((a, b) => a.nis - b.nis)
  const median = rest[rest.length >> 1]!.nis
  if (worst.nis > 6.63 && median < 3.84) return worst.id
  return null
}

/**
 * A lidar or radar return sitting in front of the station, along the ray,
 * means the acoustic path is not clear.
 */
export function returnsBlockPath(origin: Vec2, target: Vec2, returns: Vec2[], slack = 2): boolean {
  const dx = target.x - origin.x
  const dy = target.y - origin.y
  const range = Math.hypot(dx, dy)
  if (range < 1.5) return false
  const ux = dx / range
  const uy = dy / range
  for (const point of returns) {
    const px = point.x - origin.x
    const py = point.y - origin.y
    const along = px * ux + py * uy
    if (along < 1 || along > range - slack) continue
    const cross = Math.abs(px * uy - py * ux)
    if (cross < 1.25) return true
  }
  return false
}

export interface AcousticChoice {
  range: number | null
  label: ArrivalLabel
  outlier: boolean
  rejected: boolean
  points: Vec2[]
  angle: number
}

/** Plain matched filter: loudest arrival, no geometric gate. */
export function chooseBare(arrivals: Arrival[]): AcousticChoice {
  const hadDirect = arrivals.some((a) => a.kind === 'direct')
  const arrival = pickStrongest(arrivals)
  const label = labelArrival(arrival, hadDirect)
  return {
    range: arrival?.range ?? null,
    label,
    outlier: label !== 'LOS',
    rejected: arrival === null,
    points: arrival?.points ?? [],
    angle: arrival?.angle ?? 0,
  }
}

/**
 * First arrival, then a pose-prior gate. Echoes and NLOS-only paths are
 * rejected when they disagree with the predicted direct range. A lidar or
 * radar return in front of the station rejects the reading as well.
 */
export function chooseMitigated(args: {
  arrivals: Arrival[]
  predicted: number
  variance: number
  blockedByReturns: boolean
}): AcousticChoice {
  const hadDirect = args.arrivals.some((a) => a.kind === 'direct')
  const arrival = pickFirstArrival(args.arrivals)
  const label = labelArrival(arrival, hadDirect)
  const empty: AcousticChoice = {
    range: null,
    label,
    outlier: true,
    rejected: true,
    points: [],
    angle: 0,
  }
  if (!arrival) return empty
  if (args.blockedByReturns) {
    return { ...empty, label: hadDirect ? 'LOS' : label, outlier: !hadDirect, points: arrival.points, angle: arrival.angle }
  }
  const gate = innovationGate(arrival.range, args.predicted, Math.max(args.variance, 1))
  return {
    range: arrival.range,
    label,
    outlier: label !== 'LOS',
    rejected: !gate.accept,
    points: arrival.points,
    angle: arrival.angle,
  }
}

export function pathsToArrivals(paths: AcousticPath[]): Arrival[] {
  return paths.map((path) => ({
    range: path.length,
    amplitude: path.amplitude,
    angle: path.angle,
    kind: path.kind,
    points: path.points,
    order: path.order,
  }))
}
