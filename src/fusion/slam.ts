import { wrapPi } from '../math/angles.ts'
import {
  addMat,
  cloneVec,
  eye,
  mat,
  matMul,
  matVec,
  symmetrize,
  transpose,
  type Mat,
  type Vec,
} from '../math/linalg.ts'
import { BG, CB, TH, V, X, Y } from './meas.ts'
import type { PredictInput } from './ekf.ts'

const NV = 6

export type LandmarkKind = 'station' | 'source' | 'reflector'

export interface LandmarkInfo {
  id: string
  name: string
  kind: LandmarkKind
  /** State index of the landmark's x coordinate. */
  index: number
  surveyed: boolean
  truthX: number
  truthY: number
  /** Accepted updates that touched this landmark. */
  updates: number
}

export interface SlamUpdate {
  accepted: boolean
  innovation: number
  nis: number
}

/**
 * EKF-SLAM on the plane. The vehicle block matches the map-fixed filter.
 * Each landmark adds [lx, ly]. Landmarks are stationary, so the motion model
 * touches only the vehicle block and carries the cross-covariance with it.
 * Two surveyed stations, plus a GPS-like prior on the start, fix the gauge.
 */
export class SlamFilter {
  x: Vec
  P: Mat
  readonly landmarks: LandmarkInfo[] = []
  /** First bearing of a source that is not in the state yet, keyed by source id. */
  private pending = new Map<string, { x: number; y: number; theta: number; bearing: number; range: number | null }>()

  constructor(vehicle: Vec, pDiag: Vec) {
    if (vehicle.length !== NV || pDiag.length !== NV) throw new Error('vehicle state is length 6')
    this.x = cloneVec(vehicle)
    this.P = mat(NV, NV)
    for (let i = 0; i < NV; i++) this.P[i]![i] = pDiag[i]!
  }

  pose(): { x: number; y: number; theta: number; v: number; gyroBias: number; clockBias: number } {
    return {
      x: this.x[X]!,
      y: this.x[Y]!,
      theta: this.x[TH]!,
      v: this.x[V]!,
      gyroBias: this.x[BG]!,
      clockBias: this.x[CB]!,
    }
  }

  positionCov(): { xx: number; xy: number; yy: number } {
    return { xx: this.P[X]![X]!, xy: this.P[X]![Y]!, yy: this.P[Y]![Y]! }
  }

  landmark(id: string): LandmarkInfo | undefined {
    return this.landmarks.find((mark) => mark.id === id)
  }

  landmarkCov(id: string): { x: number; y: number; xx: number; xy: number; yy: number } | null {
    const mark = this.landmark(id)
    if (!mark) return null
    const i = mark.index
    return {
      x: this.x[i]!,
      y: this.x[i + 1]!,
      xx: this.P[i]![i]!,
      xy: this.P[i]![i + 1]!,
      yy: this.P[i + 1]![i + 1]!,
    }
  }

  /** Cart position NEES against a known truth. Expect about 2 for a consistent filter. */
  cartNees(truthX: number, truthY: number): number {
    const ex = truthX - this.x[X]!
    const ey = truthY - this.x[Y]!
    const a = this.P[X]![X]!
    const b = this.P[X]![Y]!
    const c = this.P[Y]![Y]!
    const det = a * c - b * b
    if (det < 1e-12) return 0
    return (ex * (c * ex - b * ey) + ey * (-b * ex + a * ey)) / det
  }

  meanLandmarkError(): number {
    return this.meanOf(this.landmarks.filter((mark) => !mark.surveyed))
  }

  /** Error of free landmarks that have been updated at least once. */
  observedLandmarkError(): number {
    const seen = this.landmarks.filter((mark) => !mark.surveyed && mark.updates > 0)
    return this.meanOf(seen.length > 0 ? seen : this.landmarks.filter((mark) => !mark.surveyed))
  }

  private meanOf(marks: LandmarkInfo[]): number {
    if (marks.length === 0) return 0
    let sum = 0
    for (const mark of marks) {
      sum += Math.hypot(this.x[mark.index]! - mark.truthX, this.x[mark.index + 1]! - mark.truthY)
    }
    return sum / marks.length
  }

  addLandmark(args: {
    id: string
    name: string
    kind: LandmarkKind
    x: number
    y: number
    std: number
    surveyed?: boolean
    truthX: number
    truthY: number
  }): LandmarkInfo {
    const existing = this.landmark(args.id)
    if (existing) return existing
    const index = this.x.length
    const n = index + 2
    const nextX = this.x.slice()
    nextX.push(args.x, args.y)
    const nextP = mat(n, n)
    for (let i = 0; i < index; i++) {
      for (let j = 0; j < index; j++) nextP[i]![j] = this.P[i]![j]!
    }
    const v = args.std * args.std
    nextP[index]![index] = v
    nextP[index + 1]![index + 1] = v
    this.x = nextX
    this.P = nextP
    const info: LandmarkInfo = {
      id: args.id,
      name: args.name,
      kind: args.kind,
      index,
      surveyed: args.surveyed ?? false,
      truthX: args.truthX,
      truthY: args.truthY,
      updates: 0,
    }
    this.landmarks.push(info)
    return info
  }

  predict(input: PredictInput): void {
    const dt = input.dt
    if (!(dt > 0)) return
    const n = this.x.length
    const usingWheel = input.wheelSpeed !== undefined
    const accel = input.accel ?? 0
    const vIn = usingWheel ? input.wheelSpeed! : this.x[V]! + accel * dt
    const omega = input.yawRate - this.x[BG]!
    const half = this.x[TH]! + 0.5 * omega * dt
    const c = Math.cos(half)
    const s = Math.sin(half)
    const dvInDv = usingWheel ? 0 : 1

    const F = eye(NV)
    F[X]![TH] = -vIn * s * dt
    F[X]![V] = dvInDv * c * dt
    F[X]![BG] = vIn * s * 0.5 * dt * dt
    F[Y]![TH] = vIn * c * dt
    F[Y]![V] = dvInDv * s * dt
    F[Y]![BG] = -vIn * c * 0.5 * dt * dt
    F[TH]![BG] = -dt
    F[V]![V] = dvInDv

    const Q = mat(NV, NV)
    addColumn(Q, [c * dt, s * dt, 0, 1, 0, 0], input.sigmaSpeed ** 2)
    addColumn(Q, [-vIn * s * 0.5 * dt * dt, vIn * c * 0.5 * dt * dt, dt, 0, 0, 0], input.sigmaYaw ** 2)
    if (!usingWheel && input.sigmaAccel > 0) {
      addColumn(Q, [c * dt * dt, s * dt * dt, 0, dt, 0, 0], input.sigmaAccel ** 2)
    }
    addColumn(Q, [0, 0, 0, 0, 1, 0], input.sigmaBiasWalk ** 2 * dt)
    addColumn(Q, [0, 0, 0, 0, 0, 1], input.sigmaClockWalk ** 2 * dt)

    const Pvv = mat(NV, NV)
    for (let i = 0; i < NV; i++) for (let j = 0; j < NV; j++) Pvv[i]![j] = this.P[i]![j]!
    const PvvNew = addMat(matMul(matMul(F, Pvv), transpose(F)), Q)
    const nl = n - NV
    const Pvl = mat(NV, nl)
    for (let i = 0; i < NV; i++) for (let j = 0; j < nl; j++) Pvl[i]![j] = this.P[i]![NV + j]!
    const PvlNew = matMul(F, Pvl)

    for (let i = 0; i < NV; i++) {
      for (let j = 0; j < NV; j++) this.P[i]![j] = PvvNew[i]![j]!
      for (let j = 0; j < nl; j++) {
        this.P[i]![NV + j] = PvlNew[i]![j]!
        this.P[NV + j]![i] = PvlNew[i]![j]!
      }
    }
    this.x[X] = this.x[X]! + vIn * c * dt
    this.x[Y] = this.x[Y]! + vIn * s * dt
    this.x[TH] = wrapPi(this.x[TH]! + omega * dt)
    this.x[V] = vIn
    this.P = symmetrize(this.P)
  }

  /** Vehicle-only measurement. Landmark columns of H are zero. */
  updateVehicle(z: number, h: number, h6: Vec, rVar: number, opts?: { angle?: boolean; gate?: number }): SlamUpdate {
    const H = Array.from({ length: this.x.length }, () => 0)
    for (let i = 0; i < NV; i++) H[i] = h6[i] ?? 0
    return this.update(z, h, H, rVar, opts)
  }

  updateRangeTo(id: string, z: number, rVar: number, gate = 9): SlamUpdate {
    const mark = this.landmark(id)
    if (!mark) return { accepted: false, innovation: 0, nis: Infinity }
    const lx = this.x[mark.index]!
    const ly = this.x[mark.index + 1]!
    const dx = this.x[X]! - lx
    const dy = this.x[Y]! - ly
    const range = Math.hypot(dx, dy)
    const rr = Math.max(range, 1e-3)
    const H = Array.from({ length: this.x.length }, () => 0)
    H[X] = dx / rr
    H[Y] = dy / rr
    H[CB] = 1
    H[mark.index] = -dx / rr
    H[mark.index + 1] = -dy / rr
    return this.touch(mark, this.update(z, range + this.x[CB]!, H, rVar, { gate }))
  }

  /** Body-frame bearing of a landmark, the measurement an onboard array makes. */
  updateBearingTo(id: string, z: number, rVar: number, gate = 9): SlamUpdate {
    const mark = this.landmark(id)
    if (!mark) return { accepted: false, innovation: 0, nis: Infinity }
    const lx = this.x[mark.index]!
    const ly = this.x[mark.index + 1]!
    const dx = lx - this.x[X]!
    const dy = ly - this.x[Y]!
    const r2 = Math.max(dx * dx + dy * dy, 1e-6)
    const bearing = wrapPi(Math.atan2(dy, dx) - this.x[TH]!)
    const H = Array.from({ length: this.x.length }, () => 0)
    H[X] = dy / r2
    H[Y] = -dx / r2
    H[TH] = -1
    H[mark.index] = -dy / r2
    H[mark.index + 1] = dx / r2
    return this.touch(mark, this.update(z, bearing, H, rVar, { angle: true, gate }))
  }

  /** Bearing of the cart from a station array whose heading is known. */
  updateStationBearing(id: string, z: number, heading: number, rVar: number, gate = 9): SlamUpdate {
    const mark = this.landmark(id)
    if (!mark) return { accepted: false, innovation: 0, nis: Infinity }
    const dx = this.x[X]! - this.x[mark.index]!
    const dy = this.x[Y]! - this.x[mark.index + 1]!
    const r2 = Math.max(dx * dx + dy * dy, 1e-6)
    const bearing = wrapPi(Math.atan2(dy, dx) - heading)
    const H = Array.from({ length: this.x.length }, () => 0)
    H[X] = -dy / r2
    H[Y] = dx / r2
    H[mark.index] = dy / r2
    H[mark.index + 1] = -dx / r2
    return this.touch(mark, this.update(z, bearing, H, rVar, { angle: true, gate }))
  }

  /**
   * Range along a specular echo. The wall is known, so the image of the
   * station is a function of the station state, not a new free landmark.
   */
  updateImageRange(id: string, wallA: { x: number; y: number }, wallB: { x: number; y: number }, z: number, rVar: number): SlamUpdate {
    const mark = this.landmark(id)
    if (!mark) return { accepted: false, innovation: 0, nis: Infinity }
    const lx = this.x[mark.index]!
    const ly = this.x[mark.index + 1]!
    const image = reflectPoint(lx, ly, wallA, wallB)
    const dx = this.x[X]! - image.x
    const dy = this.x[Y]! - image.y
    const range = Math.hypot(dx, dy)
    const rr = Math.max(range, 1e-3)
    const dIdx = dx / rr
    const dIdy = dy / rr
    const J = reflectionJacobian(wallA, wallB)
    const H = Array.from({ length: this.x.length }, () => 0)
    H[X] = dIdx
    H[Y] = dIdy
    H[CB] = 1
    // ∂r/∂image = -∂r/∂cart, and the station maps through the Householder reflection.
    H[mark.index] = -(dIdx * J[0]![0]! + dIdy * J[1]![0]!)
    H[mark.index + 1] = -(dIdx * J[0]![1]! + dIdy * J[1]![1]!)
    return this.touch(mark, this.update(z, range + this.x[CB]!, H, rVar, { gate: 6.63 }))
  }

  /**
   * Hear a stationary source. The first bearing is stored. The second,
   * from a pose at least 3 m away, triangulates the source. Later bearings
   * associate by Mahalanobis distance and update.
   */
  hearSource(args: {
    id: string
    name: string
    bearing: number
    range: number | null
    bearingVar: number
    rangeVar: number
    truthX: number
    truthY: number
  }): 'pending' | 'init' | 'update' | 'reject' {
    const associated = this.associateSource(args.bearing, args.bearingVar)
    if (associated) {
      const bearing = this.updateBearingTo(associated, args.bearing, args.bearingVar)
      if (args.range !== null) this.updateRangeTo(associated, args.range, args.rangeVar)
      return bearing.accepted ? 'update' : 'reject'
    }
    const held = this.pending.get(args.id)
    const baseline = held ? Math.hypot(this.x[X]! - held.x, this.x[Y]! - held.y) : 0
    if (held && baseline > 5) {
      const b2 = wrapPi(this.x[TH]! + args.bearing)
      const hit = placeSource(held, { x: this.x[X]!, y: this.x[Y]!, bearing: b2, range: args.range })
      if (!hit) {
        this.pending.set(args.id, { x: this.x[X]!, y: this.x[Y]!, theta: this.x[TH]!, bearing: args.bearing, range: args.range })
        return 'pending'
      }
      this.pending.delete(args.id)
      this.addLandmark({
        id: args.id,
        name: args.name,
        kind: 'source',
        x: hit.x,
        y: hit.y,
        std: hit.std,
        truthX: args.truthX,
        truthY: args.truthY,
      })
      this.updateBearingTo(args.id, args.bearing, args.bearingVar)
      if (args.range !== null) this.updateRangeTo(args.id, args.range, Math.max(args.rangeVar, 1), 25)
      return 'init'
    }
    if (!held) {
      this.pending.set(args.id, { x: this.x[X]!, y: this.x[Y]!, theta: this.x[TH]!, bearing: args.bearing, range: args.range })
    }
    return 'pending'
  }

  private associateSource(bearing: number, bearingVar: number): string | null {
    let best: { id: string; nis: number } | null = null
    for (const mark of this.landmarks) {
      if (mark.kind !== 'source') continue
      const dx = this.x[mark.index]! - this.x[X]!
      const dy = this.x[mark.index + 1]! - this.x[Y]!
      const pred = wrapPi(Math.atan2(dy, dx) - this.x[TH]!)
      const innov = wrapPi(bearing - pred)
      const nis = (innov * innov) / Math.max(bearingVar, 1e-4)
      if (!best || nis < best.nis) best = { id: mark.id, nis }
    }
    if (best && best.nis < 6.63) return best.id
    return null
  }

  private update(z: number, h: number, H: Vec, rVar: number, opts?: { angle?: boolean; gate?: number }): SlamUpdate {
    const n = this.x.length
    const innovation = opts?.angle ? wrapPi(z - h) : z - h
    const PHt = matVec(this.P, H)
    let S = rVar
    for (let i = 0; i < n; i++) S += H[i]! * PHt[i]!
    if (!(S > 1e-12) || !Number.isFinite(S)) return { accepted: false, innovation, nis: Infinity }
    const nis = (innovation * innovation) / S
    if (nis > (opts?.gate ?? 9)) return { accepted: false, innovation, nis }
    const K = PHt.map((v) => v / S)
    for (let i = 0; i < n; i++) this.x[i] = this.x[i]! + K[i]! * innovation
    this.x[TH] = wrapPi(this.x[TH]!)
    const IKH = eye(n)
    for (let i = 0; i < n; i++) for (let j = 0; j < n; j++) IKH[i]![j]! -= K[i]! * H[j]!
    const joseph = matMul(matMul(IKH, this.P), transpose(IKH))
    for (let i = 0; i < n; i++) for (let j = 0; j < n; j++) joseph[i]![j]! += K[i]! * rVar * K[j]!
    this.P = symmetrize(joseph)
    return { accepted: true, innovation, nis }
  }

  private touch(mark: LandmarkInfo, info: SlamUpdate): SlamUpdate {
    if (info.accepted) mark.updates++
    return info
  }
}

/**
 * Second view of a source. A range places it along that bearing and the first
 * ray has to pass nearby. Otherwise two bearings are triangulated, and a
 * skinny intersection is refused so the filter can wait for a longer baseline.
 */
function placeSource(
  first: { x: number; y: number; theta: number; bearing: number; range: number | null },
  second: { x: number; y: number; bearing: number; range: number | null },
): { x: number; y: number; std: number } | null {
  const b1 = wrapPi(first.theta + first.bearing)
  if (second.range !== null && second.range > 1 && second.range < 70) {
    const hit = {
      x: second.x + second.range * Math.cos(second.bearing),
      y: second.y + second.range * Math.sin(second.bearing),
    }
    const cross = Math.abs((hit.x - first.x) * Math.sin(b1) - (hit.y - first.y) * Math.cos(b1))
    if (cross < 5) return { ...hit, std: 3 }
  }
  const hit = triangulate(first.x, first.y, b1, second.x, second.y, second.bearing)
  if (!hit) return null
  const spread = Math.abs(Math.sin(wrapPi(second.bearing - b1)))
  if (spread < 0.22) return null
  return { ...hit, std: 6 }
}

/** Two bearing rays. Bearings are world azimuths. */
export function triangulate(
  x1: number,
  y1: number,
  b1: number,
  x2: number,
  y2: number,
  b2: number,
): { x: number; y: number } | null {
  const d1x = Math.cos(b1)
  const d1y = Math.sin(b1)
  const d2x = Math.cos(b2)
  const d2y = Math.sin(b2)
  const den = d1x * d2y - d1y * d2x
  if (Math.abs(den) < 1e-3) return null
  const t = ((x2 - x1) * d2y - (y2 - y1) * d2x) / den
  if (t < 0.5 || t > 80) return null
  const s = ((x2 - x1) * d1y - (y2 - y1) * d1x) / den
  if (s < 0.5) return null
  return { x: x1 + t * d1x, y: y1 + t * d1y }
}

function reflectPoint(px: number, py: number, a: { x: number; y: number }, b: { x: number; y: number }): { x: number; y: number } {
  const dx = b.x - a.x
  const dy = b.y - a.y
  const len2 = dx * dx + dy * dy
  const t = ((px - a.x) * dx + (py - a.y) * dy) / len2
  const qx = a.x + t * dx
  const qy = a.y + t * dy
  return { x: 2 * qx - px, y: 2 * qy - py }
}

function reflectionJacobian(a: { x: number; y: number }, b: { x: number; y: number }): Mat {
  const dx = b.x - a.x
  const dy = b.y - a.y
  const len = Math.hypot(dx, dy) || 1
  const ux = dx / len
  const uy = dy / len
  return [
    [2 * ux * ux - 1, 2 * ux * uy],
    [2 * uy * ux, 2 * uy * uy - 1],
  ]
}

function addColumn(Q: Mat, g: Vec, variance: number): void {
  if (!(variance > 0)) return
  for (let i = 0; i < g.length; i++) for (let j = 0; j < g.length; j++) Q[i]![j]! += g[i]! * variance * g[j]!
}
