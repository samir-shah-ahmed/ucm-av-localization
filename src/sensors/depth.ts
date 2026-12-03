import type { Vec2 } from '../world/geom.ts'

/** D435 / D455 class defaults. Horizontal FOV is about 87°, vertical about 58°. */
export const D435 = {
  hfov: (87 * Math.PI) / 180,
  vfov: (58 * Math.PI) / 180,
  minRange: 0.3,
  maxRange: 10,
  /**
   * Stereo depth noise grows with range squared.
   * sigma(z) = k z² gives about 1.4 cm at 3 m and 6 cm at 6 m.
   */
  noiseK: 0.0015,
  sensorZ: 1.05,
}

export interface Facade {
  pts: Vec2[]
  heightM: number
  bbox: { minX: number; minY: number; maxX: number; maxY: number }
}

export interface DepthPoint {
  u: number
  v: number
  /** Measured range along the ray, meters. */
  range: number
  x: number
  y: number
  z: number
  /** Body frame: x forward, y left. */
  bx: number
  by: number
  nx: number
  ny: number
  qx: number
  qy: number
}

export interface DepthImage {
  cols: number
  rows: number
  /** Row-major ranges. 0 is no return. */
  ranges: number[]
  points: DepthPoint[]
}

export interface PlaneObs {
  bx: number
  by: number
  nx: number
  ny: number
  qx: number
  qy: number
  variance: number
}

/** sigma = k * z², the usual stereo-depth trend. */
export function depthSigma(z: number, k = D435.noiseK): number {
  const range = Math.max(z, 0)
  return k * range * range
}

/**
 * One ray against extruded footprints. `az` is world heading, `el` is elevation
 * (positive up). The horizontal parameter of the ray is the ground range.
 */
export function castFacade(
  origin: Vec2,
  az: number,
  el: number,
  facades: readonly Facade[],
  sensorZ: number,
  maxRange: number,
): { horiz: number; z: number; nx: number; ny: number; qx: number; qy: number; height: number } | null {
  const cosEl = Math.cos(el)
  if (cosEl < 0.25) return null
  const dx = Math.cos(az)
  const dy = Math.sin(az)
  const maxHoriz = maxRange * cosEl
  let best: { t: number; nx: number; ny: number; qx: number; qy: number; height: number } | null = null
  for (const facade of facades) {
    if (!near(origin, facade, maxHoriz)) continue
    const pts = facade.pts
    for (let i = 0; i < pts.length; i++) {
      const a = pts[i]!
      const b = pts[(i + 1) % pts.length]!
      const t = raySegment(origin.x, origin.y, dx, dy, a.x, a.y, b.x, b.y)
      if (t === null || t < 0.05 || t > maxHoriz) continue
      if (best && t >= best.t) continue
      const qx = origin.x + dx * t
      const qy = origin.y + dy * t
      const ex = b.x - a.x
      const ey = b.y - a.y
      const len = Math.hypot(ex, ey) || 1
      let nx = -ey / len
      let ny = ex / len
      if (nx * (origin.x - qx) + ny * (origin.y - qy) < 0) {
        nx = -nx
        ny = -ny
      }
      best = { t, nx, ny, qx, qy, height: facade.heightM > 1 ? facade.heightM : 10 }
    }
  }
  if (!best) return null
  const z = sensorZ + best.t * Math.tan(el)
  if (z < 0.05 || z > best.height - 0.02) return null
  return { horiz: best.t, z, nx: best.nx, ny: best.ny, qx: best.qx, qy: best.qy, height: best.height }
}

export function scanDepth(args: {
  origin: Vec2
  theta: number
  facades: readonly Facade[]
  cols?: number
  rows?: number
  hfov?: number
  vfov?: number
  minRange?: number
  maxRange?: number
  sensorZ?: number
  noiseK?: number
  /** Zero-mean sample. Called with the true range when a hit exists. */
  noise?: (range: number) => number
}): DepthImage {
  const cols = args.cols ?? 28
  const rows = args.rows ?? 18
  const hfov = args.hfov ?? D435.hfov
  const vfov = args.vfov ?? D435.vfov
  const minRange = args.minRange ?? D435.minRange
  const maxRange = args.maxRange ?? D435.maxRange
  const sensorZ = args.sensorZ ?? D435.sensorZ
  const ranges = Array.from({ length: cols * rows }, () => 0)
  const points: DepthPoint[] = []
  for (let v = 0; v < rows; v++) {
    const el = (0.5 - v / Math.max(1, rows - 1)) * vfov
    for (let u = 0; u < cols; u++) {
      const azBody = (u / Math.max(1, cols - 1) - 0.5) * hfov
      const hit = castFacade(args.origin, args.theta + azBody, el, args.facades, sensorZ, maxRange)
      if (!hit) continue
      const geometric = hit.horiz / Math.cos(el)
      if (geometric < minRange || geometric > maxRange) continue
      const noisy = geometric + (args.noise ? args.noise(geometric) : 0)
      const range = Math.min(maxRange, Math.max(minRange, noisy))
      const horiz = range * Math.cos(el)
      const bx = horiz * Math.cos(azBody)
      const by = horiz * Math.sin(azBody)
      const c = Math.cos(args.theta)
      const s = Math.sin(args.theta)
      ranges[v * cols + u] = range
      points.push({
        u,
        v,
        range,
        bx,
        by,
        x: args.origin.x + bx * c - by * s,
        y: args.origin.y + bx * s + by * c,
        z: sensorZ + range * Math.sin(el),
        nx: hit.nx,
        ny: hit.ny,
        qx: hit.qx,
        qy: hit.qy,
      })
    }
  }
  return { cols, rows, ranges, points }
}

/**
 * A facade between the cart and the target, inside the depth camera's horizontal FOV,
 * means the acoustic path is NLOS.
 */
export function facadeBlocks(
  origin: Vec2,
  theta: number,
  target: Vec2,
  facades: readonly Facade[],
  hfov = D435.hfov,
): boolean {
  const dx = target.x - origin.x
  const dy = target.y - origin.y
  const range = Math.hypot(dx, dy)
  if (range < 0.8) return false
  const bearing = Math.atan2(dy, dx) - theta
  const wrapped = Math.atan2(Math.sin(bearing), Math.cos(bearing))
  if (Math.abs(wrapped) > hfov / 2) return false
  const hit = castFacade(origin, theta + wrapped, 0, facades, D435.sensorZ, range)
  return hit !== null && hit.horiz < range - 1.2 && hit.horiz > D435.minRange
}

/** Signed distance of a body-frame depth point from a known wall, and its pose Jacobian. */
export function planeObservation(pose: { x: number; y: number; theta: number }, obs: PlaneObs): { h: number; H: number[] } {
  const c = Math.cos(pose.theta)
  const s = Math.sin(pose.theta)
  const wx = pose.x + obs.bx * c - obs.by * s
  const wy = pose.y + obs.bx * s + obs.by * c
  const dwx = -obs.bx * s - obs.by * c
  const dwy = obs.bx * c - obs.by * s
  return {
    h: obs.nx * (wx - obs.qx) + obs.ny * (wy - obs.qy),
    H: [obs.nx, obs.ny, obs.nx * dwx + obs.ny * dwy, 0, 0, 0],
  }
}

export function observationFromPoint(point: DepthPoint, noiseK = D435.noiseK): PlaneObs {
  const sigma = Math.max(0.01, depthSigma(point.range, noiseK))
  return {
    bx: point.bx,
    by: point.by,
    nx: point.nx,
    ny: point.ny,
    qx: point.qx,
    qy: point.qy,
    variance: sigma * sigma,
  }
}

/** Four far corners of the depth frustum in the body frame (x forward, y left, z up). */
export function frustumCorners(range = D435.maxRange, hfov = D435.hfov, vfov = D435.vfov): { bx: number; by: number; bz: number }[] {
  const corners: { bx: number; by: number; bz: number }[] = []
  for (const az of [-hfov / 2, hfov / 2]) {
    for (const el of [-vfov / 2, vfov / 2]) {
      corners.push({
        bx: range * Math.cos(el) * Math.cos(az),
        by: range * Math.cos(el) * Math.sin(az),
        bz: range * Math.sin(el),
      })
    }
  }
  return corners
}

function near(origin: Vec2, facade: Facade, maxRange: number): boolean {
  const box = facade.bbox
  const dx = Math.max(box.minX - origin.x, 0, origin.x - box.maxX)
  const dy = Math.max(box.minY - origin.y, 0, origin.y - box.maxY)
  return Math.hypot(dx, dy) <= maxRange + 0.5
}

function raySegment(ox: number, oy: number, dx: number, dy: number, ax: number, ay: number, bx: number, by: number): number | null {
  const sx = bx - ax
  const sy = by - ay
  const den = dx * sy - dy * sx
  if (Math.abs(den) < 1e-12) return null
  const t = ((ax - ox) * sy - (ay - oy) * sx) / den
  const u = ((ax - ox) * dy - (ay - oy) * dx) / den
  if (t > 1e-4 && u >= 0 && u <= 1) return t
  return null
}
