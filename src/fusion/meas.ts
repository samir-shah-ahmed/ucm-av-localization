import { wrapPi } from '../math/angles.ts'

/** State layout shared by the filter and every measurement model. */
export const X = 0
export const Y = 1
export const TH = 2
export const V = 3
export const BG = 4
export const CB = 5
export const NX = 6

export interface Meas {
  /** Predicted measurement. */
  h: number
  /** Jacobian of h with respect to the 6-vector state. */
  H: number[]
}

function safe(r: number): number {
  return Math.max(r, 1e-6)
}

/**
 * One-way range to a station, plus a shared clock bias in meters (c · Δt).
 * Stations are assumed mutually synchronized; `cb` is the vehicle clock.
 */
export function rangeMeas(px: number, py: number, sx: number, sy: number, cb: number): Meas {
  const dx = px - sx
  const dy = py - sy
  const r = Math.hypot(dx, dy)
  const rr = safe(r)
  return { h: r + cb, H: [dx / rr, dy / rr, 0, 0, 0, 1] }
}

/** Range difference station A minus station B. The shared clock cancels. */
export function tdoaMeas(
  px: number,
  py: number,
  ax: number,
  ay: number,
  bx: number,
  by: number,
): Meas {
  const a = rangeMeas(px, py, ax, ay, 0)
  const b = rangeMeas(px, py, bx, by, 0)
  const H = a.H.map((v, i) => (i === CB ? 0 : v - b.H[i]!))
  return { h: a.h - b.h, H }
}

/**
 * Bearing of a station in the vehicle body frame.
 * 0 is straight ahead, positive is to the left (CCW).
 */
export function bodyBearing(px: number, py: number, theta: number, sx: number, sy: number): Meas {
  const dx = sx - px
  const dy = sy - py
  const r2 = safe(dx * dx + dy * dy)
  const bearing = Math.atan2(dy, dx)
  return {
    h: wrapPi(bearing - theta),
    H: [dy / r2, -dx / r2, -1, 0, 0, 0],
  }
}

/**
 * Bearing of the vehicle as seen from a station whose array faces `stationHeading`
 * (radians, CCW from east).
 */
export function worldBearing(
  px: number,
  py: number,
  sx: number,
  sy: number,
  stationHeading: number,
): Meas {
  const dx = px - sx
  const dy = py - sy
  const r2 = safe(dx * dx + dy * dy)
  const bearing = Math.atan2(dy, dx)
  return {
    h: wrapPi(bearing - stationHeading),
    H: [-dy / r2, dx / r2, 0, 0, 0, 0],
  }
}

/**
 * Radar Doppler: rate of change of range to a fixed landmark, m/s.
 * Positive when the vehicle is moving away.
 */
export function dopplerMeas(
  px: number,
  py: number,
  theta: number,
  v: number,
  lx: number,
  ly: number,
): Meas {
  const dx = px - lx
  const dy = py - ly
  const r = safe(Math.hypot(dx, dy))
  const vx = v * Math.cos(theta)
  const vy = v * Math.sin(theta)
  const num = vx * dx + vy * dy
  const r3 = r * r * r
  const dpx = (vx * r * r - num * dx) / r3
  const dpy = (vy * r * r - num * dy) / r3
  const dth = (-vy * dx + vx * dy) / r
  const dv = (Math.cos(theta) * dx + Math.sin(theta) * dy) / r
  return { h: num / r, H: [dpx, dpy, dth, dv, 0, 0] }
}

/** Absolute heading observation, radians. */
export function headingMeas(theta: number): Meas {
  return { h: theta, H: [0, 0, 1, 0, 0, 0] }
}

/** Forward speed observation, m/s. */
export function speedMeas(v: number): Meas {
  return { h: v, H: [0, 0, 0, 1, 0, 0] }
}
