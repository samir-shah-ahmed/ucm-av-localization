import { wrapPi } from '../math/angles.ts'
import {
  addMat,
  cloneMat,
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
import { BG, CB, NX, TH, V, X, Y } from './meas.ts'

export interface PredictInput {
  dt: number
  /** Measured yaw rate, rad/s, including gyro bias. */
  yawRate: number
  /**
   * Wheel speed used as a control, m/s.
   * When omitted, speed is integrated from `accel`.
   */
  wheelSpeed?: number
  /** Forward acceleration, m/s². Used only when wheelSpeed is omitted. */
  accel?: number
  /** Std of the speed input, m/s. */
  sigmaSpeed: number
  /** Std of the yaw-rate input, rad/s. */
  sigmaYaw: number
  /** Std of forward acceleration, m/s². Ignored when wheel speed is the control. */
  sigmaAccel: number
  /** Gyro-bias random-walk density, rad/s/√s. */
  sigmaBiasWalk: number
  /** Clock-bias random-walk density, m/√s. */
  sigmaClockWalk: number
}

export interface UpdateInfo {
  accepted: boolean
  innovation: number
  nis: number
  variance: number
}

/**
 * Planar extended Kalman filter for the campus cart.
 *
 * State: [px, py, θ, v, gyroBias, clockBiasMeters].
 * Prediction is a unicycle. Wheel speed, when present, is a control input.
 * Otherwise speed integrates accelerometer specific force.
 * Exteroceptive updates are scalar and gated by Mahalanobis distance.
 */
export class Ekf {
  x: Vec
  P: Mat

  constructor(x0: Vec, pDiag: Vec) {
    if (x0.length !== NX || pDiag.length !== NX) throw new Error('state must be length 6')
    this.x = cloneVec(x0)
    this.P = mat(NX, NX)
    for (let i = 0; i < NX; i++) this.P[i]![i] = pDiag[i]!
  }

  predict(input: PredictInput): void {
    const dt = input.dt
    if (!(dt > 0)) return
    const usingWheel = input.wheelSpeed !== undefined
    const accel = input.accel ?? 0
    const vIn = usingWheel ? input.wheelSpeed! : this.x[V]! + accel * dt
    const omega = input.yawRate - this.x[BG]!
    const half = this.x[TH]! + 0.5 * omega * dt
    const c = Math.cos(half)
    const s = Math.sin(half)
    const dvInDv = usingWheel ? 0 : 1

    const F = eye(NX)
    F[X]![TH] = -vIn * s * dt
    F[X]![V] = dvInDv * c * dt
    F[X]![BG] = vIn * s * 0.5 * dt * dt
    F[Y]![TH] = vIn * c * dt
    F[Y]![V] = dvInDv * s * dt
    F[Y]![BG] = -vIn * c * 0.5 * dt * dt
    F[TH]![BG] = -dt
    F[V]![V] = dvInDv

    const Q = mat(NX, NX)
    addColumn(Q, [c * dt, s * dt, 0, 1, 0, 0], input.sigmaSpeed ** 2)
    addColumn(
      Q,
      [-vIn * s * 0.5 * dt * dt, vIn * c * 0.5 * dt * dt, dt, 0, 0, 0],
      input.sigmaYaw ** 2,
    )
    if (!usingWheel && input.sigmaAccel > 0) {
      addColumn(Q, [c * dt * dt, s * dt * dt, 0, dt, 0, 0], input.sigmaAccel ** 2)
    }
    addColumn(Q, [0, 0, 0, 0, 1, 0], input.sigmaBiasWalk ** 2 * dt)
    addColumn(Q, [0, 0, 0, 0, 0, 1], input.sigmaClockWalk ** 2 * dt)

    this.x[X] = this.x[X]! + vIn * c * dt
    this.x[Y] = this.x[Y]! + vIn * s * dt
    this.x[TH] = wrapPi(this.x[TH]! + omega * dt)
    this.x[V] = vIn
    this.P = symmetrize(addMat(matMul(matMul(F, this.P), transpose(F)), Q))
  }

  /**
   * Scalar Joseph-form update. Angle innovations are wrapped into (-π, π].
   * Returns rejected when the normalized innovation squared exceeds `gate`.
   */
  update(z: number, h: number, H: Vec, rVar: number, opts?: { angle?: boolean; gate?: number }): UpdateInfo {
    const innovation = opts?.angle ? wrapPi(z - h) : z - h
    const PHt = matVec(this.P, H)
    let S = rVar
    for (let i = 0; i < NX; i++) S += H[i]! * PHt[i]!
    if (!(S > 1e-12) || !Number.isFinite(S)) {
      return { accepted: false, innovation, nis: Infinity, variance: S }
    }
    const nis = (innovation * innovation) / S
    const gate = opts?.gate ?? 9
    if (nis > gate) return { accepted: false, innovation, nis, variance: S }

    const K = PHt.map((v) => v / S)
    for (let i = 0; i < NX; i++) this.x[i] = this.x[i]! + K[i]! * innovation
    this.x[TH] = wrapPi(this.x[TH]!)

    const IKH = eye(NX)
    for (let i = 0; i < NX; i++) {
      for (let j = 0; j < NX; j++) IKH[i]![j]! -= K[i]! * H[j]!
    }
    const joseph = matMul(matMul(IKH, this.P), transpose(IKH))
    for (let i = 0; i < NX; i++) {
      for (let j = 0; j < NX; j++) joseph[i]![j]! += K[i]! * rVar * K[j]!
    }
    this.P = symmetrize(joseph)
    return { accepted: true, innovation, nis, variance: S }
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

  copy(): Ekf {
    const ekf = new Ekf(this.x, [1, 1, 1, 1, 1, 1])
    ekf.x = cloneVec(this.x)
    ekf.P = cloneMat(this.P)
    return ekf
  }
}

function addColumn(Q: Mat, g: Vec, variance: number): void {
  if (!(variance > 0)) return
  for (let i = 0; i < g.length; i++) {
    for (let j = 0; j < g.length; j++) Q[i]![j]! += g[i]! * variance * g[j]!
  }
}
