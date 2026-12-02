import { describe, expect, it } from 'vitest'
import { wrapPi } from '../src/math/angles.ts'
import { Ekf } from '../src/fusion/ekf.ts'
import {
  bodyBearing,
  dopplerMeas,
  rangeMeas,
  tdoaMeas,
  worldBearing,
  X,
  Y,
  TH,
  V,
} from '../src/fusion/meas.ts'
import { positionSigma } from '../src/sim/gdop.ts'

function close(a: number, b: number, tol = 1e-4) {
  expect(Math.abs(a - b)).toBeLessThan(tol)
}

function numericJacobian(fn: (x: number[]) => number, x: number[], eps = 1e-5): number[] {
  return x.map((value, index) => {
    const plus = x.slice()
    const minus = x.slice()
    plus[index] = value + eps
    minus[index] = value - eps
    return (fn(plus) - fn(minus)) / (2 * eps)
  })
}

describe('measurement models', () => {
  const state = [12, -4, 0.4, 2.5, 0.01, 0.3]
  const station = { x: 30, y: 8 }

  it('matches a finite-difference Jacobian for range, bearings, TDOA, and Doppler', () => {
    const cases: { h: (x: number[]) => number; H: number[] }[] = [
      {
        h: (x) => rangeMeas(x[X]!, x[Y]!, station.x, station.y, x[5]!).h,
        H: rangeMeas(state[X]!, state[Y]!, station.x, station.y, state[5]!).H,
      },
      {
        h: (x) => tdoaMeas(x[X]!, x[Y]!, station.x, station.y, -8, 15).h,
        H: tdoaMeas(state[X]!, state[Y]!, station.x, station.y, -8, 15).H,
      },
      {
        h: (x) => bodyBearing(x[X]!, x[Y]!, x[TH]!, station.x, station.y).h,
        H: bodyBearing(state[X]!, state[Y]!, state[TH]!, station.x, station.y).H,
      },
      {
        h: (x) => worldBearing(x[X]!, x[Y]!, station.x, station.y, 0.2).h,
        H: worldBearing(state[X]!, state[Y]!, station.x, station.y, 0.2).H,
      },
      {
        h: (x) => dopplerMeas(x[X]!, x[Y]!, x[TH]!, x[V]!, station.x, station.y).h,
        H: dopplerMeas(state[X]!, state[Y]!, state[TH]!, state[V]!, station.x, station.y).H,
      },
    ]
    for (const item of cases) {
      const numeric = numericJacobian(item.h, state)
      item.H.forEach((value, index) => close(value, numeric[index]!, 2e-4))
    }
  })

  it('TDOA equals the difference of ranges and ignores the clock', () => {
    const a = rangeMeas(3, 4, 0, 0, 2)
    const b = rangeMeas(3, 4, 10, 0, 2)
    const td = tdoaMeas(3, 4, 0, 0, 10, 0)
    close(td.h, a.h - 2 - (b.h - 2))
    expect(td.H[5]).toBe(0)
  })
})

describe('extended Kalman filter', () => {
  it('integrates a unicycle one step', () => {
    const ekf = new Ekf([10, 5, 0.3, 2, 0.01, 0], [1, 1, 1, 1, 1, 1])
    ekf.predict({
      dt: 0.1,
      yawRate: 0.2,
      wheelSpeed: 2,
      sigmaSpeed: 0,
      sigmaYaw: 0,
      sigmaAccel: 0,
      sigmaBiasWalk: 0,
      sigmaClockWalk: 0,
    })
    const omega = 0.2 - 0.01
    const half = 0.3 + 0.5 * omega * 0.1
    close(ekf.x[X]!, 10 + 2 * Math.cos(half) * 0.1)
    close(ekf.x[Y]!, 5 + 2 * Math.sin(half) * 0.1)
    close(ekf.x[TH]!, wrapPi(0.3 + omega * 0.1))
    close(ekf.x[V]!, 2)
  })

  it('pulls a cold start onto three ranges', () => {
    const truth = { x: 20, y: -10 }
    const stations = [
      { x: 0, y: 0 },
      { x: 40, y: -5 },
      { x: 15, y: 25 },
    ]
    const ekf = new Ekf([22, -8, 0, 0, 0, 0], [25, 25, 0.2, 1, 0.01, 1])
    for (let k = 0; k < 40; k++) {
      ekf.predict({
        dt: 0.1,
        yawRate: 0,
        wheelSpeed: 0,
        sigmaSpeed: 0.01,
        sigmaYaw: 0.01,
        sigmaAccel: 0,
        sigmaBiasWalk: 0,
        sigmaClockWalk: 0,
      })
      for (const s of stations) {
        const z = Math.hypot(truth.x - s.x, truth.y - s.y)
        const pred = rangeMeas(ekf.x[X]!, ekf.x[Y]!, s.x, s.y, 0)
        pred.H[5] = 0
        ekf.update(z, pred.h, pred.H, 0.05)
      }
    }
    expect(Math.hypot(ekf.x[X]! - truth.x, ekf.x[Y]! - truth.y)).toBeLessThan(0.4)
  })

  it('rejects a multipath outlier', () => {
    const ekf = new Ekf([0, 0, 0, 0, 0, 0], [0.01, 0.01, 0.01, 0.01, 0.01, 0.01])
    const before = ekf.x[X]!
    const pred = rangeMeas(0, 0, 10, 0, 0)
    const info = ekf.update(80, pred.h, pred.H, 0.04, { gate: 9 })
    expect(info.accepted).toBe(false)
    close(ekf.x[X]!, before)
  })

  it('estimates a shared range bias', () => {
    const ekf = new Ekf([0, 0, 0, 0, 0, 0], [4, 4, 0.1, 0.1, 0.01, 25])
    const stations = [
      { x: 20, y: 0 },
      { x: 0, y: 20 },
      { x: -15, y: -10 },
    ]
    const bias = 3
    for (let k = 0; k < 30; k++) {
      for (const s of stations) {
        const z = Math.hypot(s.x, s.y) + bias
        const pred = rangeMeas(ekf.x[X]!, ekf.x[Y]!, s.x, s.y, ekf.x[5]!)
        ekf.update(z, pred.h, pred.H, 0.05)
      }
    }
    expect(Math.hypot(ekf.x[X]!, ekf.x[Y]!)).toBeLessThan(0.5)
    expect(Math.abs(ekf.x[5]! - bias)).toBeLessThan(0.4)
  })
})

describe('geometric dilution', () => {
  const noise = {
    temperatureC: 20,
    sigmaTime: 0.0003,
    sigmaSync: 0,
    ultrasonic: false,
    maxRange: 200,
  }
  const los = () => true

  it('cannot fix a point from a single range', () => {
    const one = positionSigma({
      x: 0,
      y: 0,
      theta: 0,
      stations: [{ x: 30, y: 0, enabled: true, heading: Math.PI }],
      los,
      mode: 'toa',
      noise,
      stationAoa: false,
      vehicleAoa: false,
      aoaBase: 0.05,
    })
    expect(one.sigma).toBe(Number.POSITIVE_INFINITY)
  })

  it('prefers a spread of stations over a line', () => {
    const spread = positionSigma({
      x: 0,
      y: 0,
      theta: 0,
      stations: [
        { x: 40, y: 0, enabled: true, heading: Math.PI },
        { x: -20, y: 35, enabled: true, heading: -1 },
        { x: -20, y: -35, enabled: true, heading: 1 },
      ],
      los,
      mode: 'toa',
      noise,
      stationAoa: false,
      vehicleAoa: false,
      aoaBase: 0.05,
    })
    const line = positionSigma({
      x: 0,
      y: 0,
      theta: 0,
      stations: [
        { x: 40, y: 0.1, enabled: true, heading: Math.PI },
        { x: 70, y: 0, enabled: true, heading: Math.PI },
        { x: 100, y: -0.1, enabled: true, heading: Math.PI },
      ],
      los,
      mode: 'toa',
      noise,
      stationAoa: false,
      vehicleAoa: false,
      aoaBase: 0.05,
    })
    expect(spread.sigma).toBeLessThan(line.sigma)
    expect(spread.sigma).toBeLessThan(2)
  })
})
