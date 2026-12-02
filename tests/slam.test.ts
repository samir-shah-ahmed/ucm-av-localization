import { describe, expect, it } from 'vitest'
import { SlamFilter, triangulate } from '../src/fusion/slam.ts'
import { mulberry32, randn } from '../src/math/rng.ts'
import { wrapPi } from '../src/math/angles.ts'
import { defaultConfig } from '../src/sim/config.ts'
import { Simulator } from '../src/sim/simulator.ts'
import { loadCampus } from '../src/world/campus.ts'

function drive(seed = 2) {
  const truthStations = [
    { id: 'a', x: 0, y: 0, surveyed: true },
    { id: 'b', x: 30, y: 0, surveyed: true },
    { id: 'c', x: 30, y: 20, surveyed: false },
    { id: 'd', x: 0, y: 20, surveyed: false },
  ]
  const rng = mulberry32(seed)
  const slam = new SlamFilter([4, 3.2, 0.02, 2, 0, 0], [2.25, 2.25, 0.01, 0.25, 0.001, 0.5])
  for (const station of truthStations) {
    const off = station.surveyed ? 0.1 : 3.2
    slam.addLandmark({
      id: station.id,
      name: station.id,
      kind: 'station',
      x: station.x + off,
      y: station.y - off * 0.4,
      std: station.surveyed ? 0.25 : 3.5,
      surveyed: station.surveyed,
      truthX: station.x,
      truthY: station.y,
    })
  }
  let x = 4
  let y = 4
  let theta = 0
  const nees: number[] = []
  const turn = Math.PI / 2 / 0.5
  for (let lap = 0; lap < 2; lap++) {
    for (const leg of [
      { v: 2, w: 0, n: 110 },
      { v: 2, w: turn, n: 5 },
      { v: 2, w: 0, n: 60 },
      { v: 2, w: turn, n: 5 },
      { v: 2, w: 0, n: 110 },
      { v: 2, w: turn, n: 5 },
      { v: 2, w: 0, n: 60 },
      { v: 2, w: turn, n: 5 },
    ]) {
      for (let k = 0; k < leg.n; k++) {
        const dt = 0.1
        x += leg.v * Math.cos(theta) * dt
        y += leg.v * Math.sin(theta) * dt
        theta = wrapPi(theta + leg.w * dt)
        slam.predict({
          dt,
          yawRate: leg.w,
          wheelSpeed: leg.v,
          sigmaSpeed: 0.03,
          sigmaYaw: 0.008,
          sigmaAccel: 0,
          sigmaBiasWalk: 0,
          sigmaClockWalk: 0.005,
        })
        slam.updateVehicle(wrapPi(theta + randn(rng) * 0.01), slam.x[2]!, [0, 0, 1, 0, 0, 0], 0.0002, { angle: true })
        for (const station of truthStations) {
          const range = Math.hypot(x - station.x, y - station.y) + randn(rng) * 0.12
          slam.updateRangeTo(station.id, range, 0.12 ** 2)
        }
        nees.push(slam.cartNees(x, y))
      }
    }
  }
  return { slam, nees, x, y }
}

describe('EKF-SLAM', () => {
  it('triangulates two bearings', () => {
    const hit = triangulate(0, 0, Math.PI / 4, 10, 0, (3 * Math.PI) / 4)
    expect(hit).toBeTruthy()
    expect(hit!.x).toBeCloseTo(5, 1)
    expect(hit!.y).toBeCloseTo(5, 1)
  })

  it('writes a cross-covariance between the cart and a landmark', () => {
    const slam = new SlamFilter([0, 0, 0, 1, 0, 0], [1, 1, 0.01, 0.1, 0.001, 1])
    slam.addLandmark({
      id: 's',
      name: 's',
      kind: 'station',
      x: 10.8,
      y: 0.6,
      std: 2,
      truthX: 10,
      truthY: 0,
    })
    const index = slam.landmark('s')!.index
    expect(Math.abs(slam.P[0]![index]!)).toBe(0)
    slam.updateRangeTo('s', 10, 0.05)
    const cross = Math.abs(slam.P[0]![index]!) + Math.abs(slam.P[1]![index + 1]!)
    expect(cross).toBeGreaterThan(0.01)
  })

  it('pulls a roughly placed station onto the truth while the cart loops', () => {
    const { slam, x, y } = drive()
    const free = slam.landmark('c')!
    const err = Math.hypot(slam.x[free.index]! - free.truthX, slam.x[free.index + 1]! - free.truthY)
    expect(err).toBeLessThan(0.8)
    expect(slam.meanLandmarkError()).toBeLessThan(0.8)
    expect(Math.hypot(slam.pose().x - x, slam.pose().y - y)).toBeLessThan(1.5)
  })

  it('keeps the cart NEES in a plausible band', () => {
    const { nees } = drive(5)
    const late = nees.slice(-80)
    const mean = late.reduce((s, v) => s + v, 0) / late.length
    expect(mean).toBeGreaterThan(0.05)
    expect(mean).toBeLessThan(12)
  })

  it('initializes an unknown source from a second bearing and then tightens it', () => {
    const slam = new SlamFilter([0, 0, 0, 1, 0, 0], [0.25, 0.25, 0.01, 0.1, 0.001, 0.25])
    const source = { x: 15, y: 8 }
    const hear = (x: number, y: number, theta: number, range: number | null) => {
      slam.x[0] = x
      slam.x[1] = y
      slam.x[2] = theta
      const bearing = Math.atan2(source.y - y, source.x - x) - theta
      return slam.hearSource({
        id: 'fountain',
        name: 'Fountain',
        bearing,
        range,
        bearingVar: 0.002,
        rangeVar: 0.2,
        truthX: source.x,
        truthY: source.y,
      })
    }
    expect(hear(0, 0, 0, null)).toBe('pending')
    expect(hear(0, 6, 0, null)).toBe('init')
    const born = slam.meanLandmarkError()
    for (let i = 0; i < 12; i++) hear(i * 0.8, 6, 0, Math.hypot(source.x - i * 0.8, source.y - 6))
    expect(slam.meanLandmarkError()).toBeLessThan(born)
    expect(slam.meanLandmarkError()).toBeLessThan(1.5)
  })

  it('shrinks campus landmark error on a short drive', () => {
    const cfg = defaultConfig()
    cfg.slam = true
    const sim = new Simulator(loadCampus(), cfg, { seed: 4 })
    const born = sim.history[0]!.landmarkErr
    for (let i = 0; i < 500; i++) sim.step(0.05)
    const late = sim.history.slice(-40)
    const landmark = late.reduce((s, row) => s + row.landmarkErr, 0) / late.length
    const cart = late.reduce((s, row) => s + row.posErr, 0) / late.length
    const nees = late.reduce((s, row) => s + row.nees, 0) / late.length
    expect(born).toBeGreaterThan(2)
    expect(landmark).toBeLessThan(born * 0.75)
    expect(cart).toBeLessThan(3)
    expect(nees).toBeGreaterThan(0.01)
    expect(nees).toBeLessThan(40)
    expect(sim.landmarkViews().some((mark) => mark.kind === 'source')).toBe(true)
  })
})
