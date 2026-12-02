import { describe, expect, it } from 'vitest'
import { loadCampus, see } from '../src/world/campus.ts'
import { pointInPoly, polylineLength } from '../src/world/geom.ts'
import { Simulator } from '../src/sim/simulator.ts'
import { applyPreset, defaultConfig } from '../src/sim/config.ts'

describe('UC Merced snapshot', () => {
  const campus = loadCampus()

  it('uses real named buildings and a road loop', () => {
    const names = campus.buildings.map((b) => b.name).filter(Boolean)
    expect(names.some((name) => /kolligian/i.test(name!))).toBe(true)
    expect(names.some((name) => /science/i.test(name!))).toBe(true)
    expect(campus.roads.filter((road) => road.name).length).toBeGreaterThan(5)
    expect(campus.parking.length).toBeGreaterThan(0)
    expect(polylineLength(campus.route)).toBeGreaterThan(250)
    expect(campus.stations.length).toBeGreaterThanOrEqual(4)
  })

  it('keeps stations outside footprints and along the route', () => {
    for (const station of campus.stations) {
      expect(campus.buildings.some((b) => pointInPoly(station, b.pts))).toBe(false)
      let best = Infinity
      const route = campus.route
      for (let i = 1; i < route.length; i += 3) {
        best = Math.min(best, Math.hypot(route[i]!.x - station.x, route[i]!.y - station.y))
      }
      expect(best).toBeLessThan(120)
    }
  })

  it('occludes a ray that crosses a building', () => {
    const library = campus.buildings.find((b) => b.name && /kolligian/i.test(b.name))
    expect(library).toBeTruthy()
    const west = { x: library!.bbox.minX - 30, y: library!.centroid.y }
    const east = { x: library!.bbox.maxX + 30, y: library!.centroid.y }
    expect(see(campus.buildings, west, east)).toBe(false)
    expect(see(campus.buildings, west, { x: library!.bbox.minX - 5, y: library!.centroid.y })).toBe(true)
  })

  it('fuses sensors so position error falls', () => {
    const sim = new Simulator(campus, defaultConfig(), { seed: 4 })
    let peak = 0
    for (let i = 0; i < 400; i++) {
      sim.step(0.05)
      peak = Math.max(peak, sim.history[sim.history.length - 1]!.posErr)
    }
    const early = sim.history[0]!.posErr
    const late = sim.history.slice(-40).reduce((s, row) => s + row.posErr, 0) / 40
    expect(early).toBeGreaterThan(2)
    expect(late).toBeLessThan(2.5)
    expect(late).toBeLessThan(early * 0.5)
    expect(peak).toBeGreaterThan(late)

    const dead = new Simulator(campus, applyPreset(defaultConfig(), 'dead'), { seed: 4 })
    for (let i = 0; i < 400; i++) dead.step(0.05)
    const deadLate = dead.history.slice(-40).reduce((s, row) => s + row.posErr, 0) / 40
    expect(deadLate).toBeGreaterThan(late)
    const report = sim.acousticReport()
    expect(report.mitRmse).toBeLessThan(report.bareRmse + 0.05)
    expect(report.tp + report.fn + report.tn + report.fp).toBeGreaterThan(0)
  })
})
