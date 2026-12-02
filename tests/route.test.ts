import { describe, expect, it } from 'vitest'
import { pointInPoly, polygonArea } from '../src/world/geom.ts'
import { chooseLoop, signedArea, traceFaces } from '../src/world/route.ts'
import { lonLatToEnu, enuToLonLat, ORIGIN_LAT, ORIGIN_LON } from '../src/math/enu.ts'

describe('road-face route', () => {
  it('traces a square block', () => {
    const square = [
      { x: 0, y: 0 },
      { x: 40, y: 0 },
      { x: 40, y: 30 },
      { x: 0, y: 30 },
      { x: 0, y: 0 },
    ]
    const faces = traceFaces([square], 1, 0)
    const loop = chooseLoop(faces, { x: 10, y: 10 }, 10, 500)
    expect(loop).not.toBeNull()
    expect(signedArea(loop!)).toBeGreaterThan(0)
    expect(polygonArea(loop!)).toBeCloseTo(1200, 0)
    expect(pointInPoly({ x: 10, y: 10 }, loop!)).toBe(true)
  })

  it('keeps two adjacent blocks distinct', () => {
    const left = [
      { x: 0, y: 0 },
      { x: 20, y: 0 },
      { x: 20, y: 20 },
      { x: 0, y: 20 },
      { x: 0, y: 0 },
    ]
    const right = [
      { x: 20, y: 0 },
      { x: 40, y: 0 },
      { x: 40, y: 20 },
      { x: 20, y: 20 },
      { x: 20, y: 0 },
    ]
    const faces = traceFaces([left, right], 0.5, 0).filter((ring) => signedArea(ring) > 10)
    expect(faces.length).toBeGreaterThanOrEqual(2)
    const areas = faces.map((ring) => polygonArea(ring)).sort((a, b) => a - b)
    expect(areas[0]).toBeCloseTo(400, 0)
    expect(areas[1]).toBeCloseTo(400, 0)
  })
})

describe('local ENU frame', () => {
  it('is zero at the campus origin and invertible', () => {
    const zero = lonLatToEnu(ORIGIN_LON, ORIGIN_LAT)
    expect(zero.x).toBeCloseTo(0, 6)
    expect(zero.y).toBeCloseTo(0, 6)
    const back = enuToLonLat(250, -80)
    const again = lonLatToEnu(back.lon, back.lat)
    expect(again.x).toBeCloseTo(250, 4)
    expect(again.y).toBeCloseTo(-80, 4)
    expect(again.x).toBeGreaterThan(0)
  })
})
