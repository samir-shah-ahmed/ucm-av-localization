import { describe, expect, it } from 'vitest'
import { buildingHeightM, traceAcoustic, wallsFromRings } from '../src/sensors/rays.ts'
import {
  cauchyVariance,
  huberVariance,
  innovationGate,
  leaveOneOut,
  pickFirstArrival,
  pickStrongest,
  predictedRange,
  returnsBlockPath,
} from '../src/sensors/mitigate.ts'

const blocker: Wall[] = [
  ...wallsFromRings([
    {
      id: 'slab',
      height: 20,
      pts: [
        { x: 4.8, y: -1 },
        { x: 5.2, y: -1 },
        { x: 5.2, y: 6 },
        { x: 4.8, y: 6 },
      ],
    },
  ]),
  ...wallsFromRings([
    {
      id: 'north',
      height: 20,
      pts: [
        { x: -1, y: 7.8 },
        { x: 12, y: 7.8 },
        { x: 12, y: 8.2 },
        { x: -1, y: 8.2 },
      ],
    },
  ]),
]

describe('acoustic ray trace', () => {
  it('reads OSM height, then levels, then a default', () => {
    expect(buildingHeightM({ height: '14.5' })).toBeCloseTo(14.5)
    expect(buildingHeightM({ levels: '3' })).toBeCloseTo(9.6)
    expect(buildingHeightM({ kind: 'dormitory' })).toBe(8)
    expect(buildingHeightM({})).toBe(10)
  })

  it('blocks the direct path through a building and keeps a longer specular echo', () => {
    const paths = traceAcoustic({
      source: { x: 0, y: 2 },
      sourceZ: 1.2,
      receiver: { x: 10, y: 2 },
      receiverZ: 1.2,
      walls: blocker,
      c: 343,
      alpha: 0.002,
      maxRange: 80,
      maxBounces: 1,
    })
    expect(paths.some((p) => p.kind === 'direct')).toBe(false)
    const echo = paths.find((p) => p.kind === 'specular')
    expect(echo).toBeTruthy()
    expect(echo!.length).toBeGreaterThan(14)
    expect(echo!.length).toBeLessThan(17)
    expect(echo!.delay * 343).toBeCloseTo(echo!.length, 5)
    expect(echo!.amplitude).toBeLessThan(1 / echo!.length)
    expect(echo!.points.length).toBeGreaterThanOrEqual(3)
  })

  it('keeps a direct path and a later ground bounce in open space', () => {
    const paths = traceAcoustic({
      source: { x: 0, y: 0 },
      sourceZ: 1.2,
      receiver: { x: 10, y: 0 },
      receiverZ: 1.2,
      walls: [],
      c: 340,
      alpha: 0,
      maxRange: 40,
      maxBounces: 1,
    })
    const direct = paths.find((p) => p.kind === 'direct')
    const ground = paths.find((p) => p.kind === 'ground')
    expect(direct!.length).toBeCloseTo(10, 2)
    expect(ground!.length).toBeGreaterThan(direct!.length)
    expect(ground!.amplitude).toBeLessThan(direct!.amplitude)
  })

  it('lets a ray clear a low roof', () => {
    const low = wallsFromRings([
      {
        id: 'shed',
        height: 2,
        pts: [
          { x: 0, y: -2 },
          { x: 1, y: -2 },
          { x: 1, y: 2 },
          { x: 0, y: 2 },
        ],
      },
    ])
    const paths = traceAcoustic({
      source: { x: -5, y: 0 },
      sourceZ: 6,
      receiver: { x: 6, y: 0 },
      receiverZ: 6,
      walls: low,
      c: 343,
      alpha: 0,
      maxRange: 40,
      maxBounces: 1,
    })
    expect(paths.some((p) => p.kind === 'direct')).toBe(true)
  })
})

describe('multipath mitigation', () => {
  const echo = [
    { range: 12, amplitude: 0.2, angle: 0, kind: 'direct' as const, points: [], order: 0 },
    { range: 20, amplitude: 0.9, angle: 0.4, kind: 'specular' as const, points: [], order: 1 },
  ]

  it('locks the plain detector onto the loud echo and the first-arrival detector onto the direct path', () => {
    expect(pickStrongest(echo)!.range).toBe(20)
    expect(pickFirstArrival(echo)!.range).toBe(12)
  })

  it('gates a late arrival and keeps one inside the pose prior', () => {
    const prior = predictedRange(0, 0, 10, 0, 1, 0, 1)
    expect(prior.range).toBeCloseTo(10)
    expect(innovationGate(10.4, prior.range, prior.variance).accept).toBe(true)
    expect(innovationGate(18, prior.range, prior.variance).accept).toBe(false)
  })

  it('inflates variance for a large innovation and flags the inconsistent station', () => {
    const base = 0.25
    expect(huberVariance(base, 0.2)).toBe(base)
    expect(huberVariance(base, 2)).toBeGreaterThan(base)
    expect(cauchyVariance(base, 2)).toBeGreaterThan(huberVariance(base, 2))
    const id = leaveOneOut([
      { id: 'a', residual: 0.2, variance: 0.25 },
      { id: 'b', residual: -0.1, variance: 0.25 },
      { id: 'c', residual: 4.5, variance: 0.25 },
    ])
    expect(id).toBe('c')
  })

  it('treats a short return in front of a station as a blocked path', () => {
    const blocked = returnsBlockPath(
      { x: 0, y: 0 },
      { x: 20, y: 0 },
      [{ x: 8, y: 0.2 }],
    )
    const clear = returnsBlockPath(
      { x: 0, y: 0 },
      { x: 20, y: 0 },
      [{ x: 8, y: 6 }],
    )
    expect(blocked).toBe(true)
    expect(clear).toBe(false)
  })
})
