import { execFileSync } from 'node:child_process'
import { describe, expect, it } from 'vitest'
import { Ekf } from '../src/fusion/ekf.ts'
import { parsePointCloud, parseRealSenseMessage } from '../src/live/realsense.ts'
import { depthSigma, facadeBlocks, observationFromPoint, planeObservation, scanDepth, type Facade } from '../src/sensors/depth.ts'

const wall: Facade = {
  pts: [
    { x: 4, y: -3 },
    { x: 4.4, y: -3 },
    { x: 4.4, y: 3 },
    { x: 4, y: 3 },
  ],
  heightM: 8,
  bbox: { minX: 4, minY: -3, maxX: 4.4, maxY: 3 },
}

describe('RealSense depth model', () => {
  it('grows the depth noise with range squared', () => {
    expect(depthSigma(2) / depthSigma(1)).toBeCloseTo(4, 5)
    expect(depthSigma(6)).toBeGreaterThan(depthSigma(3) * 3)
  })

  it('returns facade points inside the D435 range and field of view', () => {
    const image = scanDepth({ origin: { x: 0, y: 0 }, theta: 0, facades: [wall], cols: 16, rows: 10 })
    expect(image.points.length).toBeGreaterThan(8)
    expect(image.points.every((point) => point.range > 0.3 && point.range < 10)).toBe(true)
    expect(image.points.every((point) => point.z > 0.2 && point.z < 8)).toBe(true)
    expect(image.ranges.some((range) => range === 0)).toBe(true)
    expect(image.ranges.some((range) => range > 3 && range < 5)).toBe(true)
  })

  it('flags a station hidden behind a facade and keeps one in front', () => {
    expect(facadeBlocks({ x: 0, y: 0 }, 0, { x: 9, y: 0 }, [wall])).toBe(true)
    expect(facadeBlocks({ x: 0, y: 0 }, 0, { x: 2, y: 0 }, [wall])).toBe(false)
  })

  it('pulls a forward pose back onto the wall with a point-to-plane update', () => {
    const image = scanDepth({ origin: { x: 0, y: 0 }, theta: 0, facades: [wall], cols: 12, rows: 8 })
    const ekf = new Ekf([0.5, 0.05, 0, 0, 0, 0], [4, 4, 0.2, 0.1, 0.001, 1])
    const before = ekf.pose().x
    for (const point of image.points.filter((_, index) => index % 4 === 0).slice(0, 6)) {
      const obs = observationFromPoint(point)
      const pred = planeObservation(ekf.pose(), obs)
      ekf.update(0, pred.h, pred.H, obs.variance, { gate: 16 })
    }
    expect(ekf.pose().x).toBeLessThan(before - 0.05)
    expect(ekf.pose().x).toBeGreaterThan(-0.4)
  })
})

describe('RealSense frame parsing', () => {
  it('accepts a bridge frame and rejects a chirp', () => {
    const frame = parseRealSenseMessage({
      t: 'realsense',
      source: 'bag',
      stamp: 1.5,
      cols: 2,
      rows: 1,
      points: [
        [0.1, 0.2, 3],
        { x: -0.2, y: 0.1, z: 2.5 },
      ],
      imu: { gx: 0, gy: 0, gz: 0.1 },
    })
    expect(frame?.source).toBe('bag')
    expect(frame?.points).toHaveLength(2)
    expect(frame?.imu?.gz).toBeCloseTo(0.1)
    expect(parseRealSenseMessage({ t: 'chirp' })).toBeNull()
    expect(parseRealSenseMessage({ t: 'realsense', points: [] })).toBeNull()
  })

  it('reads an ASCII ply and a JSON cloud', () => {
    const ply = `ply
format ascii 1.0
element vertex 2
property float x
property float y
property float z
end_header
0.1 0.2 3
-0.2 0 2.5
`
    expect(parsePointCloud(ply)).toEqual([
      { x: 0.1, y: 0.2, z: 3 },
      { x: -0.2, y: 0, z: 2.5 },
    ])
    expect(parsePointCloud('{"points":[[1,2,3]]}')).toEqual([{ x: 1, y: 2, z: 3 }])
  })

  it('parses the python fake frame generator', () => {
    const raw = execFileSync('python3', ['tools/realsense_bridge.py', '--fake'], { encoding: 'utf8' })
    const frame = parseRealSenseMessage(JSON.parse(raw))
    expect(frame?.source).toBe('fake')
    expect(frame?.points).toHaveLength(48)
    expect(frame?.points.every((point) => Math.abs(point.z - 3) < 1e-6)).toBe(true)
    expect(frame?.imu?.gz).toBeCloseTo(0.02)
  })
})
