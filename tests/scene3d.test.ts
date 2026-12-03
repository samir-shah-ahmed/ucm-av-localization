import * as THREE from 'three'
import { describe, expect, it } from 'vitest'
import { loadCampus } from '../src/world/campus.ts'
import {
  acousticRole,
  ellipsoidFrame,
  lidarPointCloud,
  roadRibbon,
  summarizeCampus,
} from '../src/viz/sceneBuild.ts'
import { addCampusStatic } from '../src/viz/scene3d.ts'

describe('3D scene builder', () => {
  it('extrudes the campus from OSM heights and lays roads on the ground', () => {
    const campus = loadCampus()
    const summary = summarizeCampus(campus)
    expect(summary.buildings).toBe(campus.buildings.length)
    expect(summary.buildings).toBeGreaterThan(40)
    expect(Math.min(...summary.heights)).toBeGreaterThan(2)
    expect(summary.heights.some((height) => height >= 8)).toBe(true)
    expect(summary.roadTriangles).toBeGreaterThan(100)
    expect(summary.water).toBeGreaterThan(0)

    const scene = new THREE.Scene()
    const built = addCampusStatic(scene, campus)
    expect(built.buildings).toBe(summary.buildings)
    expect(scene.children.length).toBeGreaterThan(20)
  })

  it('fans a lidar hit into a facade cloud below the roof', () => {
    const cloud = lidarPointCloud({ x: 0, y: 0 }, [{ x: 10, y: 0 }], () => 12)
    expect(cloud.length).toBeGreaterThan(3)
    expect(cloud.every((point) => point.z > 0.1 && point.z < 12)).toBe(true)
    expect(cloud.some((point) => point.z > 3)).toBe(true)
    expect(cloud.every((point) => point.range > 9 && point.range < 16)).toBe(true)
  })

  it('separates direct paths from rejected echoes', () => {
    expect(acousticRole({ kind: 'acoustic', label: 'LOS', accepted: true })).toBe('direct')
    expect(acousticRole({ kind: 'echo', label: 'multipath', accepted: false })).toBe('echo-rejected')
    expect(acousticRole({ kind: 'echo', label: 'multipath', accepted: true })).toBe('echo-kept')
    expect(acousticRole({ kind: 'lidar', accepted: true })).toBe('other')
  })

  it('shrinks the covariance ellipsoid when the landmark tightens', () => {
    const loose = ellipsoidFrame(12, 0, 12)
    const tight = ellipsoidFrame(0.04, 0, 0.05)
    expect(loose.hx).toBeGreaterThan(tight.hx * 3)
    expect(loose.vz).toBeGreaterThan(tight.vz)
    const ribbon = roadRibbon(
      [
        { x: 0, y: 0 },
        { x: 10, y: 0 },
      ],
      2,
    )
    expect(ribbon.length).toBe(18)
  })
})
