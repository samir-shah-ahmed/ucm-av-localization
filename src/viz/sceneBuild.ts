import { covEllipse } from '../math/linalg.ts'
import type { Building, Campus } from '../world/campus.ts'
import type { Vec2 } from '../world/geom.ts'
import type { SimRay } from '../sim/simulator.ts'

export interface CloudPoint {
  x: number
  y: number
  z: number
  range: number
}

export interface EllipsoidFrame {
  /** Horizontal 2-sigma radii, meters. */
  hx: number
  hy: number
  /** Vertical radius, tied to the horizontal size so the blob shrinks with the covariance. */
  vz: number
  /** Rotation around the up axis, radians. */
  yaw: number
}

export type AcousticRole = 'direct' | 'echo-kept' | 'echo-rejected' | 'other'

export interface CampusBuild {
  buildings: number
  heights: number[]
  roadTriangles: number
  parking: number
  water: number
}

const LIDAR_ELEV_DEG = [-8, -4, 0, 4, 8, 12, 16]

/** OSM height when it is set, otherwise a 10 m stand-in. */
export function displayHeight(building: { heightM: number }): number {
  return building.heightM > 1 ? building.heightM : 10
}

/**
 * Vertical fan on each planar lidar hit. A return that clears the roof is dropped,
 * so the cloud sits on the facade the 2D scan actually struck.
 */
export function lidarPointCloud(
  origin: { x: number; y: number },
  hits: readonly Vec2[],
  heightAt: (hit: Vec2) => number,
  sensorZ = 1.15,
): CloudPoint[] {
  const out: CloudPoint[] = []
  for (const hit of hits) {
    const dx = hit.x - origin.x
    const dy = hit.y - origin.y
    const horizontal = Math.hypot(dx, dy)
    if (horizontal < 0.4) continue
    const roof = heightAt(hit)
    for (const deg of LIDAR_ELEV_DEG) {
      const z = sensorZ + horizontal * Math.tan((deg * Math.PI) / 180)
      if (z < 0.15 || z > roof - 0.05) continue
      const range = Math.hypot(horizontal, z - sensorZ)
      out.push({ x: hit.x, y: hit.y, z, range })
    }
  }
  return out
}

/** Nearest footprint height, for coloring a hit that landed on a wall. */
export function buildingHeightAt(hit: Vec2, buildings: readonly Building[]): number {
  let nearest = 10
  let best = 6
  for (const building of buildings) {
    const box = building.bbox
    if (hit.x < box.minX - 3 || hit.x > box.maxX + 3 || hit.y < box.minY - 3 || hit.y > box.maxY + 3) continue
    const dx = Math.max(box.minX - hit.x, 0, hit.x - box.maxX)
    const dy = Math.max(box.minY - hit.y, 0, hit.y - box.maxY)
    const d = Math.hypot(dx, dy)
    if (d < best) {
      best = d
      nearest = displayHeight(building)
    }
  }
  return nearest
}

export function acousticRole(ray: Pick<SimRay, 'kind' | 'label' | 'accepted'>): AcousticRole {
  if (ray.kind === 'lidar' || ray.kind === 'radar' || ray.kind === 'aoa') return 'other'
  const echo = ray.kind === 'echo' || ray.label === 'multipath' || ray.label === 'NLOS'
  if (!echo) return 'direct'
  return ray.accepted ? 'echo-kept' : 'echo-rejected'
}

/** 2-sigma ellipsoid. The vertical axis tracks the tighter horizontal radius. */
export function ellipsoidFrame(pxx: number, pxy: number, pyy: number): EllipsoidFrame {
  const ellipse = covEllipse(pxx, pxy, pyy, 2)
  const hx = clamp(ellipse.rx, 0.3, 28)
  const hy = clamp(ellipse.ry, 0.3, 28)
  const vz = clamp(0.3 * Math.min(hx, hy), 0.28, 8)
  return { hx, hy, vz, yaw: -ellipse.angle }
}

/** Triangle soup for a road ribbon, in Three.js coordinates (x, up, east-north y). */
export function roadRibbon(pts: readonly Vec2[], halfWidth: number, y = 0.07): Float32Array {
  const positions: number[] = []
  for (let i = 1; i < pts.length; i++) {
    const a = pts[i - 1]!
    const b = pts[i]!
    const dx = b.x - a.x
    const dz = b.y - a.y
    const len = Math.hypot(dx, dz)
    if (len < 0.35) continue
    const px = (-dz / len) * halfWidth
    const pz = (dx / len) * halfWidth
    const ax = a.x + px
    const az = a.y + pz
    const bx = a.x - px
    const bz = a.y - pz
    const cx = b.x - px
    const cz = b.y - pz
    const dx2 = b.x + px
    const dz2 = b.y + pz
    positions.push(ax, y, az, bx, y, bz, cx, y, cz, ax, y, az, cx, y, cz, dx2, y, dz2)
  }
  return new Float32Array(positions)
}

export function roadHalfWidth(road: { name: string | null; parkingAisle: boolean }): number {
  if (road.parkingAisle) return 0.9
  if (road.name) return 2.3
  return 1.15
}

export function summarizeCampus(campus: Campus): CampusBuild {
  let roadTriangles = 0
  for (const road of campus.roads) {
    if (road.area || road.pts.length < 2) continue
    const ribbon = roadRibbon(road.pts, roadHalfWidth(road))
    roadTriangles += ribbon.length / 9
  }
  return {
    buildings: campus.buildings.length,
    heights: campus.buildings.map((building) => displayHeight(building)),
    roadTriangles,
    parking: campus.parking.length,
    water: campus.water.length,
  }
}

/** Lift a ground polyline so station ends sit on the pole and the cart end sits on the roof array. */
export function liftRay(points: readonly Vec2[], cart: { x: number; y: number } | null): { x: number; y: number; z: number }[] {
  return points.map((point) => {
    const onCart = cart !== null && Math.hypot(point.x - cart.x, point.y - cart.y) < 1.6
    return { x: point.x, y: point.y, z: onCart ? 1.25 : 3.6 }
  })
}

function clamp(value: number, lo: number, hi: number): number {
  return Math.max(lo, Math.min(hi, value))
}
