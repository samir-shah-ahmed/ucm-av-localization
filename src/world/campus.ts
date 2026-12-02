import snapshotText from '../../data/ucm-campus.geojson?raw'
import { lonLatToEnu } from '../math/enu.ts'
import {
  clearOfBuildings,
  dist,
  losClear,
  pointInPoly,
  polygonArea,
  polygonCentroid,
  polylineLength,
  projectPolyline,
  type Polygon,
  type Vec2,
} from './geom.ts'
import { buildingHeightM } from '../sensors/rays.ts'
import { chooseLoop, roadTour, traceFaces } from './route.ts'

export const OSM_CREDIT = '© OpenStreetMap contributors'
export const OSM_LICENSE_URL = 'https://www.openstreetmap.org/copyright'

export interface Building extends Polygon {
  area: number
  centroid: Vec2
  bbox: { minX: number; minY: number; maxX: number; maxY: number }
  /** Extruded height in meters, from OSM height or building:levels. */
  heightM: number
}

export interface RoadLine {
  id: string
  name: string | null
  kind: string
  service: string | null
  pts: Vec2[]
  parkingAisle: boolean
  area: boolean
}

export interface Station {
  id: string
  name: string
  x: number
  y: number
  /** Boresight, radians CCW from east, aimed toward the cart route. */
  heading: number
}

export interface Landmark {
  id: string
  name: string
  x: number
  y: number
}

export interface Campus {
  buildings: Building[]
  roads: RoadLine[]
  parking: Polygon[]
  water: Polygon[]
  waterways: Vec2[][]
  outline: Vec2[] | null
  route: Vec2[]
  stations: Station[]
  corners: Landmark[]
  bounds: { minX: number; minY: number; maxX: number; maxY: number }
  routeBounds: { minX: number; minY: number; maxX: number; maxY: number }
  fetchedAt: string | null
  copyright: string
}

interface SnapFeature {
  properties: {
    layer?: string
    name?: string | null
    osmId?: string
    highway?: string
    service?: string
    building?: string
    area?: string
    height?: string
    'building:levels'?: string
  }
  geometry: { type: string; coordinates: unknown }
}

const BLOCKED_HIGHWAY = new Set([
  'steps',
  'proposed',
  'construction',
  'corridor',
  'elevator',
  'raceway',
  'platform',
  'bus_stop',
  'abandoned',
])

const STATION_TARGETS: { test: RegExp; label: string }[] = [
  { test: /kolligian/i, label: 'Kolligian Library' },
  { test: /classroom and office building 2/i, label: 'COB 2' },
  { test: /^classroom and office building$/i, label: 'COB' },
  { test: /science and engineering building i$/i, label: 'Science & Engineering 1' },
  { test: /science & engineering building 2|science and engineering 2/i, label: 'Science & Engineering 2' },
  { test: /social science/i, label: 'Social Sciences' },
  { test: /^student services building$/i, label: 'Student Services' },
  { test: /gallo/i, label: 'Gallo Recreation' },
  { test: /activities & athletics|activities and athletics/i, label: 'SAAC' },
  { test: /arts & computational|arts and computational/i, label: 'Arts & Computational Sciences' },
  { test: /biomedical/i, label: 'Biomedical Sciences' },
  { test: /^administration/i, label: 'Administration' },
]

let cached: Campus | null = null

export function loadCampus(): Campus {
  if (cached) return cached
  cached = buildCampus()
  return cached
}

/** Test hook so a fixture can replace the singleton. */
export function setCampusForTests(campus: Campus | null): void {
  cached = campus
}

function buildCampus(): Campus {
  const snap = JSON.parse(snapshotText) as {
    features: SnapFeature[]
    metadata?: { fetchedAt?: string; copyright?: string }
  }
  const buildings: Building[] = []
  const roads: RoadLine[] = []
  const parking: Polygon[] = []
  const water: Polygon[] = []
  const waterways: Vec2[][] = []
  let outline: Vec2[] | null = null

  for (const feature of snap.features) {
    const layer = feature.properties.layer
    const name = feature.properties.name ?? null
    const id = feature.properties.osmId ?? name ?? layer ?? 'feature'
    if (feature.geometry.type === 'Polygon') {
      const rings = feature.geometry.coordinates as number[][][]
      const outer = asRing(rings[0] ?? [])
      if (outer.length < 3) continue
      const holes = rings.slice(1).map(asRing).filter((r) => r.length >= 3)
      if (layer === 'campus') {
        outline = outer
        continue
      }
      if (layer === 'building') {
        buildings.push(
          makeBuilding(
            id,
            name,
            outer,
            holes,
            buildingHeightM({
              height: feature.properties.height,
              levels: feature.properties['building:levels'],
              kind: feature.properties.building,
            }),
          ),
        )
        continue
      }
      if (layer === 'parking') {
        parking.push({ id, name, pts: outer, holes })
        continue
      }
      if (layer === 'water') {
        water.push({ id, name, pts: outer, holes })
        continue
      }
      if (layer === 'road' && feature.properties.area === 'yes') {
        roads.push({
          id,
          name,
          kind: feature.properties.highway ?? 'pedestrian',
          service: feature.properties.service ?? null,
          pts: outer,
          parkingAisle: false,
          area: true,
        })
      }
      continue
    }
    if (feature.geometry.type === 'LineString') {
      const pts = asRing(feature.geometry.coordinates as number[][])
      if (pts.length < 2) continue
      if (layer === 'water') {
        waterways.push(pts)
        continue
      }
      if (layer === 'road') {
        roads.push({
          id,
          name,
          kind: feature.properties.highway ?? 'service',
          service: feature.properties.service ?? null,
          pts,
          parkingAisle: feature.properties.service === 'parking_aisle',
          area: false,
        })
      }
    }
  }

  const routable = roads.filter((road) => roadIsRoutable(road, buildings))
  const seed = routeSeed(buildings)
  const faces = traceFaces(routable.map((road) => road.pts), 3, 14)
  const anchors = anchorPoints(buildings)
  let route = roadTour(routable.map((road) => road.pts), anchors)
  if (!route || polylineLength(route) < 350 || longestLeg(route) > 160) route = chooseLoop(faces, seed, 320, 2600)
  if (!route) route = chooseLoop(faces, seed, 180, 4000)
  if (!route) route = fallbackSpur(routable, seed)
  const stations = placeStations(buildings, route)
  const corners = buildingCorners(buildings)
  const bounds = boundsOf([
    ...buildings.map((b) => b.pts),
    ...roads.filter((r) => !r.area).map((r) => r.pts),
    outline ?? [],
  ])
  const routeBounds = pad(boundsOf([route]), 70)

  return {
    buildings,
    roads,
    parking,
    water,
    waterways,
    outline,
    route,
    stations,
    corners,
    bounds,
    routeBounds,
    fetchedAt: snap.metadata?.fetchedAt ?? null,
    copyright: snap.metadata?.copyright ?? OSM_CREDIT,
  }
}

function asRing(coords: number[][]): Vec2[] {
  const pts = coords.map((pair) => lonLatToEnu(pair[0]!, pair[1]!))
  if (pts.length > 1) {
    const a = pts[0]!
    const b = pts[pts.length - 1]!
    if (dist(a, b) < 0.05) pts.pop()
  }
  return pts
}

function makeBuilding(id: string, name: string | null, pts: Vec2[], holes: Vec2[][], heightM: number): Building {
  let minX = Infinity
  let minY = Infinity
  let maxX = -Infinity
  let maxY = -Infinity
  for (const p of pts) {
    minX = Math.min(minX, p.x)
    minY = Math.min(minY, p.y)
    maxX = Math.max(maxX, p.x)
    maxY = Math.max(maxY, p.y)
  }
  return {
    id,
    name,
    pts,
    holes,
    area: polygonArea(pts),
    centroid: polygonCentroid(pts),
    bbox: { minX, minY, maxX, maxY },
    heightM,
  }
}

function roadIsRoutable(road: RoadLine, buildings: Building[]): boolean {
  if (road.area || road.parkingAisle) return false
  if (BLOCKED_HIGHWAY.has(road.kind)) return false
  if (road.service === 'driveway' || road.service === 'parking_aisle') return false
  if (road.pts.length < 2) return false
  let inside = 0
  const samples = Math.min(5, road.pts.length)
  for (let i = 0; i < samples; i++) {
    const p = road.pts[Math.floor((i * (road.pts.length - 1)) / Math.max(samples - 1, 1))]!
    if (buildings.some((b) => pointInPoly(p, b.pts))) inside++
  }
  return inside < samples - 1
}

function longestLeg(route: Vec2[]): number {
  let worst = 0
  for (let i = 1; i < route.length; i++) worst = Math.max(worst, dist(route[i - 1]!, route[i]!))
  return worst
}

function anchorPoints(buildings: Building[]): Vec2[] {
  const tests = [
    /kolligian/i,
    /^classroom and office building$/i,
    /classroom and office building 2/i,
    /science and engineering building i$/i,
    /science & engineering building 2|science and engineering 2/i,
    /social science/i,
    /^student services building$/i,
    /gallo/i,
    /activities & athletics|activities and athletics/i,
    /biomedical/i,
    /administration building/i,
  ]
  const points: Vec2[] = []
  for (const test of tests) {
    const matches = buildings.filter((b) => b.name && test.test(b.name) && b.area > 80)
    matches.sort((a, b) => b.area - a.area)
    if (matches[0]) points.push(matches[0].centroid)
  }
  return points
}

function routeSeed(buildings: Building[]): Vec2 {
  const library = buildings.find((b) => b.name && /kolligian/i.test(b.name))
  if (library) return library.centroid
  const named = buildings.filter((b) => b.name && b.area > 400)
  if (named.length === 0) return { x: 0, y: 0 }
  const x = named.reduce((s, b) => s + b.centroid.x, 0) / named.length
  const y = named.reduce((s, b) => s + b.centroid.y, 0) / named.length
  return { x, y }
}

function fallbackSpur(roads: RoadLine[], seed: Vec2): Vec2[] {
  let best: Vec2[] = []
  let bestScore = -1
  for (const road of roads) {
    if (road.pts.length < 2) continue
    const mid = road.pts[Math.floor(road.pts.length / 2)]!
    const d = dist(mid, seed)
    if (d > 500) continue
    const score = road.pts.reduce((s, p, i) => (i === 0 ? 0 : s + dist(road.pts[i - 1]!, p)), 0) - d
    if (score > bestScore) {
      bestScore = score
      best = road.pts
    }
  }
  if (best.length >= 2) {
    const back = best.slice(0, -1).reverse()
    return [...best, ...back]
  }
  return [
    { x: seed.x - 40, y: seed.y - 20 },
    { x: seed.x + 80, y: seed.y - 20 },
    { x: seed.x + 80, y: seed.y + 40 },
    { x: seed.x - 40, y: seed.y + 40 },
    { x: seed.x - 40, y: seed.y - 20 },
  ]
}

function placeStations(buildings: Building[], route: Vec2[]): Station[] {
  const placed: Station[] = []
  for (const target of STATION_TARGETS) {
    const matches = buildings.filter((b) => b.name && target.test.test(b.name) && b.area > 80)
    matches.sort((a, b) => b.area - a.area)
    const building = matches[0]
    if (!building) continue
    const near = projectPolyline(route, building.centroid)
    if (near.distance > 110) continue
    const spot = poleOutside(building, near.point, buildings)
    if (!spot) continue
    if (placed.some((s) => Math.hypot(s.x - spot.x, s.y - spot.y) < 28)) continue
    const aim = projectPolyline(route, spot)
    placed.push({
      id: `sta-${placed.length + 1}`,
      name: target.label,
      x: spot.x,
      y: spot.y,
      heading: Math.atan2(aim.point.y - spot.y, aim.point.x - spot.x),
    })
  }
  if (placed.length < 4) {
    const length = route.reduce((s, p, i) => (i === 0 ? 0 : s + dist(route[i - 1]!, p)), 0)
    for (let k = 0; k < 6 && placed.length < 6; k++) {
      const at = ((k + 0.5) / 6) * length
      const pt = pointAt(route, at)
      const left = { x: -Math.sin(pt.heading), y: Math.cos(pt.heading) }
      const spot = clearOfBuildings(
        { x: pt.point.x + left.x * 7, y: pt.point.y + left.y * 7 },
        left,
        buildings,
        2,
      )
      if (buildings.some((b) => pointInPoly(spot, b.pts))) continue
      if (placed.some((s) => Math.hypot(s.x - spot.x, s.y - spot.y) < 40)) continue
      placed.push({
        id: `sta-${placed.length + 1}`,
        name: `Route pole ${k + 1}`,
        x: spot.x,
        y: spot.y,
        heading: Math.atan2(pt.point.y - spot.y, pt.point.x - spot.x),
      })
    }
  }
  return placed.slice(0, 8)
}

function poleOutside(building: Building, toward: Vec2, buildings: Building[]): Vec2 | null {
  const c = building.centroid
  let dx = toward.x - c.x
  let dy = toward.y - c.y
  const len = Math.hypot(dx, dy)
  if (len < 1) return null
  dx /= len
  dy /= len
  let lo = 0
  let hi = len
  for (let i = 0; i < 18; i++) {
    const mid = (lo + hi) / 2
    const p = { x: c.x + dx * mid, y: c.y + dy * mid }
    if (pointInPoly(p, building.pts)) lo = mid
    else hi = mid
  }
  const dir = { x: dx, y: dy }
  let spot = clearOfBuildings({ x: c.x + dx * (hi + 3.5), y: c.y + dy * (hi + 3.5) }, dir, buildings, 1.2)
  if (!buildings.some((b) => pointInPoly(spot, b.pts)) && losClear(spot, toward, buildings)) return spot
  // Try the four compass offsets from the bbox if the road-facing side is pinched.
  const { bbox } = building
  const tries = [
    { x: bbox.maxX + 4, y: c.y },
    { x: bbox.minX - 4, y: c.y },
    { x: c.x, y: bbox.maxY + 4 },
    { x: c.x, y: bbox.minY - 4 },
  ]
  tries.sort((a, b) => dist(a, toward) - dist(b, toward))
  for (const t of tries) {
    spot = clearOfBuildings(t, dir, buildings, 1)
    if (!buildings.some((b) => pointInPoly(spot, b.pts)) && losClear(spot, toward, buildings)) return spot
  }
  return null
}

function pointAt(pts: Vec2[], distance: number): { point: Vec2; heading: number } {
  let left = distance
  for (let i = 1; i < pts.length; i++) {
    const a = pts[i - 1]!
    const b = pts[i]!
    const len = dist(a, b)
    if (left <= len || i === pts.length - 1) {
      const t = len < 1e-6 ? 0 : Math.min(1, left / len)
      return {
        point: { x: a.x + (b.x - a.x) * t, y: a.y + (b.y - a.y) * t },
        heading: Math.atan2(b.y - a.y, b.x - a.x),
      }
    }
    left -= len
  }
  const last = pts[pts.length - 1]!
  return { point: last, heading: 0 }
}

function buildingCorners(buildings: Building[]): Landmark[] {
  const out: Landmark[] = []
  for (const building of buildings) {
    if (building.area < 40) continue
    const pts = building.pts
    for (let i = 0; i < pts.length; i++) {
      const prev = pts[(i - 1 + pts.length) % pts.length]!
      const cur = pts[i]!
      const next = pts[(i + 1) % pts.length]!
      const a1 = Math.atan2(cur.y - prev.y, cur.x - prev.x)
      const a2 = Math.atan2(next.y - cur.y, next.x - cur.x)
      let turn = a2 - a1
      while (turn > Math.PI) turn -= Math.PI * 2
      while (turn < -Math.PI) turn += Math.PI * 2
      if (Math.abs(turn) < 0.45) continue
      if (out.some((c) => Math.hypot(c.x - cur.x, c.y - cur.y) < 3)) continue
      out.push({
        id: `${building.id}#${i}`,
        name: building.name ?? 'corner',
        x: cur.x,
        y: cur.y,
      })
    }
  }
  return out
}

export function see(buildings: Building[], a: Vec2, b: Vec2): boolean {
  const minX = Math.min(a.x, b.x)
  const maxX = Math.max(a.x, b.x)
  const minY = Math.min(a.y, b.y)
  const maxY = Math.max(a.y, b.y)
  const hit: Polygon[] = []
  for (const building of buildings) {
    const box = building.bbox
    if (box.maxX < minX || box.minX > maxX || box.maxY < minY || box.minY > maxY) continue
    hit.push(building)
  }
  return losClear(a, b, hit)
}

function boundsOf(lines: Vec2[][]): { minX: number; minY: number; maxX: number; maxY: number } {
  let minX = Infinity
  let minY = Infinity
  let maxX = -Infinity
  let maxY = -Infinity
  for (const line of lines) {
    for (const p of line) {
      minX = Math.min(minX, p.x)
      minY = Math.min(minY, p.y)
      maxX = Math.max(maxX, p.x)
      maxY = Math.max(maxY, p.y)
    }
  }
  if (!Number.isFinite(minX)) return { minX: -200, minY: -200, maxX: 200, maxY: 200 }
  return { minX, minY, maxX, maxY }
}

function pad(b: { minX: number; minY: number; maxX: number; maxY: number }, m: number) {
  return { minX: b.minX - m, minY: b.minY - m, maxX: b.maxX + m, maxY: b.maxY + m }
}

export function majorLabel(building: Building): boolean {
  if (!building.name) return false
  if (building.area >= 500) return true
  return /library|engineering|classroom|social|gallo|athletic|administration|pavilion|dining|services|biomedical|sustainability/i.test(
    building.name,
  )
}
