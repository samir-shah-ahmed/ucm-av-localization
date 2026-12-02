export interface Vec2 {
  x: number
  y: number
}

export interface Polygon {
  id: string
  name: string | null
  pts: Vec2[]
  /** Holes, each a ring. Used for drawing; occlusion uses the outer ring. */
  holes?: Vec2[][]
}

export function hypot(dx: number, dy: number): number {
  return Math.hypot(dx, dy)
}

export function dist(a: Vec2, b: Vec2): number {
  return Math.hypot(a.x - b.x, a.y - b.y)
}

export function lerp(a: Vec2, b: Vec2, t: number): Vec2 {
  return { x: a.x + (b.x - a.x) * t, y: a.y + (b.y - a.y) * t }
}

/** Proper segment intersection, excluding shared endpoints. */
export function segmentsIntersect(a: Vec2, b: Vec2, c: Vec2, d: Vec2): boolean {
  const d1x = b.x - a.x
  const d1y = b.y - a.y
  const d2x = d.x - c.x
  const d2y = d.y - c.y
  const den = d1x * d2y - d1y * d2x
  if (Math.abs(den) < 1e-12) return false
  const t = ((c.x - a.x) * d2y - (c.y - a.y) * d2x) / den
  const u = ((c.x - a.x) * d1y - (c.y - a.y) * d1x) / den
  const eps = 1e-7
  return t > eps && t < 1 - eps && u > eps && u < 1 - eps
}

export function pointInPoly(p: Vec2, poly: Vec2[]): boolean {
  let inside = false
  for (let i = 0, j = poly.length - 1; i < poly.length; j = i++) {
    const a = poly[i]!
    const b = poly[j]!
    const hit = a.y > p.y !== b.y > p.y && p.x < ((b.x - a.x) * (p.y - a.y)) / (b.y - a.y) + a.x
    if (hit) inside = !inside
  }
  return inside
}

export function losClear(a: Vec2, b: Vec2, obstacles: Polygon[], ignoreId?: string): boolean {
  for (const poly of obstacles) {
    if (poly.id === ignoreId) continue
    const pts = poly.pts
    for (let i = 0; i < pts.length; i++) {
      const c = pts[i]!
      const d = pts[(i + 1) % pts.length]!
      if (segmentsIntersect(a, b, c, d)) return false
    }
  }
  return true
}

/** Ray from origin along `angle` (radians). Returns range in meters, capped at maxRange. */
export function raycast(origin: Vec2, angle: number, obstacles: Polygon[], maxRange: number): number {
  const dx = Math.cos(angle)
  const dy = Math.sin(angle)
  let best = maxRange
  for (const poly of obstacles) {
    const pts = poly.pts
    for (let i = 0; i < pts.length; i++) {
      const a = pts[i]!
      const b = pts[(i + 1) % pts.length]!
      const t = raySegment(origin.x, origin.y, dx, dy, a.x, a.y, b.x, b.y)
      if (t !== null && t < best && t > 0.04) best = t
    }
  }
  return best
}

function raySegment(
  ox: number,
  oy: number,
  dx: number,
  dy: number,
  ax: number,
  ay: number,
  bx: number,
  by: number,
): number | null {
  const sx = bx - ax
  const sy = by - ay
  const den = dx * sy - dy * sx
  if (Math.abs(den) < 1e-12) return null
  const t = ((ax - ox) * sy - (ay - oy) * sx) / den
  const u = ((ax - ox) * dy - (ay - oy) * dx) / den
  if (t > 1e-4 && u >= 0 && u <= 1) return t
  return null
}

export function polygonCentroid(pts: Vec2[]): Vec2 {
  let twice = 0
  let cx = 0
  let cy = 0
  for (let i = 0; i < pts.length; i++) {
    const a = pts[i]!
    const b = pts[(i + 1) % pts.length]!
    const cross = a.x * b.y - b.x * a.y
    twice += cross
    cx += (a.x + b.x) * cross
    cy += (a.y + b.y) * cross
  }
  if (Math.abs(twice) < 1e-8) {
    const s = pts.reduce((acc, p) => ({ x: acc.x + p.x, y: acc.y + p.y }), { x: 0, y: 0 })
    return { x: s.x / pts.length, y: s.y / pts.length }
  }
  return { x: cx / (3 * twice), y: cy / (3 * twice) }
}

export function polygonArea(pts: Vec2[]): number {
  let twice = 0
  for (let i = 0; i < pts.length; i++) {
    const a = pts[i]!
    const b = pts[(i + 1) % pts.length]!
    twice += a.x * b.y - b.x * a.y
  }
  return Math.abs(twice) / 2
}

export function polylineLength(pts: Vec2[]): number {
  let n = 0
  for (let i = 1; i < pts.length; i++) n += dist(pts[i - 1]!, pts[i]!)
  return n
}

/** Closest point on a polyline and the distance along it. */
export function projectPolyline(pts: Vec2[], p: Vec2): { point: Vec2; along: number; distance: number; index: number } {
  let best = Infinity
  let point = pts[0] ?? { x: 0, y: 0 }
  let along = 0
  let index = 0
  let walked = 0
  for (let i = 1; i < pts.length; i++) {
    const a = pts[i - 1]!
    const b = pts[i]!
    const abx = b.x - a.x
    const aby = b.y - a.y
    const ab2 = abx * abx + aby * aby
    const t = ab2 < 1e-12 ? 0 : Math.min(1, Math.max(0, ((p.x - a.x) * abx + (p.y - a.y) * aby) / ab2))
    const q = { x: a.x + abx * t, y: a.y + aby * t }
    const d = dist(p, q)
    if (d < best) {
      best = d
      point = q
      along = walked + Math.sqrt(ab2) * t
      index = i - 1
    }
    walked += Math.sqrt(ab2)
  }
  return { point, along, distance: best, index }
}

export function pointAlong(pts: Vec2[], distance: number): { point: Vec2; heading: number } {
  const total = polylineLength(pts)
  let d = ((distance % total) + total) % total
  for (let i = 1; i < pts.length; i++) {
    const a = pts[i - 1]!
    const b = pts[i]!
    const len = dist(a, b)
    if (d <= len || i === pts.length - 1) {
      const t = len < 1e-9 ? 0 : d / len
      return { point: lerp(a, b, Math.min(1, t)), heading: Math.atan2(b.y - a.y, b.x - a.x) }
    }
    d -= len
  }
  const last = pts[pts.length - 1]!
  return { point: last, heading: 0 }
}

/** Push `p` out of every polygon along `dir` (unit) until it is outside, then add margin. */
export function clearOfBuildings(p: Vec2, dir: Vec2, buildings: Polygon[], margin: number): Vec2 {
  let q = { ...p }
  for (let step = 0; step < 40; step++) {
    const hit = buildings.find((b) => pointInPoly(q, b.pts))
    if (!hit) break
    q = { x: q.x + dir.x * 1.5, y: q.y + dir.y * 1.5 }
  }
  return { x: q.x + dir.x * margin, y: q.y + dir.y * margin }
}
