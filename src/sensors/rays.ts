import type { Vec2 } from '../world/geom.ts'

/** Vertical wall from a building footprint edge, extruded to `height` meters. */
export interface Wall {
  a: Vec2
  b: Vec2
  height: number
  id: string
}

export interface AcousticPath {
  kind: 'direct' | 'specular' | 'ground' | 'diffuse'
  /** Path length in meters. */
  length: number
  /** Propagation delay in seconds. */
  delay: number
  /** Relative amplitude after spreading, air absorption, and reflection loss. */
  amplitude: number
  /** Arrival azimuth at the receiver, radians CCW from east. */
  angle: number
  /** Polyline of the path in the ground plane, receiver last. */
  points: Vec2[]
  order: number
  /** First-order specular wall. The image of the source is a function of this segment. */
  wall?: { a: Vec2; b: Vec2 }
}

export interface TraceQuery {
  source: Vec2
  sourceZ: number
  receiver: Vec2
  receiverZ: number
  walls: Wall[]
  /** Speed of sound, m/s. */
  c: number
  /** Air absorption, nepers per meter, at the chirp band. */
  alpha: number
  maxRange: number
  /** Specular bounce limit. 1 is first-order image sources. 2 adds one extra bounce. */
  maxBounces: number
}

/**
 * Height of an extruded footprint. OSM `height` wins, then `building:levels`
 * at 3.2 m per storey. Unknown buildings default to 10 m, dorms to 8 m.
 */
export function buildingHeightM(tags: { height?: string; levels?: string; kind?: string }): number {
  const parsed = Number.parseFloat(tags.height ?? '')
  if (Number.isFinite(parsed) && parsed > 1 && parsed < 120) return parsed
  const levels = Number.parseFloat(tags.levels ?? '')
  if (Number.isFinite(levels) && levels > 0 && levels < 40) return levels * 3.2
  if (tags.kind === 'dormitory' || tags.kind === 'residential') return 8
  return 10
}

export function wallsFromRings(rings: { id: string; pts: Vec2[]; height: number }[]): Wall[] {
  const walls: Wall[] = []
  for (const ring of rings) {
    const pts = ring.pts
    for (let i = 0; i < pts.length; i++) {
      const a = pts[i]!
      const b = pts[(i + 1) % pts.length]!
      if (Math.hypot(b.x - a.x, b.y - a.y) < 0.4) continue
      walls.push({ a, b, height: ring.height, id: ring.id })
    }
  }
  return walls
}

/**
 * Image-method ray trace. Specular hits use the wall as a mirror. A ground
 * bounce uses the z=0 mirror. One diffuse scatter is added off the nearest
 * visible wall so a blocked link still has an echo. Bounce order is capped.
 */
export function traceAcoustic(query: TraceQuery): AcousticPath[] {
  const paths: AcousticPath[] = []
  const walls = nearby(query.walls, query.source, query.receiver, query.maxRange)
  const directLen = Math.hypot(query.receiver.x - query.source.x, query.receiver.y - query.source.y, query.receiverZ - query.sourceZ)
  const directClear = !blocked(query.source, query.sourceZ, query.receiver, query.receiverZ, walls)
  if (directClear && directLen < query.maxRange) {
    let amp = attenuate(directLen, query.alpha, 1)
    if (grazes(query.source, query.receiver, walls, 1.6)) amp *= 0.28
    paths.push({
      kind: 'direct',
      length: directLen,
      delay: directLen / query.c,
      amplitude: amp,
      angle: Math.atan2(query.source.y - query.receiver.y, query.source.x - query.receiver.x),
      points: [query.source, query.receiver],
      order: 0,
    })
  }

  const ground = groundBounce(query, walls)
  if (ground) paths.push(ground)

  const specular = firstOrder(query, walls)
  for (const path of specular) paths.push(path)

  if (query.maxBounces >= 2) {
    for (const path of secondOrder(query, walls, specular)) paths.push(path)
  }

  if (!paths.some((p) => p.kind === 'direct')) {
    const diffuse = diffuseScatter(query, walls)
    if (diffuse) paths.push(diffuse)
  }

  paths.sort((a, b) => a.delay - b.delay)
  return paths
}

function attenuate(length: number, alpha: number, reflection: number): number {
  const spread = 1 / Math.max(length, 0.5)
  return spread * Math.exp(-alpha * length) * reflection
}

function nearby(walls: Wall[], source: Vec2, receiver: Vec2, maxRange: number): Wall[] {
  const mx = (source.x + receiver.x) / 2
  const my = (source.y + receiver.y) / 2
  const reach = maxRange * 0.75 + 30
  const out: Wall[] = []
  for (const wall of walls) {
    const cx = (wall.a.x + wall.b.x) / 2
    const cy = (wall.a.y + wall.b.y) / 2
    if (Math.hypot(cx - mx, cy - my) <= reach) out.push(wall)
  }
  return out
}

function blocked(a: Vec2, za: number, b: Vec2, zb: number, walls: Wall[], skip?: Wall): boolean {
  for (const wall of walls) {
    if (skip && wall === skip) continue
    const hit = segmentHit(a, b, wall.a, wall.b)
    if (!hit) continue
    const z = za + hit.t * (zb - za)
    if (z > 0.2 && z < wall.height - 0.05) return true
  }
  return false
}

function grazes(a: Vec2, b: Vec2, walls: Wall[], margin: number): boolean {
  for (const wall of walls) {
    if (pointSegmentDistance(wall.a, a, b) < margin || pointSegmentDistance(wall.b, a, b) < margin) return true
  }
  return false
}

function groundBounce(query: TraceQuery, walls: Wall[]): AcousticPath | null {
  const { source, receiver } = query
  const imageZ = -query.sourceZ
  const horiz = Math.hypot(receiver.x - source.x, receiver.y - source.y)
  if (horiz < 0.5) return null
  const length = Math.hypot(horiz, query.receiverZ - imageZ)
  if (length > query.maxRange) return null
  const t = query.sourceZ / (query.sourceZ + query.receiverZ)
  const bounce = { x: source.x + (receiver.x - source.x) * t, y: source.y + (receiver.y - source.y) * t }
  if (blocked(source, query.sourceZ, bounce, 0, walls)) return null
  if (blocked(bounce, 0, receiver, query.receiverZ, walls)) return null
  return {
    kind: 'ground',
    length,
    delay: length / query.c,
    amplitude: attenuate(length, query.alpha, 0.5),
    angle: Math.atan2(bounce.y - receiver.y, bounce.x - receiver.x),
    points: [source, bounce, receiver],
    order: 1,
  }
}

function firstOrder(query: TraceQuery, walls: Wall[]): AcousticPath[] {
  const out: AcousticPath[] = []
  const ranked = walls
    .map((wall) => ({ wall, d: Math.hypot((wall.a.x + wall.b.x) / 2 - query.source.x, (wall.a.y + wall.b.y) / 2 - query.source.y) }))
    .sort((a, b) => a.d - b.d)
    .slice(0, 28)
  for (const { wall } of ranked) {
    const image = reflect(query.source, wall.a, wall.b)
    const bounce = bounceOnSegment(image, query.receiver, wall)
    if (!bounce) continue
    const zHit = heightAt(image, query.sourceZ, query.receiver, query.receiverZ, bounce.tFromImage)
    if (zHit < 0.15 || zHit > wall.height - 0.05) continue
    if (blocked(query.source, query.sourceZ, bounce.point, zHit, walls, wall)) continue
    if (blocked(bounce.point, zHit, query.receiver, query.receiverZ, walls, wall)) continue
    const length = Math.hypot(query.receiver.x - image.x, query.receiver.y - image.y, query.receiverZ - query.sourceZ)
    if (length > query.maxRange || length < 0.4) continue
    out.push({
      kind: 'specular',
      length,
      delay: length / query.c,
      amplitude: attenuate(length, query.alpha, 0.62),
      angle: Math.atan2(bounce.point.y - query.receiver.y, bounce.point.x - query.receiver.x),
      points: [query.source, bounce.point, query.receiver],
      order: 1,
      wall: { a: { x: wall.a.x, y: wall.a.y }, b: { x: wall.b.x, y: wall.b.y } },
    })
    if (out.length >= 4) break
  }
  return out
}

function secondOrder(query: TraceQuery, walls: Wall[], first: AcousticPath[]): AcousticPath[] {
  if (first.length === 0) return []
  const out: AcousticPath[] = []
  const used = first.slice(0, 2)
  for (const path of used) {
    const mid = path.points[1]
    if (!mid) continue
    for (const wall of walls) {
      if (out.length >= 2) return out
      const image = reflect(mid, wall.a, wall.b)
      const bounce = bounceOnSegment(image, query.receiver, wall)
      if (!bounce) continue
      if (Math.hypot(bounce.point.x - mid.x, bounce.point.y - mid.y) < 0.8) continue
      const length = path.length + Math.hypot(query.receiver.x - image.x, query.receiver.y - image.y) - Math.hypot(query.receiver.x - mid.x, query.receiver.y - mid.y)
      if (!(length > path.length) || length > query.maxRange) continue
      out.push({
        kind: 'specular',
        length,
        delay: length / query.c,
        amplitude: attenuate(length, query.alpha, 0.62 * 0.62),
        angle: Math.atan2(bounce.point.y - query.receiver.y, bounce.point.x - query.receiver.x),
        points: [query.source, mid, bounce.point, query.receiver],
        order: 2,
      })
    }
  }
  return out
}

function diffuseScatter(query: TraceQuery, walls: Wall[]): AcousticPath | null {
  let best: { wall: Wall; point: Vec2; score: number } | null = null
  for (const wall of walls) {
    const point = { x: (wall.a.x + wall.b.x) / 2, y: (wall.a.y + wall.b.y) / 2 }
    const d1 = Math.hypot(point.x - query.source.x, point.y - query.source.y)
    const d2 = Math.hypot(query.receiver.x - point.x, query.receiver.y - point.y)
    if (d1 + d2 > query.maxRange) continue
    if (blocked(query.source, query.sourceZ, point, Math.min(query.sourceZ, wall.height * 0.5), walls, wall)) continue
    if (blocked(point, Math.min(query.receiverZ, wall.height * 0.5), query.receiver, query.receiverZ, walls, wall)) continue
    const score = d1 + d2
    if (!best || score < best.score) best = { wall, point, score }
  }
  if (!best) return null
  const length = best.score + Math.abs(query.sourceZ - query.receiverZ) * 0.25
  return {
    kind: 'diffuse',
    length,
    delay: length / query.c,
    amplitude: attenuate(length, query.alpha, 0.18),
    angle: Math.atan2(best.point.y - query.receiver.y, best.point.x - query.receiver.x),
    points: [query.source, best.point, query.receiver],
    order: 1,
  }
}

function reflect(p: Vec2, a: Vec2, b: Vec2): Vec2 {
  const dx = b.x - a.x
  const dy = b.y - a.y
  const len2 = dx * dx + dy * dy
  const t = ((p.x - a.x) * dx + (p.y - a.y) * dy) / len2
  const qx = a.x + t * dx
  const qy = a.y + t * dy
  return { x: 2 * qx - p.x, y: 2 * qy - p.y }
}

function bounceOnSegment(
  image: Vec2,
  receiver: Vec2,
  wall: Wall,
): { point: Vec2; tFromImage: number } | null {
  const hit = segmentHit(image, receiver, wall.a, wall.b)
  if (!hit) return null
  return {
    point: { x: image.x + hit.t * (receiver.x - image.x), y: image.y + hit.t * (receiver.y - image.y) },
    tFromImage: hit.t,
  }
}

function heightAt(image: Vec2, imageZ: number, receiver: Vec2, receiverZ: number, t: number): number {
  void image
  void receiver
  return imageZ + t * (receiverZ - imageZ)
}

function segmentHit(a: Vec2, b: Vec2, c: Vec2, d: Vec2): { t: number; u: number } | null {
  const d1x = b.x - a.x
  const d1y = b.y - a.y
  const d2x = d.x - c.x
  const d2y = d.y - c.y
  const den = d1x * d2y - d1y * d2x
  if (Math.abs(den) < 1e-9) return null
  const t = ((c.x - a.x) * d2y - (c.y - a.y) * d2x) / den
  const u = ((c.x - a.x) * d1y - (c.y - a.y) * d1x) / den
  if (t > 0.02 && t < 0.98 && u >= -0.02 && u <= 1.02) return { t, u }
  return null
}

function pointSegmentDistance(p: Vec2, a: Vec2, b: Vec2): number {
  const dx = b.x - a.x
  const dy = b.y - a.y
  const len2 = dx * dx + dy * dy
  if (len2 < 1e-9) return Math.hypot(p.x - a.x, p.y - a.y)
  const t = Math.max(0, Math.min(1, ((p.x - a.x) * dx + (p.y - a.y) * dy) / len2))
  return Math.hypot(p.x - (a.x + t * dx), p.y - (a.y + t * dy))
}
