import { pointInPoly, polylineLength, type Vec2 } from './geom.ts'

interface Half {
  from: number
  to: number
  ang: number
  rev: number
}

/**
 * Trace the bounded faces of a planar road graph.
 * Each polyline is a road centerline. Vertices closer than `snap` meters are merged,
 * and degree-1 endpoints within `bridge` meters are joined so small OSM gaps still close.
 */
export function traceFaces(polylines: Vec2[][], snap = 2.5, bridge = 12): Vec2[][] {
  const keyOf = (p: Vec2) => `${Math.round(p.x / snap)},${Math.round(p.y / snap)}`
  const index = new Map<string, number>()
  const nodes: Vec2[] = []
  const idOf = (p: Vec2): number => {
    const k = keyOf(p)
    const hit = index.get(k)
    if (hit !== undefined) return hit
    const id = nodes.length
    nodes.push({ x: p.x, y: p.y })
    index.set(k, id)
    return id
  }

  const existing = new Set<string>()
  const halves: Half[] = []
  const addSeg = (a: Vec2, b: Vec2) => {
    const ia = idOf(a)
    const ib = idOf(b)
    if (ia === ib) return
    const key = ia < ib ? `${ia}:${ib}` : `${ib}:${ia}`
    if (existing.has(key)) return
    existing.add(key)
    const fwd = halves.length
    const rev = fwd + 1
    halves.push({ from: ia, to: ib, ang: Math.atan2(b.y - a.y, b.x - a.x), rev })
    halves.push({ from: ib, to: ia, ang: Math.atan2(a.y - b.y, a.x - b.x), rev: fwd })
  }

  for (const line of polylines) {
    for (let i = 1; i < line.length; i++) addSeg(line[i - 1]!, line[i]!)
  }

  const degree = new Array<number>(nodes.length).fill(0)
  for (let i = 0; i < halves.length; i += 2) degree[halves[i]!.from]!++

  const ends: number[] = []
  for (let i = 0; i < degree.length; i++) if (degree[i] === 1) ends.push(i)
  const bridged = new Set<number>()
  for (let i = 0; i < ends.length; i++) {
    if (bridged.has(i)) continue
    let best = -1
    let bestD = bridge
    for (let j = i + 1; j < ends.length; j++) {
      if (bridged.has(j)) continue
      const d = Math.hypot(nodes[ends[i]!]!.x - nodes[ends[j]!]!.x, nodes[ends[i]!]!.y - nodes[ends[j]!]!.y)
      if (d < bestD && d > 0.2) {
        bestD = d
        best = j
      }
    }
    if (best >= 0) {
      addSeg(nodes[ends[i]!]!, nodes[ends[best]!]!)
      bridged.add(i)
      bridged.add(best)
    }
  }

  const outgoing: number[][] = Array.from({ length: nodes.length }, () => [])
  for (let i = 0; i < halves.length; i++) outgoing[halves[i]!.from]!.push(i)

  const nextOf = (arrived: number): number => {
    const h = halves[arrived]!
    const choices = outgoing[h.to]!.slice().sort((a, b) => halves[a]!.ang - halves[b]!.ang)
    if (choices.length === 0) return -1
    const back = h.rev
    const idx = choices.indexOf(back)
    if (idx < 0) return choices[0]!
    return choices[(idx - 1 + choices.length) % choices.length]!
  }

  const used = new Uint8Array(halves.length)
  const faces: Vec2[][] = []
  for (let start = 0; start < halves.length; start++) {
    if (used[start]) continue
    const ring: Vec2[] = []
    const walked: number[] = []
    let e = start
    let guard = 0
    let closed = false
    while (guard++ < halves.length + 2) {
      if (used[e]) break
      walked.push(e)
      ring.push(nodes[halves[e]!.from]!)
      const n = nextOf(e)
      if (n < 0) break
      if (n === start) {
        closed = true
        break
      }
      e = n
    }
    if (!closed || ring.length < 3) continue
    for (const id of walked) used[id] = 1
    faces.push(ring)
  }
  return faces
}

export function signedArea(pts: Vec2[]): number {
  let twice = 0
  for (let i = 0; i < pts.length; i++) {
    const a = pts[i]!
    const b = pts[(i + 1) % pts.length]!
    twice += a.x * b.y - b.x * a.y
  }
  return twice / 2
}

/**
 * Smallest counter-clockwise road face that contains `seed` and is long enough
 * for a golf-cart loop. Falls back to the face whose centroid is nearest the seed.
 */
export function chooseLoop(faces: Vec2[][], seed: Vec2, minPerimeter = 280, maxPerimeter = 2800): Vec2[] | null {
  const ranked = faces
    .map((ring) => ({
      ring,
      area: signedArea(ring),
      perimeter: polylineLength([...ring, ring[0]!]),
    }))
    .filter((f) => f.area > 80 && f.perimeter >= minPerimeter && f.perimeter <= maxPerimeter)

  const containing = ranked.filter((f) => pointInPoly(seed, f.ring))
  containing.sort((a, b) => a.area - b.area)
  if (containing.length > 0) return close(containing[0]!.ring)

  ranked.sort((a, b) => {
    const ca = centroid(a.ring)
    const cb = centroid(b.ring)
    const da = (ca.x - seed.x) ** 2 + (ca.y - seed.y) ** 2
    const db = (cb.x - seed.x) ** 2 + (cb.y - seed.y) ** 2
    return da - db
  })
  const near = ranked.filter((f) => {
    const c = centroid(f.ring)
    return Math.hypot(c.x - seed.x, c.y - seed.y) < 450
  })
  return near[0] ? close(near[0].ring) : null
}

function close(ring: Vec2[]): Vec2[] {
  const out = ring.slice()
  const a = out[0]!
  const b = out[out.length - 1]!
  if (Math.hypot(a.x - b.x, a.y - b.y) > 0.05) out.push({ ...a })
  return out
}

interface Link {
  to: number
  w: number
  pts: Vec2[]
}

/**
 * Shortest-path loop on the road graph through the given waypoints, ordered
 * around their centroid. Each leg follows real centerlines.
 */
export function roadTour(lines: Vec2[][], waypoints: Vec2[], snap = 4): Vec2[] | null {
  if (waypoints.length < 3) return null
  const keyOf = (p: Vec2) => `${Math.round(p.x / snap)},${Math.round(p.y / snap)}`
  const index = new Map<string, number>()
  const nodes: Vec2[] = []
  const idOf = (p: Vec2) => {
    const key = keyOf(p)
    const hit = index.get(key)
    if (hit !== undefined) return hit
    const id = nodes.length
    nodes.push(p)
    index.set(key, id)
    return id
  }
  const adj: Link[][] = []
  const ensure = (id: number) => {
    while (adj.length <= id) adj.push([])
  }
  const add = (a: Vec2, b: Vec2) => {
    const ia = idOf(a)
    const ib = idOf(b)
    if (ia === ib) return
    ensure(ia)
    ensure(ib)
    const w = Math.hypot(nodes[ia]!.x - nodes[ib]!.x, nodes[ia]!.y - nodes[ib]!.y)
    if (w < 0.05) return
    if (adj[ia]!.some((e) => e.to === ib)) return
    const forward = [nodes[ia]!, nodes[ib]!]
    adj[ia]!.push({ to: ib, w, pts: forward })
    adj[ib]!.push({ to: ia, w, pts: [nodes[ib]!, nodes[ia]!] })
  }
  for (const line of lines) {
    for (let i = 1; i < line.length; i++) add(line[i - 1]!, line[i]!)
  }
  const ends: number[] = []
  for (let i = 0; i < adj.length; i++) if (adj[i]!.length === 1) ends.push(i)
  const bridged = new Set<number>()
  for (let i = 0; i < ends.length; i++) {
    if (bridged.has(ends[i]!)) continue
    let best = -1
    let bestD = 18
    for (let j = i + 1; j < ends.length; j++) {
      if (bridged.has(ends[j]!)) continue
      const d = Math.hypot(nodes[ends[i]!]!.x - nodes[ends[j]!]!.x, nodes[ends[i]!]!.y - nodes[ends[j]!]!.y)
      if (d < bestD) {
        bestD = d
        best = ends[j]!
      }
    }
    if (best >= 0) {
      add(nodes[ends[i]!]!, nodes[best]!)
      bridged.add(ends[i]!)
      bridged.add(best)
    }
  }

  const nearest = (p: Vec2) => {
    let id = 0
    let best = Infinity
    for (let i = 0; i < nodes.length; i++) {
      const d = Math.hypot(nodes[i]!.x - p.x, nodes[i]!.y - p.y)
      if (d < best) {
        best = d
        id = i
      }
    }
    return { id, distance: best }
  }

  const stops = waypoints
    .map((p) => ({ ...nearest(p), p }))
    .filter((s) => s.distance < 80)
  const unique: typeof stops = []
  for (const stop of stops) {
    if (!unique.some((u) => u.id === stop.id)) unique.push(stop)
  }
  if (unique.length < 3) return null
  const cx = unique.reduce((s, u) => s + nodes[u.id]!.x, 0) / unique.length
  const cy = unique.reduce((s, u) => s + nodes[u.id]!.y, 0) / unique.length
  unique.sort(
    (a, b) =>
      Math.atan2(nodes[a.id]!.y - cy, nodes[a.id]!.x - cx) - Math.atan2(nodes[b.id]!.y - cy, nodes[b.id]!.x - cx),
  )

  const path: Vec2[] = []
  for (let i = 0; i < unique.length; i++) {
    const leg = shortest(adj, unique[i]!.id, unique[(i + 1) % unique.length]!.id)
    if (!leg || leg.length < 2) continue
    if (path.length === 0) {
      path.push(...leg)
      continue
    }
    const end = path[path.length - 1]!
    const start = leg[0]!
    if (Math.hypot(end.x - start.x, end.y - start.y) > 12) continue
    path.push(...leg.slice(1))
  }
  if (path.length < 4) return null
  const first = path[0]!
  const last = path[path.length - 1]!
  const gap = Math.hypot(first.x - last.x, first.y - last.y)
  if (gap <= 30) path.push({ ...first })
  else path.push(...path.slice(0, -1).reverse())
  return path
}

function shortest(adj: Link[][], start: number, goal: number): Vec2[] | null {
  const n = adj.length
  const dist = new Float64Array(n).fill(Infinity)
  const prev = new Int32Array(n).fill(-1)
  const via = new Int32Array(n).fill(-1)
  const used = new Uint8Array(n)
  dist[start] = 0
  for (;;) {
    let u = -1
    let best = Infinity
    for (let i = 0; i < n; i++) {
      if (!used[i] && dist[i]! < best) {
        best = dist[i]!
        u = i
      }
    }
    if (u < 0 || u === goal) break
    used[u] = 1
    const edges = adj[u] ?? []
    for (let e = 0; e < edges.length; e++) {
      const edge = edges[e]!
      const next = dist[u]! + edge.w
      if (next < dist[edge.to]!) {
        dist[edge.to] = next
        prev[edge.to] = u
        via[edge.to] = e
      }
    }
  }
  if (!Number.isFinite(dist[goal]!)) return null
  const chunks: Vec2[][] = []
  let v = goal
  while (v !== start) {
    const u = prev[v]!
    if (u < 0) return null
    chunks.push(adj[u]![via[v]!]!.pts)
    v = u
  }
  chunks.reverse()
  const pts: Vec2[] = []
  for (const chunk of chunks) {
    if (pts.length === 0) pts.push(...chunk)
    else pts.push(...chunk.slice(1))
  }
  return pts
}

function centroid(ring: Vec2[]): Vec2 {
  let x = 0
  let y = 0
  for (const p of ring) {
    x += p.x
    y += p.y
  }
  return { x: x / ring.length, y: y / ring.length }
}
