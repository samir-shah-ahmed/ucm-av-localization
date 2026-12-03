/** Camera-frame point from the RealSense bridge or a file upload. x right, y down, z forward. */
export interface CameraPoint {
  x: number
  y: number
  z: number
}

export interface RealSenseFrame {
  source: 'live' | 'bag' | 'upload' | 'fake'
  stamp: number
  cols: number
  rows: number
  points: CameraPoint[]
  imu: { gx: number; gy: number; gz: number } | null
}

export function parseRealSenseMessage(raw: unknown): RealSenseFrame | null {
  if (!raw || typeof raw !== 'object') return null
  const msg = raw as Record<string, unknown>
  if (msg.t !== 'realsense') return null
  const points = parsePoints(msg.points)
  if (!points) return null
  const source = msg.source === 'live' || msg.source === 'bag' || msg.source === 'upload' || msg.source === 'fake' ? msg.source : 'live'
  const imu = parseImu(msg.imu)
  return {
    source,
    stamp: Number.isFinite(Number(msg.stamp)) ? Number(msg.stamp) : 0,
    cols: Number.isFinite(Number(msg.cols)) ? Number(msg.cols) : 0,
    rows: Number.isFinite(Number(msg.rows)) ? Number(msg.rows) : 0,
    points,
    imu,
  }
}

/** ASCII PLY, or a JSON document `{ "points": [[x,y,z], ...] }`. */
export function parsePointCloud(text: string): CameraPoint[] | null {
  const trimmed = text.trim()
  if (trimmed.startsWith('{') || trimmed.startsWith('[')) {
    try {
      const json = JSON.parse(trimmed) as unknown
      if (Array.isArray(json)) return parsePoints(json)
      if (json && typeof json === 'object' && 'points' in json) return parsePoints((json as { points: unknown }).points)
    } catch {
      return null
    }
    return null
  }
  if (!trimmed.startsWith('ply')) return null
  const lines = trimmed.split(/\r?\n/)
  let count = 0
  let header = 0
  let ascii = false
  for (let i = 0; i < lines.length; i++) {
    const line = lines[i]!.trim()
    if (line.startsWith('format ascii')) ascii = true
    if (line.startsWith('element vertex')) count = Number(line.split(/\s+/)[2] ?? 0)
    if (line === 'end_header') {
      header = i + 1
      break
    }
  }
  if (!ascii || count <= 0) return null
  const points: CameraPoint[] = []
  for (let i = 0; i < count && header + i < lines.length; i++) {
    const parts = lines[header + i]!.trim().split(/\s+/).map(Number)
    if (parts.length < 3 || parts.some((n) => !Number.isFinite(n))) return null
    points.push({ x: parts[0]!, y: parts[1]!, z: parts[2]! })
  }
  return points.length > 0 ? points : null
}

/** Body frame used by the cart: x forward, y left, z up. RealSense y is down. */
export function cameraToBody(point: CameraPoint): { bx: number; by: number; bz: number } {
  return { bx: point.z, by: -point.x, bz: -point.y }
}

export function bodyToWorld(
  pose: { x: number; y: number; theta: number },
  body: { bx: number; by: number; bz: number },
  sensorZ = 1.05,
): { x: number; y: number; z: number } {
  const c = Math.cos(pose.theta)
  const s = Math.sin(pose.theta)
  return {
    x: pose.x + body.bx * c - body.by * s,
    y: pose.y + body.bx * s + body.by * c,
    z: sensorZ + body.bz,
  }
}

function parsePoints(value: unknown): CameraPoint[] | null {
  if (!Array.isArray(value) || value.length === 0) return null
  const points: CameraPoint[] = []
  for (const item of value) {
    if (Array.isArray(item) && item.length >= 3) {
      const x = Number(item[0])
      const y = Number(item[1])
      const z = Number(item[2])
      if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) return null
      points.push({ x, y, z })
      continue
    }
    if (item && typeof item === 'object') {
      const rec = item as Record<string, unknown>
      const x = Number(rec.x)
      const y = Number(rec.y)
      const z = Number(rec.z)
      if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) return null
      points.push({ x, y, z })
      continue
    }
    return null
  }
  return points
}

function parseImu(value: unknown): RealSenseFrame['imu'] {
  if (!value || typeof value !== 'object') return null
  const rec = value as Record<string, unknown>
  const gx = Number(rec.gx)
  const gy = Number(rec.gy)
  const gz = Number(rec.gz)
  if (![gx, gy, gz].every(Number.isFinite)) return null
  return { gx, gy, gz }
}
