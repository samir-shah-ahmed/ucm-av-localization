import type { Vec2 } from '../world/geom.ts'

export interface Camera {
  x: number
  y: number
  ppm: number
}

export function worldToScreen(cam: Camera, width: number, height: number, p: Vec2): { x: number; y: number } {
  return {
    x: (p.x - cam.x) * cam.ppm + width / 2,
    y: (cam.y - p.y) * cam.ppm + height / 2,
  }
}

export function screenToWorld(cam: Camera, width: number, height: number, sx: number, sy: number): Vec2 {
  return {
    x: (sx - width / 2) / cam.ppm + cam.x,
    y: cam.y - (sy - height / 2) / cam.ppm,
  }
}

export function fitCamera(
  bounds: { minX: number; minY: number; maxX: number; maxY: number },
  width: number,
  height: number,
  pad = 28,
): Camera {
  const bw = Math.max(20, bounds.maxX - bounds.minX)
  const bh = Math.max(20, bounds.maxY - bounds.minY)
  const ppm = Math.min((width - pad * 2) / bw, (height - pad * 2) / bh)
  return {
    x: (bounds.minX + bounds.maxX) / 2,
    y: (bounds.minY + bounds.maxY) / 2,
    ppm: Math.max(0.05, ppm),
  }
}
