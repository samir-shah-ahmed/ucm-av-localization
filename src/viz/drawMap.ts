import { covEllipse } from '../math/linalg.ts'
import type { Heatmap } from '../sim/gdop.ts'
import type { LandmarkDraw, SimRay } from '../sim/simulator.ts'
import { majorLabel, type Building, type Campus, type Station } from '../world/campus.ts'
import type { Vec2 } from '../world/geom.ts'
import { worldToScreen, type Camera } from './project.ts'

export interface MapLayers {
  heatmap: boolean
  roads: boolean
  parking: boolean
  water: boolean
  buildings: boolean
  route: boolean
  rays: boolean
  lidar: boolean
  ellipse: boolean
  trails: boolean
  labels: boolean
}

export interface MapModel {
  campus: Campus
  stations: (Station & { enabled: boolean })[]
  truth?: { x: number; y: number; theta: number } | null
  est?: { x: number; y: number; theta: number; pxx: number; pxy: number; pyy: number } | null
  trailTruth: Vec2[]
  trailEst: Vec2[]
  rays: SimRay[]
  lidar: Vec2[]
  landmarks: LandmarkDraw[]
  sources: { id: string; name: string; x: number; y: number }[]
  circles: { x: number; y: number; r: number }[]
  heatmap: Heatmap | null
  heatCanvas: HTMLCanvasElement | null
  layers: MapLayers
  dragId: string | null
}

const RAY_COLOR: Record<SimRay['kind'], string> = {
  acoustic: 'rgba(126, 176, 224, 0.85)',
  aoa: 'rgba(226, 179, 64, 0.9)',
  radar: 'rgba(226, 122, 74, 0.8)',
  lidar: 'rgba(182, 211, 106, 0.35)',
  echo: 'rgba(214, 128, 214, 0.9)',
}

export function drawMap(ctx: CanvasRenderingContext2D, width: number, height: number, cam: Camera, model: MapModel): void {
  ctx.clearRect(0, 0, width, height)
  const grass = ctx.createLinearGradient(0, 0, 0, height)
  grass.addColorStop(0, '#1a2820')
  grass.addColorStop(1, '#24342b')
  ctx.fillStyle = grass
  ctx.fillRect(0, 0, width, height)

  if (model.layers.heatmap && model.heatmap && model.heatCanvas) {
    const h = model.heatmap
    const origin = worldToScreen(cam, width, height, { x: h.minX, y: h.minY + h.rows * h.cell })
    const across = h.cols * h.cell * cam.ppm
    const down = h.rows * h.cell * cam.ppm
    ctx.save()
    ctx.globalAlpha = 0.55
    ctx.imageSmoothingEnabled = true
    ctx.drawImage(model.heatCanvas, origin.x, origin.y, across, down)
    ctx.restore()
  }

  if (model.layers.water) {
    ctx.fillStyle = '#2a6576'
    for (const poly of model.campus.water) fillPoly(ctx, width, height, cam, poly.pts)
    ctx.strokeStyle = 'rgba(150, 206, 214, 0.45)'
    ctx.lineWidth = 1.5
    for (const line of model.campus.waterways) strokeLine(ctx, width, height, cam, line)
  }

  if (model.layers.parking) {
    ctx.fillStyle = 'rgba(78, 68, 54, 0.72)'
    ctx.strokeStyle = 'rgba(196, 176, 140, 0.25)'
    ctx.lineWidth = 1
    for (const lot of model.campus.parking) {
      fillPoly(ctx, width, height, cam, lot.pts)
      strokePoly(ctx, width, height, cam, lot.pts)
    }
  }

  if (model.layers.roads) {
    for (const road of model.campus.roads) {
      if (road.area) {
        ctx.fillStyle = 'rgba(92, 108, 96, 0.35)'
        fillPoly(ctx, width, height, cam, road.pts)
        continue
      }
      const named = Boolean(road.name)
      const aisle = road.parkingAisle
      ctx.strokeStyle = aisle ? 'rgba(150, 142, 126, 0.28)' : named ? 'rgba(232, 214, 180, 0.8)' : 'rgba(176, 186, 170, 0.55)'
      ctx.lineWidth = aisle ? Math.max(0.6, 1.1 * cam.ppm) : named ? Math.max(1.6, 3.2 * cam.ppm) : Math.max(1, 1.8 * cam.ppm)
      ctx.lineCap = 'round'
      ctx.lineJoin = 'round'
      strokeLine(ctx, width, height, cam, road.pts)
    }
  }

  if (model.campus.outline) {
    ctx.save()
    ctx.setLineDash([5, 6])
    ctx.strokeStyle = 'rgba(226, 179, 64, 0.35)'
    ctx.lineWidth = 1.25
    strokePoly(ctx, width, height, cam, model.campus.outline)
    ctx.restore()
  }

  if (model.layers.buildings) {
    for (const building of model.campus.buildings) {
      ctx.fillStyle = building.area > 800 ? '#e7d7b6' : '#d9c7a4'
      ctx.strokeStyle = '#5e4a34'
      ctx.lineWidth = 1
      fillPoly(ctx, width, height, cam, building.pts)
      strokePoly(ctx, width, height, cam, building.pts)
    }
    if (model.layers.labels) drawLabels(ctx, width, height, cam, model.campus.buildings)
  }

  if (model.layers.route && model.campus.route.length > 1) {
    ctx.save()
    ctx.strokeStyle = 'rgba(226, 91, 42, 0.9)'
    ctx.lineWidth = 2
    ctx.setLineDash([7, 6])
    strokeLine(ctx, width, height, cam, model.campus.route)
    ctx.restore()
  }

  if (model.layers.trails) {
    strokeTrail(ctx, width, height, cam, model.trailTruth, 'rgba(226, 91, 42, 0.7)')
    strokeTrail(ctx, width, height, cam, model.trailEst, 'rgba(62, 198, 198, 0.85)')
  }

  if (model.layers.lidar) {
    ctx.fillStyle = 'rgba(182, 211, 106, 0.8)'
    for (const p of model.lidar) {
      const s = worldToScreen(cam, width, height, p)
      ctx.fillRect(s.x - 1, s.y - 1, 2, 2)
    }
  }

  if (model.layers.rays) {
    for (const ray of model.rays) {
      ctx.strokeStyle = ray.accepted ? RAY_COLOR[ray.kind] : 'rgba(224, 96, 96, 0.75)'
      ctx.lineWidth = ray.kind === 'lidar' ? 1 : ray.kind === 'echo' ? 1.6 : 1.4
      ctx.setLineDash(ray.kind === 'echo' ? [4, 3] : [])
      ctx.beginPath()
      const pts = ray.points && ray.points.length > 1 ? ray.points : [{ x: ray.x0, y: ray.y0 }, { x: ray.x1, y: ray.y1 }]
      const first = worldToScreen(cam, width, height, pts[0]!)
      ctx.moveTo(first.x, first.y)
      for (let i = 1; i < pts.length; i++) {
        const p = worldToScreen(cam, width, height, pts[i]!)
        ctx.lineTo(p.x, p.y)
      }
      ctx.stroke()
      ctx.setLineDash([])
      if (ray.label && ray.label !== 'LOS' && cam.ppm > 0.4 && cam.ppm < 2.2) {
        const mid = pts[Math.floor(pts.length / 2)]!
        const s = worldToScreen(cam, width, height, mid)
        ctx.font = '10px "IBM Plex Sans", sans-serif'
        ctx.fillStyle = ray.accepted ? '#f3ead6' : '#e07a7a'
        ctx.fillText(ray.label, s.x + 4, s.y - 4)
      }
    }
  }

  ctx.save()
  ctx.setLineDash([4, 4])
  for (const circle of model.circles) {
    const c = worldToScreen(cam, width, height, circle)
    ctx.strokeStyle = 'rgba(62, 198, 198, 0.9)'
    ctx.lineWidth = 1.5
    ctx.beginPath()
    ctx.arc(c.x, c.y, Math.max(2, circle.r * cam.ppm), 0, Math.PI * 2)
    ctx.stroke()
  }
  ctx.restore()

  if (model.layers.ellipse && model.est) {
    const e = covEllipse(model.est.pxx, model.est.pxy, model.est.pyy, 2)
    const s = worldToScreen(cam, width, height, model.est)
    ctx.save()
    ctx.translate(s.x, s.y)
    ctx.rotate(-e.angle)
    ctx.beginPath()
    ctx.ellipse(0, 0, Math.max(2, e.rx * cam.ppm), Math.max(2, e.ry * cam.ppm), 0, 0, Math.PI * 2)
    ctx.fillStyle = 'rgba(62, 198, 198, 0.16)'
    ctx.strokeStyle = 'rgba(62, 198, 198, 0.9)'
    ctx.lineWidth = 1.25
    ctx.fill()
    ctx.stroke()
    ctx.restore()
  }

  drawLandmarks(ctx, width, height, cam, model)

  if (model.truth) drawCart(ctx, width, height, cam, model.truth, '#e25b2a', 'truth')
  if (model.est) drawCart(ctx, width, height, cam, model.est, '#3ec6c6', 'est')

  for (const station of model.stations) {
    const s = worldToScreen(cam, width, height, station)
    ctx.beginPath()
    ctx.fillStyle = station.enabled ? '#e2b340' : '#6d6456'
    ctx.strokeStyle = model.dragId === station.id ? '#fff6df' : '#2a2418'
    ctx.lineWidth = model.dragId === station.id ? 2 : 1
    ctx.arc(s.x, s.y, 6, 0, Math.PI * 2)
    ctx.fill()
    ctx.stroke()
    const hx = Math.cos(station.heading) * 12
    const hy = -Math.sin(station.heading) * 12
    ctx.strokeStyle = '#e2b340'
    ctx.beginPath()
    ctx.moveTo(s.x, s.y)
    ctx.lineTo(s.x + hx, s.y + hy)
    ctx.stroke()
    if (cam.ppm > 0.35) {
      ctx.font = '11px "IBM Plex Sans", "Segoe UI", sans-serif'
      ctx.fillStyle = '#f3ead6'
      ctx.fillText(station.name, s.x + 9, s.y - 8)
    }
  }

  drawScale(ctx, width, cam)
  ctx.font = '11px "IBM Plex Sans", "Segoe UI", sans-serif'
  ctx.fillStyle = 'rgba(232, 224, 208, 0.72)'
  ctx.textAlign = 'right'
  ctx.fillText('Map data © OpenStreetMap contributors', width - 12, height - 10)
  ctx.textAlign = 'left'
  drawNorth(ctx, width)
}

function fillPoly(ctx: CanvasRenderingContext2D, width: number, height: number, cam: Camera, pts: Vec2[]): void {
  if (pts.length < 3) return
  ctx.beginPath()
  const p0 = worldToScreen(cam, width, height, pts[0]!)
  ctx.moveTo(p0.x, p0.y)
  for (let i = 1; i < pts.length; i++) {
    const p = worldToScreen(cam, width, height, pts[i]!)
    ctx.lineTo(p.x, p.y)
  }
  ctx.closePath()
  ctx.fill()
}

function strokePoly(ctx: CanvasRenderingContext2D, width: number, height: number, cam: Camera, pts: Vec2[]): void {
  if (pts.length < 2) return
  ctx.beginPath()
  const p0 = worldToScreen(cam, width, height, pts[0]!)
  ctx.moveTo(p0.x, p0.y)
  for (let i = 1; i < pts.length; i++) {
    const p = worldToScreen(cam, width, height, pts[i]!)
    ctx.lineTo(p.x, p.y)
  }
  ctx.closePath()
  ctx.stroke()
}

function strokeLine(ctx: CanvasRenderingContext2D, width: number, height: number, cam: Camera, pts: Vec2[]): void {
  if (pts.length < 2) return
  ctx.beginPath()
  const p0 = worldToScreen(cam, width, height, pts[0]!)
  ctx.moveTo(p0.x, p0.y)
  for (let i = 1; i < pts.length; i++) {
    const p = worldToScreen(cam, width, height, pts[i]!)
    ctx.lineTo(p.x, p.y)
  }
  ctx.stroke()
}

function strokeTrail(ctx: CanvasRenderingContext2D, width: number, height: number, cam: Camera, pts: Vec2[], color: string): void {
  if (pts.length < 2) return
  ctx.strokeStyle = color
  ctx.lineWidth = 1.6
  strokeLine(ctx, width, height, cam, pts)
}

function drawLandmarks(ctx: CanvasRenderingContext2D, width: number, height: number, cam: Camera, model: MapModel): void {
  const estimated = new Set(model.landmarks.map((mark) => mark.id))
  for (const source of model.sources) {
    if (estimated.has(source.id)) continue
    const s = worldToScreen(cam, width, height, source)
    ctx.save()
    ctx.translate(s.x, s.y)
    ctx.rotate(Math.PI / 4)
    ctx.strokeStyle = '#9fd0ea'
    ctx.lineWidth = 1.4
    ctx.strokeRect(-4, -4, 8, 8)
    ctx.restore()
    if (cam.ppm > 0.35) {
      ctx.font = '11px "IBM Plex Sans", sans-serif'
      ctx.fillStyle = '#d7eef8'
      ctx.fillText(source.name, s.x + 8, s.y - 6)
    }
  }
  for (const mark of model.landmarks) {
    const truth = worldToScreen(cam, width, height, { x: mark.truthX, y: mark.truthY })
    ctx.strokeStyle = mark.kind === 'source' ? '#9fd0ea' : '#fff6df'
    ctx.lineWidth = 1.4
    ctx.beginPath()
    ctx.moveTo(truth.x - 5, truth.y - 5)
    ctx.lineTo(truth.x + 5, truth.y + 5)
    ctx.moveTo(truth.x - 5, truth.y + 5)
    ctx.lineTo(truth.x + 5, truth.y - 5)
    ctx.stroke()
    const e = covEllipse(mark.xx, mark.xy, mark.yy, 2)
    const s = worldToScreen(cam, width, height, mark)
    const color = mark.kind === 'source' ? 'rgba(126, 196, 232, 0.95)' : mark.surveyed ? 'rgba(243, 234, 214, 0.8)' : 'rgba(226, 179, 64, 0.95)'
    ctx.save()
    ctx.translate(s.x, s.y)
    ctx.rotate(-e.angle)
    ctx.beginPath()
    ctx.ellipse(0, 0, Math.max(2, e.rx * cam.ppm), Math.max(2, e.ry * cam.ppm), 0, 0, Math.PI * 2)
    ctx.strokeStyle = color
    ctx.lineWidth = 1.35
    ctx.stroke()
    ctx.restore()
    ctx.fillStyle = color
    ctx.beginPath()
    ctx.arc(s.x, s.y, 2.5, 0, Math.PI * 2)
    ctx.fill()
  }
}

function drawLabels(ctx: CanvasRenderingContext2D, width: number, height: number, cam: Camera, buildings: Building[]): void {
  ctx.font = '12px "IBM Plex Sans", "Segoe UI", sans-serif'
  ctx.textAlign = 'center'
  ctx.textBaseline = 'middle'
  const used: { x: number; y: number }[] = []
  const labeled = buildings.filter(majorLabel).sort((a, b) => b.area - a.area)
  for (const building of labeled) {
    const span = (building.bbox.maxX - building.bbox.minX) * cam.ppm
    if (span < 22) continue
    if (span < 48 && building.area < 3500) continue
    const s = worldToScreen(cam, width, height, building.centroid)
    if (s.x < 0 || s.y < 0 || s.x > width || s.y > height) continue
    if (used.some((u) => Math.hypot(u.x - s.x, u.y - s.y) < 22)) continue
    used.push(s)
    const text = shortName(building.name ?? '')
    ctx.lineWidth = 3
    ctx.strokeStyle = 'rgba(28, 24, 18, 0.75)'
    ctx.strokeText(text, s.x, s.y)
    ctx.fillStyle = '#2a241c'
    ctx.fillText(text, s.x, s.y)
  }
  ctx.textAlign = 'left'
  ctx.textBaseline = 'alphabetic'
}

function shortName(name: string): string {
  return name
    .replace('Science and Engineering', 'S&E')
    .replace('Science & Engineering', 'S&E')
    .replace('Classroom and Office Building', 'COB')
    .replace('Social Science & Management Building', 'SSM')
    .replace('Social Sciences and Management', 'SSM')
    .replace('Student Activities & Athletics Center', 'SAAC')
    .replace('Joseph E. Gallo Recreation & Wellness Center', 'Gallo Rec')
    .replace('Arts & Computational Sciences', 'ACS')
    .replace('Biomedical Sciences and Physics', 'BSP')
    .replace('Sustainability Research and Engineering', 'SRE')
    .replace('Leo and Dottie ', '')
}

function drawCart(
  ctx: CanvasRenderingContext2D,
  width: number,
  height: number,
  cam: Camera,
  pose: { x: number; y: number; theta: number },
  color: string,
  kind: 'truth' | 'est',
): void {
  const s = worldToScreen(cam, width, height, pose)
  ctx.save()
  ctx.translate(s.x, s.y)
  ctx.rotate(-pose.theta)
  const L = Math.max(11, 2.6 * cam.ppm)
  const W = Math.max(7, 1.35 * cam.ppm)
  ctx.fillStyle = color
  ctx.strokeStyle = '#1a140f'
  ctx.lineWidth = 1
  ctx.beginPath()
  ctx.moveTo(L * 0.55, 0)
  ctx.lineTo(-L * 0.4, W * 0.5)
  ctx.lineTo(-L * 0.25, 0)
  ctx.lineTo(-L * 0.4, -W * 0.5)
  ctx.closePath()
  if (kind === 'est') ctx.globalAlpha = 0.9
  ctx.fill()
  ctx.stroke()
  ctx.restore()
}

function drawScale(ctx: CanvasRenderingContext2D, width: number, cam: Camera): void {
  const target = 80
  const meters = target / cam.ppm
  const nice = niceLength(meters)
  const px = nice * cam.ppm
  const x = 14
  const y = 22
  ctx.strokeStyle = '#f3ead6'
  ctx.fillStyle = '#f3ead6'
  ctx.lineWidth = 1.5
  ctx.beginPath()
  ctx.moveTo(x, y)
  ctx.lineTo(x + px, y)
  ctx.moveTo(x, y - 4)
  ctx.lineTo(x, y + 4)
  ctx.moveTo(x + px, y - 4)
  ctx.lineTo(x + px, y + 4)
  ctx.stroke()
  ctx.font = '11px "IBM Plex Sans", "Segoe UI", sans-serif'
  ctx.fillText(`${nice >= 1000 ? `${nice / 1000} km` : `${Math.round(nice)} m`}`, x, y + 14)
  void width
}

function niceLength(meters: number): number {
  const pow = 10 ** Math.floor(Math.log10(Math.max(meters, 1)))
  const n = meters / pow
  const step = n >= 5 ? 5 : n >= 2 ? 2 : 1
  return step * pow
}

function drawNorth(ctx: CanvasRenderingContext2D, width: number): void {
  const x = width - 28
  const y = 36
  ctx.save()
  ctx.translate(x, y)
  ctx.fillStyle = '#e2b340'
  ctx.beginPath()
  ctx.moveTo(0, -12)
  ctx.lineTo(5, 8)
  ctx.lineTo(0, 4)
  ctx.lineTo(-5, 8)
  ctx.closePath()
  ctx.fill()
  ctx.fillStyle = '#f3ead6'
  ctx.font = '11px "IBM Plex Sans", "Segoe UI", sans-serif'
  ctx.textAlign = 'center'
  ctx.fillText('N', 0, -16)
  ctx.restore()
}

export function renderHeat(heat: Heatmap): HTMLCanvasElement {
  const canvas = document.createElement('canvas')
  canvas.width = heat.cols
  canvas.height = heat.rows
  const ctx = canvas.getContext('2d')
  if (!ctx) return canvas
  const img = ctx.createImageData(heat.cols, heat.rows)
  for (let row = 0; row < heat.rows; row++) {
    for (let col = 0; col < heat.cols; col++) {
      const src = row * heat.cols + col
      const yImg = heat.rows - 1 - row
      const i = (yImg * heat.cols + col) * 4
      const [r, g, b, a] = sigmaColor(heat.sigma[src] ?? Infinity)
      img.data[i] = r
      img.data[i + 1] = g
      img.data[i + 2] = b
      img.data[i + 3] = a
    }
  }
  ctx.putImageData(img, 0, 0)
  return canvas
}

function sigmaColor(sigma: number): [number, number, number, number] {
  if (!Number.isFinite(sigma)) return [120, 48, 42, 90]
  const t = Math.min(1, Math.log(Math.max(sigma, 0.25) / 0.25) / Math.log(12 / 0.25))
  const stops: [number, number, number][] = [
    [32, 110, 130],
    [46, 150, 120],
    [226, 179, 64],
    [226, 100, 55],
    [170, 50, 48],
  ]
  const x = t * (stops.length - 1)
  const i = Math.min(stops.length - 2, Math.floor(x))
  const f = x - i
  const a = stops[i]!
  const b = stops[i + 1]!
  return [
    Math.round(a[0] + (b[0] - a[0]) * f),
    Math.round(a[1] + (b[1] - a[1]) * f),
    Math.round(a[2] + (b[2] - a[2]) * f),
    150,
  ]
}
