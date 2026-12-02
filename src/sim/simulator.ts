import { wrapPi } from '../math/angles.ts'
import { speedOfSound } from '../math/enu.ts'
import { mulberry32, randn } from '../math/rng.ts'
import { Ekf } from '../fusion/ekf.ts'
import { bodyBearing, CB, dopplerMeas, rangeMeas, tdoaMeas, TH, V, worldBearing, X, Y } from '../fusion/meas.ts'
import { acousticRangeStd, aoaStd, type AcousticNoise } from '../sensors/noise.ts'
import { pointAlong, pointInPoly, projectPolyline, raycast, type Vec2 } from '../world/geom.ts'
import { see, type Building, type Campus, type Landmark, type Station } from '../world/campus.ts'
import { defaultConfig, type DriveMode, type SimConfig } from './config.ts'

export interface SimStation extends Station {
  enabled: boolean
  biasM: number
}

export interface SimRay {
  x0: number
  y0: number
  x1: number
  y1: number
  kind: 'acoustic' | 'aoa' | 'radar' | 'lidar'
  accepted: boolean
}

export interface Sample {
  t: number
  truthX: number
  truthY: number
  truthTh: number
  estX: number
  estY: number
  estTh: number
  posErr: number
  headErr: number
  nees: number
}

export interface Rmse {
  pos: number
  headingDeg: number
  nees: number
  n: number
}

interface Truth {
  x: number
  y: number
  theta: number
  v: number
  omega: number
}

/**
 * Ground-truth cart plus an EKF fed by simulated acoustic, radar, lidar, IMU, and wheel sensors.
 * The map is the bundled UC Merced snapshot. Building footprints occlude acoustics and stop lidar rays.
 */
export class Simulator {
  readonly campus: Campus
  config: SimConfig
  stations: SimStation[]
  drive: DriveMode = 'route'
  manual = { throttle: 0, steer: 0 }
  playing = true
  t = 0
  truth: Truth
  ekf: Ekf
  history: Sample[] = []
  trailTruth: Vec2[] = []
  trailEst: Vec2[] = []
  rays: SimRay[] = []
  lidarPoints: Vec2[] = []
  accepted = 0
  rejected = 0
  private rng: () => number
  private readonly trueBias: number
  private readonly seed: number

  constructor(campus: Campus, config: SimConfig = defaultConfig(), opts?: { seed?: number; warmup?: boolean }) {
    this.campus = campus
    this.config = config
    this.seed = opts?.seed ?? 7
    this.rng = mulberry32(this.seed)
    this.trueBias = config.imu.trueBias
    this.stations = []
    this.truth = { x: 0, y: 0, theta: 0, v: 0, omega: 0 }
    this.ekf = new Ekf([0, 0, 0, 0, 0, 0], [1, 1, 1, 1, 1, 1])
    this.reset(opts?.warmup ?? false)
  }

  reset(warmup = false): void {
    this.rng = mulberry32(this.seed)
    const library = this.campus.buildings.find((b) => b.name && /kolligian/i.test(b.name))
    const along = library ? projectPolyline(this.campus.route, library.centroid).along : 12
    let start = pointAlong(this.campus.route, along + 8)
    if (this.campus.buildings.some((b) => pointInPoly(start.point, b.pts))) {
      const left = { x: -Math.sin(start.heading), y: Math.cos(start.heading) }
      let cleared = false
      for (const sign of [1, -1]) {
        for (let distM = 3; distM <= 16; distM += 1.5) {
          const point = {
            x: start.point.x + left.x * sign * distM,
            y: start.point.y + left.y * sign * distM,
          }
          if (!this.campus.buildings.some((b) => pointInPoly(point, b.pts))) {
            start = { point, heading: start.heading }
            cleared = true
            break
          }
        }
        if (cleared) break
      }
    }
    this.truth = { x: start.point.x, y: start.point.y, theta: start.heading, v: 3.1, omega: 0 }
    const c = speedOfSound(this.config.temperatureC)
    this.stations = this.campus.stations.map((s) => ({
      ...s,
      enabled: true,
      biasM: randn(this.rng) * this.config.acoustic.sigmaSync * c,
    }))
    this.ekf = new Ekf(
      [this.truth.x + 5, this.truth.y - 3, wrapPi(this.truth.theta + 0.22), this.truth.v, 0, 0],
      [36, 36, 0.12, 0.6, 0.002, 16],
    )
    this.t = 0
    this.history = []
    this.trailTruth = []
    this.trailEst = []
    this.rays = []
    this.lidarPoints = []
    this.accepted = 0
    this.rejected = 0
    this.record()
    if (warmup) {
      const playing = this.playing
      this.playing = true
      for (let i = 0; i < 160; i++) this.step(0.05)
      this.playing = playing
    }
  }

  step(dt: number): void {
    if (!this.playing || !(dt > 0)) return
    const before = this.truth.v
    this.integrateTruth(dt)
    this.predict(dt, before)
    this.rays = []
    this.senseAcoustic()
    this.senseRadar()
    this.senseLidar()
    this.record()
    this.t += dt
  }

  addStation(x: number, y: number): void {
    const aim = projectPolyline(this.campus.route, { x, y })
    const c = speedOfSound(this.config.temperatureC)
    this.stations.push({
      id: `sta-user-${this.stations.length + 1}`,
      name: `Station ${this.stations.length + 1}`,
      x,
      y,
      heading: Math.atan2(aim.point.y - y, aim.point.x - x),
      enabled: true,
      biasM: randn(this.rng) * this.config.acoustic.sigmaSync * c,
    })
  }

  removeStation(id: string): void {
    this.stations = this.stations.filter((s) => s.id !== id)
  }

  rmse(seconds?: number): Rmse {
    const rows = seconds === undefined ? this.history : this.history.filter((s) => s.t >= this.t - seconds)
    return summarize(rows)
  }

  private integrateTruth(dt: number): void {
    const cmd = this.drive === 'manual' ? this.manualCommand() : purePursuit(this.truth, this.campus.route)
    const accel = clamp((cmd.v - this.truth.v) / dt, -2.2, 2.2)
    this.truth.v = clamp(this.truth.v + accel * dt, 0, 5.5)
    const yawAccel = clamp((cmd.omega - this.truth.omega) / dt, -2.5, 2.5)
    this.truth.omega = clamp(this.truth.omega + yawAccel * dt, -0.9, 0.9)
    this.truth.x += this.truth.v * Math.cos(this.truth.theta) * dt
    this.truth.y += this.truth.v * Math.sin(this.truth.theta) * dt
    this.truth.theta = wrapPi(this.truth.theta + this.truth.omega * dt)
  }

  private manualCommand(): { v: number; omega: number } {
    return {
      v: clamp(this.manual.throttle, -0.4, 1) * 4.2,
      omega: clamp(this.manual.steer, -1, 1) * 0.8,
    }
  }

  private predict(dt: number, prevV: number): void {
    const { imu, wheel } = this.config
    const yawNoise = imu.enabled ? imu.sigmaGyro : wheel.enabled ? wheel.sigmaW : 0.2
    let yaw = 0
    if (imu.enabled) yaw = this.truth.omega + this.trueBias + randn(this.rng) * imu.sigmaGyro
    else if (wheel.enabled) yaw = this.truth.omega + randn(this.rng) * wheel.sigmaW
    const wheelSpeed = wheel.enabled ? this.truth.v + randn(this.rng) * wheel.sigmaV : undefined
    const accel =
      !wheel.enabled && imu.enabled ? (this.truth.v - prevV) / dt + randn(this.rng) * imu.sigmaAccel : 0
    this.ekf.predict({
      dt,
      yawRate: yaw,
      wheelSpeed,
      accel,
      sigmaSpeed: wheel.enabled ? wheel.sigmaV : imu.enabled ? 0.2 : 0.7,
      sigmaYaw: yawNoise,
      sigmaAccel: !wheel.enabled && imu.enabled ? imu.sigmaAccel : 0,
      sigmaBiasWalk: imu.enabled ? imu.biasWalk : 0.0004,
      sigmaClockWalk: 0.015,
    })
  }

  private senseAcoustic(): void {
    const cfg = this.config.acoustic
    if (!cfg.enabled && !cfg.vehicleAoa && !cfg.stationAoa) return
    const noise = this.noise()
    const maxR = noise.ultrasonic ? Math.min(noise.maxRange, 30) : noise.maxRange
    const hits: { s: SimStation; z: number; r: number; los: boolean }[] = []
    for (const s of this.stations) {
      if (!s.enabled) continue
      const r = Math.hypot(this.truth.x - s.x, this.truth.y - s.y)
      if (r > maxR || r < 0.8) continue
      const los = see(this.campus.buildings, this.truth, s)
      if (!los && this.rng() > cfg.multipathProb * 0.4) continue
      let z = r + s.biasM + randn(this.rng) * acousticRangeStd(r, noise)
      if (!los || this.rng() < cfg.multipathProb) z += 2 + Math.abs(randn(this.rng)) * cfg.multipathExcess
      hits.push({ s, z, r, los })
    }
    const losHits = hits.filter((h) => h.los)
    const mode = !cfg.enabled ? 'off' : cfg.mode === 'auto' ? (losHits.length >= 2 ? 'tdoa' : 'toa') : cfg.mode
    if (mode === 'toa') {
      for (const h of hits) this.applyRange(h.s, h.z, h.r, noise)
    } else if (mode === 'tdoa' && losHits.length >= 2) {
      const ref = losHits[0]!
      for (const h of losHits.slice(1)) {
        const pred = tdoaMeas(this.ekf.x[X]!, this.ekf.x[Y]!, h.s.x, h.s.y, ref.s.x, ref.s.y)
        const variance = acousticRangeStd(h.r, noise) ** 2 + acousticRangeStd(ref.r, noise) ** 2
        const info = this.ekf.update(h.z - ref.z, pred.h, pred.H, variance)
        this.count(info.accepted)
        this.rays.push({
          x0: h.s.x,
          y0: h.s.y,
          x1: this.truth.x,
          y1: this.truth.y,
          kind: 'acoustic',
          accepted: info.accepted,
        })
      }
    }
    if (cfg.vehicleAoa) {
      for (const h of hits) {
        if (!h.los) continue
        const pred = bodyBearing(this.ekf.x[X]!, this.ekf.x[Y]!, this.ekf.x[TH]!, h.s.x, h.s.y)
        const z = wrapPi(Math.atan2(h.s.y - this.truth.y, h.s.x - this.truth.x) - this.truth.theta + randn(this.rng) * aoaStd(h.r, cfg.aoaSigma, cfg.ultrasonic))
        const info = this.ekf.update(z, pred.h, pred.H, aoaStd(h.r, cfg.aoaSigma, cfg.ultrasonic) ** 2, { angle: true })
        this.count(info.accepted)
        const reach = Math.min(18, h.r)
        this.rays.push({
          x0: this.truth.x,
          y0: this.truth.y,
          x1: this.truth.x + Math.cos(this.truth.theta + z) * reach,
          y1: this.truth.y + Math.sin(this.truth.theta + z) * reach,
          kind: 'aoa',
          accepted: info.accepted,
        })
      }
    }
    if (cfg.stationAoa) {
      for (const h of hits) {
        if (!h.los) continue
        const pred = worldBearing(this.ekf.x[X]!, this.ekf.x[Y]!, h.s.x, h.s.y, h.s.heading)
        const z = wrapPi(
          Math.atan2(this.truth.y - h.s.y, this.truth.x - h.s.x) -
            h.s.heading +
            randn(this.rng) * aoaStd(h.r, cfg.aoaSigma, cfg.ultrasonic),
        )
        const info = this.ekf.update(z, pred.h, pred.H, aoaStd(h.r, cfg.aoaSigma, cfg.ultrasonic) ** 2, { angle: true })
        this.count(info.accepted)
      }
    }
  }

  private applyRange(s: SimStation, z: number, r: number, noise: AcousticNoise): void {
    const pred = rangeMeas(this.ekf.x[X]!, this.ekf.x[Y]!, s.x, s.y, this.ekf.x[CB]!)
    const info = this.ekf.update(z, pred.h, pred.H, acousticRangeStd(r, noise) ** 2)
    this.count(info.accepted)
    const dir = Math.atan2(this.truth.y - s.y, this.truth.x - s.x)
    this.rays.push({
      x0: s.x,
      y0: s.y,
      x1: s.x + Math.cos(dir) * Math.max(z, 0),
      y1: s.y + Math.sin(dir) * Math.max(z, 0),
      kind: 'acoustic',
      accepted: info.accepted,
    })
  }

  private senseRadar(): void {
    const cfg = this.config.radar
    if (!cfg.enabled) return
    const marks: Landmark[] = [
      ...this.campus.corners,
      ...this.stations.filter((s) => s.enabled).map((s) => ({ id: s.id, name: s.name, x: s.x, y: s.y })),
    ]
    const hits: { m: Landmark; r: number }[] = []
    for (const m of marks) {
      const r = Math.hypot(m.x - this.truth.x, m.y - this.truth.y)
      if (r > cfg.maxRange || r < 1) continue
      if (!see(this.campus.buildings, this.truth, m)) continue
      hits.push({ m, r })
    }
    hits.sort((a, b) => a.r - b.r)
    for (const h of hits.slice(0, 8)) {
      const zR = h.r + randn(this.rng) * cfg.sigmaRange
      const predR = rangeMeas(this.ekf.x[X]!, this.ekf.x[Y]!, h.m.x, h.m.y, 0)
      predR.H[CB] = 0
      const infoR = this.ekf.update(zR, predR.h, predR.H, cfg.sigmaRange ** 2)
      const bearing = wrapPi(Math.atan2(h.m.y - this.truth.y, h.m.x - this.truth.x) - this.truth.theta)
      const zB = wrapPi(bearing + randn(this.rng) * cfg.sigmaBearing)
      const predB = bodyBearing(this.ekf.x[X]!, this.ekf.x[Y]!, this.ekf.x[TH]!, h.m.x, h.m.y)
      const infoB = this.ekf.update(zB, predB.h, predB.H, cfg.sigmaBearing ** 2, { angle: true })
      this.count(infoR.accepted)
      this.count(infoB.accepted)
      if (cfg.doppler) {
        const vx = this.truth.v * Math.cos(this.truth.theta)
        const vy = this.truth.v * Math.sin(this.truth.theta)
        const dx = this.truth.x - h.m.x
        const dy = this.truth.y - h.m.y
        const zD = (vx * dx + vy * dy) / h.r + randn(this.rng) * cfg.sigmaDoppler
        const predD = dopplerMeas(this.ekf.x[X]!, this.ekf.x[Y]!, this.ekf.x[TH]!, this.ekf.x[V]!, h.m.x, h.m.y)
        const infoD = this.ekf.update(zD, predD.h, predD.H, cfg.sigmaDoppler ** 2)
        this.count(infoD.accepted)
      }
      this.rays.push({
        x0: this.truth.x,
        y0: this.truth.y,
        x1: h.m.x,
        y1: h.m.y,
        kind: 'radar',
        accepted: infoR.accepted && infoB.accepted,
      })
    }
  }

  private senseLidar(): void {
    const cfg = this.config.lidar
    if (!cfg.enabled) {
      this.lidarPoints = []
      return
    }
    const near = this.campus.buildings.filter((b) => distPointBox(this.truth, b) <= cfg.maxRange + 2)
    const points: Vec2[] = []
    const half = cfg.fov / 2
    for (let a = -half; a <= half; a += cfg.angleStep) {
      const world = this.truth.theta + a
      const range = raycast(this.truth, world, near, cfg.maxRange)
      if (range < cfg.maxRange - 0.05) {
        points.push({
          x: this.truth.x + Math.cos(world) * range,
          y: this.truth.y + Math.sin(world) * range,
        })
      }
    }
    this.lidarPoints = points
    let used = 0
    for (const corner of this.campus.corners) {
      if (used >= 12) break
      const dx = corner.x - this.truth.x
      const dy = corner.y - this.truth.y
      const r = Math.hypot(dx, dy)
      if (r > cfg.maxRange || r < 0.8) continue
      const bearing = wrapPi(Math.atan2(dy, dx) - this.truth.theta)
      if (Math.abs(bearing) > half) continue
      if (!see(this.campus.buildings, this.truth, corner)) continue
      const hit = raycast(this.truth, this.truth.theta + bearing, near, cfg.maxRange)
      if (Math.abs(hit - r) > 1.4) continue
      const zR = r + randn(this.rng) * cfg.sigmaRange
      const predR = rangeMeas(this.ekf.x[X]!, this.ekf.x[Y]!, corner.x, corner.y, 0)
      predR.H[CB] = 0
      const infoR = this.ekf.update(zR, predR.h, predR.H, cfg.sigmaRange ** 2)
      const zB = wrapPi(bearing + randn(this.rng) * cfg.sigmaBearing)
      const predB = bodyBearing(this.ekf.x[X]!, this.ekf.x[Y]!, this.ekf.x[TH]!, corner.x, corner.y)
      const infoB = this.ekf.update(zB, predB.h, predB.H, cfg.sigmaBearing ** 2, { angle: true })
      this.count(infoR.accepted)
      this.count(infoB.accepted)
      used++
    }
    if (points.length > 0) {
      const a = points[0]!
      const b = points[Math.floor(points.length / 2)]!
      this.rays.push({ x0: this.truth.x, y0: this.truth.y, x1: a.x, y1: a.y, kind: 'lidar', accepted: true })
      this.rays.push({ x0: this.truth.x, y0: this.truth.y, x1: b.x, y1: b.y, kind: 'lidar', accepted: true })
    }
  }

  private record(): void {
    const pose = this.ekf.pose()
    const cov = this.ekf.positionCov()
    const ex = this.truth.x - pose.x
    const ey = this.truth.y - pose.y
    const det = cov.xx * cov.yy - cov.xy * cov.xy
    const nees =
      det > 1e-9 ? (ex * (cov.yy * ex - cov.xy * ey) + ey * (-cov.xy * ex + cov.xx * ey)) / det : 0
    const headErr = wrapPi(this.truth.theta - pose.theta)
    this.history.push({
      t: this.t,
      truthX: this.truth.x,
      truthY: this.truth.y,
      truthTh: this.truth.theta,
      estX: pose.x,
      estY: pose.y,
      estTh: pose.theta,
      posErr: Math.hypot(ex, ey),
      headErr,
      nees,
    })
    if (this.history.length > 4500) this.history.splice(0, this.history.length - 4500)
    this.trailTruth.push({ x: this.truth.x, y: this.truth.y })
    this.trailEst.push({ x: pose.x, y: pose.y })
    if (this.trailTruth.length > 1800) {
      this.trailTruth.splice(0, this.trailTruth.length - 1800)
      this.trailEst.splice(0, this.trailEst.length - 1800)
    }
  }

  private noise(): AcousticNoise {
    const a = this.config.acoustic
    return {
      temperatureC: this.config.temperatureC,
      sigmaTime: a.sigmaTime,
      sigmaSync: a.sigmaSync,
      ultrasonic: a.ultrasonic,
      maxRange: a.maxRange,
    }
  }

  private count(accepted: boolean): void {
    if (accepted) this.accepted++
    else this.rejected++
  }
}

function purePursuit(pose: Truth, route: Vec2[]): { v: number; omega: number } {
  const proj = projectPolyline(route, pose)
  const look = pointAlong(route, proj.along + 9)
  const bearing = Math.atan2(look.point.y - pose.y, look.point.x - pose.x)
  const err = wrapPi(bearing - pose.theta)
  return {
    v: 3.15 * Math.max(0.4, Math.cos(Math.min(Math.abs(err), 1.15))),
    omega: clamp(2.3 * err, -0.75, 0.75),
  }
}

function summarize(rows: Sample[]): Rmse {
  if (rows.length === 0) return { pos: 0, headingDeg: 0, nees: 0, n: 0 }
  let p = 0
  let h = 0
  let n = 0
  for (const row of rows) {
    p += row.posErr * row.posErr
    h += row.headErr * row.headErr
    n += row.nees
  }
  const k = rows.length
  return {
    pos: Math.sqrt(p / k),
    headingDeg: (Math.sqrt(h / k) * 180) / Math.PI,
    nees: n / k,
    n: k,
  }
}

function clamp(v: number, lo: number, hi: number): number {
  return Math.max(lo, Math.min(hi, v))
}

function distPointBox(p: { x: number; y: number }, b: Building): number {
  const dx = Math.max(b.bbox.minX - p.x, 0, p.x - b.bbox.maxX)
  const dy = Math.max(b.bbox.minY - p.y, 0, p.y - b.bbox.maxY)
  return Math.hypot(dx, dy)
}
