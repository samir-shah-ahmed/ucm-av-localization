import { wrapPi } from '../math/angles.ts'
import { speedOfSound } from '../math/enu.ts'
import { mulberry32, randn } from '../math/rng.ts'
import { Ekf } from '../fusion/ekf.ts'
import { bodyBearing, CB, dopplerMeas, rangeMeas, tdoaMeas, TH, V, worldBearing, X, Y } from '../fusion/meas.ts'
import { SlamFilter, type LandmarkKind } from '../fusion/slam.ts'
import { acousticRangeStd, aoaStd, type AcousticNoise } from '../sensors/noise.ts'
import {
  chooseBare,
  chooseMitigated,
  huberVariance,
  leaveOneOut,
  pathsToArrivals,
  predictedRange,
  returnsBlockPath,
} from '../sensors/mitigate.ts'
import { traceAcoustic, wallsFromRings, type AcousticPath, type Wall } from '../sensors/rays.ts'
import { facadeBlocks, observationFromPoint, planeObservation, scanDepth, type Facade } from '../sensors/depth.ts'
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
  kind: 'acoustic' | 'aoa' | 'radar' | 'lidar' | 'echo'
  accepted: boolean
  label?: 'LOS' | 'multipath' | 'NLOS'
  points?: Vec2[]
}

export interface RadarBlip {
  x: number
  y: number
  range: number
  /** Range rate, m/s. Negative means the cart is closing on the return. */
  radial: number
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
  bareErr: number
  mitErr: number
  /** Mean error of landmarks the SLAM filter has actually updated. */
  landmarkErr: number
  /** Known-map filter error, kept so SLAM can be compared with map-fixed localization. */
  mapErr: number
  slam: boolean
  /** Cart error of the filter that receives depth updates. */
  withDepthErr: number
  withoutDepthErr: number
  withDepthLandmark: number
  withoutDepthLandmark: number
}

export interface LandmarkDraw {
  id: string
  name: string
  kind: LandmarkKind
  surveyed: boolean
  x: number
  y: number
  truthX: number
  truthY: number
  xx: number
  xy: number
  yy: number
  updates: number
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
  radarBlips: RadarBlip[] = []
  lidarPoints: Vec2[] = []
  accepted = 0
  rejected = 0
  /** Outlier calls for the mitigated acoustic path. An outlier is a non-LOS arrival. */
  acousticScore = { tp: 0, fp: 0, tn: 0, fn: 0 }
  slam: SlamFilter | null = null
  /** Same SLAM filter with every update except depth, for the with/without panel. */
  slamPlain: SlamFilter | null = null
  sources: { id: string; name: string; x: number; y: number }[] = []
  depthCloud: { x: number; y: number; z: number }[] = []
  depthImage: { cols: number; rows: number; ranges: number[] } | null = null
  private mit!: Ekf
  private bare!: Ekf
  private readonly walls: Wall[]
  private traceCache = new Map<string, AcousticPath[]>()
  private rng: () => number
  private readonly trueBias: number
  private readonly seed: number

  constructor(campus: Campus, config: SimConfig = defaultConfig(), opts?: { seed?: number; warmup?: boolean }) {
    this.campus = campus
    this.config = config
    this.seed = opts?.seed ?? 7
    this.rng = mulberry32(this.seed)
    this.trueBias = config.imu.trueBias
    this.walls = wallsFromRings(campus.buildings.map((b) => ({ id: b.id, pts: b.pts, height: b.heightM })))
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
    const gps = this.config.slam
    const x0 = gps
      ? [this.truth.x + 1.1, this.truth.y - 0.7, wrapPi(this.truth.theta + 0.04), this.truth.v, 0, 0]
      : [this.truth.x + 5, this.truth.y - 3, wrapPi(this.truth.theta + 0.22), this.truth.v, 0, 0]
    const p0 = gps ? [2.25, 2.25, 0.02, 0.4, 0.002, 4] : [36, 36, 0.12, 0.6, 0.002, 16]
    this.mit = new Ekf(x0, p0)
    this.bare = new Ekf(x0, p0)
    this.ekf = this.config.acoustic.mitigation ? this.mit : this.bare
    this.slam = null
    this.slamPlain = null
    this.sources = []
    this.depthCloud = []
    this.depthImage = null
    if (gps) this.initSlam(x0)
    this.t = 0
    this.history = []
    this.trailTruth = []
    this.trailEst = []
    this.rays = []
    this.radarBlips = []
    this.lidarPoints = []
    this.accepted = 0
    this.rejected = 0
    this.acousticScore = { tp: 0, fp: 0, tn: 0, fn: 0 }
    this.traceCache.clear()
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
    this.radarBlips = []
    this.senseAcoustic()
    this.senseRadar()
    this.senseLidar()
    this.senseDepth()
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
    const added = this.stations[this.stations.length - 1]!
    if (this.slam) {
      const ang = this.stations.length
      const landmark = {
        id: added.id,
        name: added.name,
        kind: 'station' as const,
        x: x + 3 * Math.cos(ang),
        y: y + 3 * Math.sin(ang),
        std: 3.5,
        surveyed: false,
        truthX: x,
        truthY: y,
      }
      this.slam.addLandmark(landmark)
      this.slamPlain?.addLandmark(landmark)
    }
  }

  /** Keep landmark truth aligned when a station is dragged. Surveyed anchors follow the drag. */
  syncStation(id: string): void {
    const station = this.stations.find((s) => s.id === id)
    const mark = this.slam?.landmark(id)
    if (!station || !mark || !this.slam) return
    mark.truthX = station.x
    mark.truthY = station.y
    if (mark.surveyed) {
      this.slam.x[mark.index] = station.x
      this.slam.x[mark.index + 1] = station.y
    }
  }

  estimate(): { x: number; y: number; theta: number; pxx: number; pxy: number; pyy: number } {
    if (this.slam) {
      const pose = this.slam.pose()
      const cov = this.slam.positionCov()
      return { x: pose.x, y: pose.y, theta: pose.theta, pxx: cov.xx, pxy: cov.xy, pyy: cov.yy }
    }
    const pose = this.ekf.pose()
    const cov = this.ekf.positionCov()
    return { x: pose.x, y: pose.y, theta: pose.theta, pxx: cov.xx, pxy: cov.xy, pyy: cov.yy }
  }

  landmarkViews(): LandmarkDraw[] {
    if (!this.slam) return []
    return this.slam.landmarks.map((mark) => {
      const cov = this.slam!.landmarkCov(mark.id)!
      return {
        id: mark.id,
        name: mark.name,
        kind: mark.kind,
        surveyed: mark.surveyed,
        x: cov.x,
        y: cov.y,
        truthX: mark.truthX,
        truthY: mark.truthY,
        xx: cov.xx,
        xy: cov.xy,
        yy: cov.yy,
        updates: mark.updates,
      }
    })
  }

  slamReport(): { cartRmse: number; mapRmse: number; landmarkRmse: number; nees: number } | null {
    if (!this.slam) return null
    const rows = this.history.filter((row) => row.t > 0.5)
    if (rows.length === 0) return { cartRmse: 0, mapRmse: 0, landmarkRmse: 0, nees: 0 }
    const rms = (pick: (row: Sample) => number) => Math.sqrt(rows.reduce((s, row) => s + pick(row) ** 2, 0) / rows.length)
    const nees = rows.map((row) => row.nees).sort((a, b) => a - b)
    return {
      cartRmse: rms((row) => row.posErr),
      mapRmse: rms((row) => row.mapErr),
      landmarkRmse: rms((row) => row.landmarkErr),
      nees: nees[Math.floor((nees.length - 1) / 2)] ?? 0,
    }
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
    const { imu, wheel, realsense } = this.config
    const useDepthGyro = realsense.enabled && realsense.imu
    const yawNoise = useDepthGyro ? 0.002 : imu.enabled ? imu.sigmaGyro : wheel.enabled ? wheel.sigmaW : 0.2
    let yaw = 0
    if (useDepthGyro) yaw = this.truth.omega + randn(this.rng) * 0.002
    else if (imu.enabled) yaw = this.truth.omega + this.trueBias + randn(this.rng) * imu.sigmaGyro
    else if (wheel.enabled) yaw = this.truth.omega + randn(this.rng) * wheel.sigmaW
    const wheelSpeed = wheel.enabled ? this.truth.v + randn(this.rng) * wheel.sigmaV : undefined
    const accel =
      !wheel.enabled && imu.enabled ? (this.truth.v - prevV) / dt + randn(this.rng) * imu.sigmaAccel : 0
    const input = {
      dt,
      yawRate: yaw,
      wheelSpeed,
      accel,
      sigmaSpeed: wheel.enabled ? wheel.sigmaV : imu.enabled ? 0.2 : 0.7,
      sigmaYaw: yawNoise,
      sigmaAccel: !wheel.enabled && imu.enabled ? imu.sigmaAccel : 0,
      sigmaBiasWalk: useDepthGyro || imu.enabled ? imu.biasWalk : 0.0004,
      sigmaClockWalk: 0.015,
    }
    this.mit.predict(input)
    this.bare.predict(input)
    this.eachSlam((slam) => slam.predict(input))
    this.ekf = this.config.acoustic.mitigation ? this.mit : this.bare
  }

  private senseAcoustic(): void {
    const cfg = this.config.acoustic
    if (!cfg.enabled && !cfg.vehicleAoa && !cfg.stationAoa) return
    const noise = this.noise()
    const c = speedOfSound(noise.temperatureC)
    const maxR = noise.ultrasonic ? Math.min(noise.maxRange, 30) : noise.maxRange
    const alpha = noise.ultrasonic ? 0.05 : 0.003
    const candidates: { id: string; range: number; pred: number; variance: number; outlier: boolean }[] = []
    const choices: { s: SimStation; bareRange: number; mitRange: number | null; label: 'LOS' | 'multipath' | 'NLOS'; points: Vec2[]; outlier: boolean; mitRejected: boolean }[] = []

    for (const s of this.stations) {
      if (!s.enabled) continue
      const r = Math.hypot(this.truth.x - s.x, this.truth.y - s.y)
      if (r > maxR || r < 0.8) continue
      let bareRange: number
      let mitRange: number | null
      let label: 'LOS' | 'multipath' | 'NLOS' = 'LOS'
      let points: Vec2[] = [s, this.truth]
      let outlier = false
      let mitRejected = false
      if (cfg.rayTrace) {
        const paths = this.pathsFor(s, c, alpha, maxR)
        const loudEcho = paths.filter((path) => path.kind !== 'direct').sort((a, b) => b.amplitude - a.amplitude)[0]
        if (loudEcho && loudEcho.points.length > 1) {
          this.rays.push({
            x0: loudEcho.points[0]!.x,
            y0: loudEcho.points[0]!.y,
            x1: loudEcho.points[loudEcho.points.length - 1]!.x,
            y1: loudEcho.points[loudEcho.points.length - 1]!.y,
            kind: 'echo',
            accepted: true,
            label: loudEcho.kind === 'diffuse' ? 'NLOS' : 'multipath',
            points: loudEcho.points,
          })
        }
        const arrivals = pathsToArrivals(paths).map((a) => ({
          ...a,
          range: a.range + s.biasM + randn(this.rng) * acousticRangeStd(Math.min(a.range, maxR), noise) * 0.35,
        }))
        const bare = chooseBare(arrivals)
        const prior = predictedRange(this.mit.x[X]!, this.mit.x[Y]!, s.x, s.y, this.mit.positionCov().xx, this.mit.positionCov().xy, this.mit.positionCov().yy)
        const hasDirect = paths.some((path) => path.kind === 'direct')
        const blocked = !hasDirect && (returnsBlockPath(this.truth, s, this.lidarPoints) || this.depthBlocks(s))
        const mit = chooseMitigated({ arrivals, predicted: prior.range + this.mit.x[CB]!, variance: prior.variance, blockedByReturns: blocked })
        bareRange = bare.range ?? r + s.biasM
        mitRange = mit.rejected ? null : mit.range
        label = mit.label
        points = (mit.points.length > 0 ? mit.points : bare.points)
        outlier = bare.outlier
        mitRejected = mit.rejected || mitRange === null
        if (mit.rejected && mit.outlier) this.acousticScore.tp++
        else if (mit.rejected && !mit.outlier) this.acousticScore.fp++
        else if (!mit.rejected && mit.outlier) this.acousticScore.fn++
        else this.acousticScore.tn++
        if (this.slam && cfg.mitigation && cfg.enabled) {
          const spec = paths.find((path) => path.kind === 'specular' && path.order === 1 && path.wall)
          const wall = spec?.wall
          if (wall) {
            const zImg = spec.length + s.biasM + randn(this.rng) * 0.45
            this.eachSlam((slam) => slam.updateImageRange(s.id, wall.a, wall.b, zImg, 0.45 ** 2))
          }
        }
      } else {
        const los = see(this.campus.buildings, this.truth, s)
        if (!los && this.rng() > cfg.multipathProb * 0.4) continue
        let z = r + s.biasM + randn(this.rng) * acousticRangeStd(r, noise)
        const echoed = !los || this.rng() < cfg.multipathProb
        if (echoed) z += 2 + Math.abs(randn(this.rng)) * cfg.multipathExcess
        bareRange = z
        const prior = predictedRange(this.mit.x[X]!, this.mit.x[Y]!, s.x, s.y, this.mit.positionCov().xx, this.mit.positionCov().xy, this.mit.positionCov().yy)
        const gate = chooseMitigated({
          arrivals: [{ range: z, amplitude: 1, angle: 0, kind: echoed ? 'specular' : 'direct', points: [], order: echoed ? 1 : 0 }],
          predicted: prior.range,
          variance: prior.variance,
          blockedByReturns: false,
        })
        mitRange = gate.rejected ? null : z
        label = echoed ? (los ? 'multipath' : 'NLOS') : 'LOS'
        outlier = echoed
        mitRejected = gate.rejected
        if (gate.rejected && echoed) this.acousticScore.tp++
        else if (gate.rejected && !echoed) this.acousticScore.fp++
        else if (!gate.rejected && echoed) this.acousticScore.fn++
        else this.acousticScore.tn++
      }
      choices.push({ s, bareRange, mitRange, label, points, outlier, mitRejected })
      if (mitRange !== null) {
        const prior = predictedRange(this.mit.x[X]!, this.mit.x[Y]!, s.x, s.y, this.mit.positionCov().xx, this.mit.positionCov().xy, this.mit.positionCov().yy)
        candidates.push({ id: s.id, range: mitRange, pred: prior.range, variance: prior.variance, outlier })
      }
    }

    const dropId = leaveOneOut(candidates.map((c) => ({ id: c.id, residual: c.range - c.pred, variance: c.variance })))
    const mode = !cfg.enabled ? 'off' : cfg.mode === 'auto' ? (choices.filter((c) => c.label === 'LOS').length >= 2 ? 'tdoa' : 'toa') : cfg.mode

    for (const choice of choices) {
      this.applyTo(this.bare, choice.s, choice.bareRange, false, noise)
      const skipMit = choice.mitRejected || choice.s.id === dropId
      if (!skipMit && choice.mitRange !== null && mode !== 'tdoa') {
        this.applyTo(this.mit, choice.s, choice.mitRange, true, noise)
      }
      this.rays.push({
        x0: choice.points[0]?.x ?? choice.s.x,
        y0: choice.points[0]?.y ?? choice.s.y,
        x1: this.truth.x,
        y1: this.truth.y,
        kind: choice.label === 'LOS' ? 'acoustic' : 'echo',
        accepted: cfg.mitigation ? !skipMit && choice.mitRange !== null : true,
        label: choice.label,
        points: choice.points,
      })
    }
    if (mode === 'tdoa') {
      const usable = choices.filter((c) => c.label === 'LOS' && !c.mitRejected && c.mitRange !== null && c.s.id !== dropId)
      if (usable.length >= 2) {
        const ref = usable[0]!
        for (const choice of usable.slice(1)) {
          this.applyTdoa(this.mit, choice.s, ref.s, choice.mitRange! - ref.mitRange!, noise)
        }
      }
    }

    if (cfg.vehicleAoa || cfg.stationAoa) {
      for (const choice of choices) {
        if (choice.label !== 'LOS') continue
        const noiseB = aoaStd(Math.hypot(this.truth.x - choice.s.x, this.truth.y - choice.s.y), cfg.aoaSigma, cfg.ultrasonic)
        if (cfg.vehicleAoa) {
          const z = wrapPi(Math.atan2(choice.s.y - this.truth.y, choice.s.x - this.truth.x) - this.truth.theta + randn(this.rng) * noiseB)
          for (const filter of [this.mit, this.bare]) {
            const pred = bodyBearing(filter.x[X]!, filter.x[Y]!, filter.x[TH]!, choice.s.x, choice.s.y)
            const info = filter.update(z, pred.h, pred.H, noiseB ** 2, { angle: true })
            if (filter === this.ekf) this.count(info.accepted)
          }
          if (this.slam?.landmark(choice.s.id)) this.eachSlam((slam) => slam.updateBearingTo(choice.s.id, z, noiseB ** 2))
        }
        if (cfg.stationAoa) {
          const z = wrapPi(Math.atan2(this.truth.y - choice.s.y, this.truth.x - choice.s.x) - choice.s.heading + randn(this.rng) * noiseB)
          for (const filter of [this.mit, this.bare]) {
            const pred = worldBearing(filter.x[X]!, filter.x[Y]!, choice.s.x, choice.s.y, choice.s.heading)
            const info = filter.update(z, pred.h, pred.H, noiseB ** 2, { angle: true })
            if (filter === this.ekf) this.count(info.accepted)
          }
          if (this.slam?.landmark(choice.s.id)) this.eachSlam((slam) => slam.updateStationBearing(choice.s.id, z, choice.s.heading, noiseB ** 2))
        }
      }
    }
    if (cfg.enabled) this.slamFromAcoustic(choices, dropId, noise)
    if (cfg.enabled || cfg.vehicleAoa) this.senseSources()
  }

  private initSlam(x0: number[]): void {
    const prior = [2.25, 2.25, 0.02, 0.4, 0.002, 4]
    this.slam = new SlamFilter(x0, prior)
    this.slamPlain = this.config.realsense.enabled ? new SlamFilter(x0.slice(), prior) : null
    this.stations.forEach((station, i) => {
      const surveyed = i < 2
      const ang = i * 2.399
      const off = surveyed ? 0.2 : 4.2
      const landmark = {
        id: station.id,
        name: station.name,
        kind: 'station' as const,
        x: station.x + Math.cos(ang) * off,
        y: station.y + Math.sin(ang) * off,
        std: surveyed ? 0.25 : 3.5,
        surveyed,
        truthX: station.x,
        truthY: station.y,
      }
      this.slam!.addLandmark(landmark)
      this.slamPlain?.addLandmark(landmark)
    })
    this.sources = this.placeSources()
  }

  private placeSources(): { id: string; name: string; x: number; y: number }[] {
    const along = projectPolyline(this.campus.route, this.truth)
    const plan = [
      { id: 'src-fountain', name: 'Fountain', ahead: 22, side: 11 },
      { id: 'src-hvac', name: 'HVAC', ahead: 48, side: -9 },
    ]
    return plan.map((spot) => {
      const at = pointAlong(this.campus.route, along.along + spot.ahead)
      const left = { x: -Math.sin(at.heading), y: Math.cos(at.heading) }
      let p = this.outsideBuilding({ x: at.point.x + left.x * spot.side, y: at.point.y + left.y * spot.side })
      if (!see(this.campus.buildings, this.truth, p)) p = this.outsideBuilding(at.point)
      return { id: spot.id, name: spot.name, x: p.x, y: p.y }
    })
  }

  private outsideBuilding(p: Vec2): Vec2 {
    let cursor = { x: p.x, y: p.y }
    for (let k = 0; k < 14; k++) {
      const hit = this.campus.buildings.find((b) => pointInPoly(cursor, b.pts))
      if (!hit) return cursor
      const dx = cursor.x - hit.centroid.x
      const dy = cursor.y - hit.centroid.y
      const n = Math.hypot(dx, dy) || 1
      cursor = { x: cursor.x + (dx / n) * 5, y: cursor.y + (dy / n) * 5 }
    }
    return cursor
  }

  private slamFromAcoustic(
    choices: { s: SimStation; bareRange: number; mitRange: number | null; mitRejected: boolean }[],
    dropId: string | null,
    noise: AcousticNoise,
  ): void {
    const slam = this.slam
    if (!slam) return
    const robust = this.config.acoustic.mitigation
    for (const choice of choices) {
      if (!slam.landmark(choice.s.id)) continue
      const skip = robust && (choice.mitRejected || choice.s.id === dropId)
      const z = robust ? choice.mitRange : choice.bareRange
      if (skip || z === null) continue
      const pose = slam.pose()
      const mark = slam.landmark(choice.s.id)!
      const pred = Math.hypot(pose.x - slam.x[mark.index]!, pose.y - slam.x[mark.index + 1]!) + pose.clockBias
      const base = acousticRangeStd(Math.max(z, 1), noise) ** 2
      const variance = robust ? huberVariance(base, z - pred) : base
      this.eachSlam((filter) => {
        if (!filter.landmark(choice.s.id)) return
        filter.updateRangeTo(choice.s.id, z, variance)
      })
    }
  }

  private senseSources(): void {
    const slam = this.slam
    if (!slam) return
    for (const src of this.sources) {
      const dist = Math.hypot(this.truth.x - src.x, this.truth.y - src.y)
      if (dist > 42 || dist < 1.2) continue
      if (!see(this.campus.buildings, this.truth, src)) continue
      const bearing = wrapPi(Math.atan2(src.y - this.truth.y, src.x - this.truth.x) - this.truth.theta + randn(this.rng) * 0.03)
      const range = dist + randn(this.rng) * 0.6
      const heard = {
        id: src.id,
        name: src.name,
        bearing,
        range,
        bearingVar: 0.03 ** 2,
        rangeVar: 0.6 ** 2,
        truthX: src.x,
        truthY: src.y,
      }
      this.eachSlam((filter) => filter.hearSource(heard))
      this.rays.push({
        x0: this.truth.x,
        y0: this.truth.y,
        x1: src.x,
        y1: src.y,
        kind: 'acoustic',
        accepted: true,
        label: 'LOS',
        points: [
          { x: this.truth.x, y: this.truth.y },
          { x: src.x, y: src.y },
        ],
      })
    }
  }

  private pathsFor(station: SimStation, c: number, alpha: number, maxRange: number): AcousticPath[] {
    const key = `${station.id}:${Math.round(this.truth.x)}:${Math.round(this.truth.y)}`
    const cached = this.traceCache.get(key)
    if (cached) return cached
    const paths = traceAcoustic({
      source: station,
      sourceZ: 4,
      receiver: this.truth,
      receiverZ: 1.2,
      walls: this.walls,
      c,
      alpha,
      maxRange,
      maxBounces: 1,
    })
    this.traceCache.set(key, paths)
    if (this.traceCache.size > 400) this.traceCache.clear()
    return paths
  }

  private applyTo(filter: Ekf, s: SimStation, z: number, robust: boolean, noise: AcousticNoise): void {
    const pred = rangeMeas(filter.x[X]!, filter.x[Y]!, s.x, s.y, filter.x[CB]!)
    const base = acousticRangeStd(Math.max(z, 1), noise) ** 2
    const rVar = robust ? huberVariance(base, z - pred.h) : base
    const info = filter.update(z, pred.h, pred.H, rVar)
    if (filter === this.ekf) this.count(info.accepted)
  }

  private applyTdoa(filter: Ekf, a: SimStation, b: SimStation, z: number, noise: AcousticNoise): void {
    const pred = tdoaMeas(filter.x[X]!, filter.x[Y]!, a.x, a.y, b.x, b.y)
    const variance = acousticRangeStd(10, noise) ** 2 * 2
    const info = filter.update(z, pred.h, pred.H, variance)
    if (filter === this.ekf) this.count(info.accepted)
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
      const bearing = wrapPi(Math.atan2(h.m.y - this.truth.y, h.m.x - this.truth.x) - this.truth.theta)
      const zB = wrapPi(bearing + randn(this.rng) * cfg.sigmaBearing)
      let radarOk = false
      const zD = cfg.doppler
        ? ((this.truth.v * Math.cos(this.truth.theta)) * (this.truth.x - h.m.x) +
            (this.truth.v * Math.sin(this.truth.theta)) * (this.truth.y - h.m.y)) /
            h.r +
          randn(this.rng) * cfg.sigmaDoppler
        : 0
      for (const filter of [this.mit, this.bare]) {
        const predR = rangeMeas(filter.x[X]!, filter.x[Y]!, h.m.x, h.m.y, 0)
        predR.H[CB] = 0
        const infoR = filter.update(zR, predR.h, predR.H, cfg.sigmaRange ** 2)
        const predB = bodyBearing(filter.x[X]!, filter.x[Y]!, filter.x[TH]!, h.m.x, h.m.y)
        const infoB = filter.update(zB, predB.h, predB.H, cfg.sigmaBearing ** 2, { angle: true })
        if (filter === this.ekf) {
          this.count(infoR.accepted)
          this.count(infoB.accepted)
          radarOk = infoR.accepted && infoB.accepted
        }
        if (cfg.doppler) {
          const predD = dopplerMeas(filter.x[X]!, filter.x[Y]!, filter.x[TH]!, filter.x[V]!, h.m.x, h.m.y)
          const infoD = filter.update(zD, predD.h, predD.H, cfg.sigmaDoppler ** 2)
          if (filter === this.ekf) this.count(infoD.accepted)
        }
      }
      this.eachSlam((slam) => {
        const pose = slam.pose()
        const predR = rangeMeas(pose.x, pose.y, h.m.x, h.m.y, 0)
        predR.H[CB] = 0
        slam.updateVehicle(zR, predR.h, predR.H, cfg.sigmaRange ** 2)
        const predB = bodyBearing(pose.x, pose.y, pose.theta, h.m.x, h.m.y)
        slam.updateVehicle(zB, predB.h, predB.H, cfg.sigmaBearing ** 2, { angle: true })
        if (cfg.doppler) {
          const predD = dopplerMeas(pose.x, pose.y, pose.theta, pose.v, h.m.x, h.m.y)
          slam.updateVehicle(zD, predD.h, predD.H, cfg.sigmaDoppler ** 2)
        }
      })
      this.rays.push({
        x0: this.truth.x,
        y0: this.truth.y,
        x1: h.m.x,
        y1: h.m.y,
        kind: 'radar',
        accepted: radarOk,
      })
      this.radarBlips.push({ x: h.m.x, y: h.m.y, range: h.r, radial: zD, accepted: radarOk })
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
      const zB = wrapPi(bearing + randn(this.rng) * cfg.sigmaBearing)
      for (const filter of [this.mit, this.bare]) {
        const predR = rangeMeas(filter.x[X]!, filter.x[Y]!, corner.x, corner.y, 0)
        predR.H[CB] = 0
        const infoR = filter.update(zR, predR.h, predR.H, cfg.sigmaRange ** 2)
        const predB = bodyBearing(filter.x[X]!, filter.x[Y]!, filter.x[TH]!, corner.x, corner.y)
        const infoB = filter.update(zB, predB.h, predB.H, cfg.sigmaBearing ** 2, { angle: true })
        if (filter === this.ekf) {
          this.count(infoR.accepted)
          this.count(infoB.accepted)
        }
      }
      this.eachSlam((slam) => {
        const pose = slam.pose()
        const predR = rangeMeas(pose.x, pose.y, corner.x, corner.y, 0)
        predR.H[CB] = 0
        slam.updateVehicle(zR, predR.h, predR.H, cfg.sigmaRange ** 2)
        const predB = bodyBearing(pose.x, pose.y, pose.theta, corner.x, corner.y)
        slam.updateVehicle(zB, predB.h, predB.H, cfg.sigmaBearing ** 2, { angle: true })
      })
      used++
    }
    if (points.length > 0) {
      const a = points[0]!
      const b = points[Math.floor(points.length / 2)]!
      this.rays.push({ x0: this.truth.x, y0: this.truth.y, x1: a.x, y1: a.y, kind: 'lidar', accepted: true })
      this.rays.push({ x0: this.truth.x, y0: this.truth.y, x1: b.x, y1: b.y, kind: 'lidar', accepted: true })
    }
  }

  private senseDepth(): void {
    this.depthCloud = []
    this.depthImage = null
    const cfg = this.config.realsense
    if (!cfg.enabled) return
    const facades = this.facades()
    const image = scanDepth({
      origin: this.truth,
      theta: this.truth.theta,
      facades,
      noiseK: cfg.noiseK,
      noise: (range) => randn(this.rng) * Math.max(0.004, cfg.noiseK * range * range),
    })
    this.depthImage = { cols: image.cols, rows: image.rows, ranges: image.ranges }
    this.depthCloud = image.points.map((point) => ({ x: point.x, y: point.y, z: point.z }))
    const stride = Math.max(1, Math.floor(image.points.length / 8))
    for (let i = 0; i < image.points.length; i += stride) {
      const obs = observationFromPoint(image.points[i]!, cfg.noiseK)
      this.applyDepth(obs)
    }
  }

  private applyDepth(obs: ReturnType<typeof observationFromPoint>): void {
    for (const filter of [this.mit, this.bare]) {
      const pose = filter.pose()
      const pred = planeObservation(pose, obs)
      filter.update(0, pred.h, pred.H, obs.variance, { gate: 6.63 })
    }
    if (!this.slam) return
    const pose = this.slam.pose()
    const pred = planeObservation(pose, obs)
    this.slam.updateVehicle(0, pred.h, pred.H, obs.variance, { gate: 6.63 })
  }

  private depthBlocks(station: { x: number; y: number }): boolean {
    if (!this.config.realsense.enabled) return false
    return facadeBlocks(this.truth, this.truth.theta, station, this.facades())
  }

  private facades(): Facade[] {
    return this.campus.buildings.map((building) => ({
      pts: building.pts,
      heightM: building.heightM,
      bbox: building.bbox,
    }))
  }

  private eachSlam(fn: (slam: SlamFilter) => void): void {
    if (this.slam) fn(this.slam)
    if (this.slamPlain) fn(this.slamPlain)
  }

  depthReport(): { withCart: number; withoutCart: number; withLandmark: number; withoutLandmark: number } | null {
    if (!this.config.realsense.enabled) return null
    const rows = this.history.filter((row) => row.t > 0.5)
    if (rows.length === 0) return { withCart: 0, withoutCart: 0, withLandmark: 0, withoutLandmark: 0 }
    const rms = (pick: (row: Sample) => number) => Math.sqrt(rows.reduce((sum, row) => sum + pick(row) ** 2, 0) / rows.length)
    return {
      withCart: rms((row) => row.withDepthErr),
      withoutCart: rms((row) => row.withoutDepthErr),
      withLandmark: rms((row) => row.withDepthLandmark),
      withoutLandmark: rms((row) => row.withoutDepthLandmark),
    }
  }

  private record(): void {
    const shown = this.estimate()
    const pose = { x: shown.x, y: shown.y, theta: shown.theta }
    const cov = { xx: shown.pxx, xy: shown.pxy, yy: shown.pyy }
    const ex = this.truth.x - pose.x
    const ey = this.truth.y - pose.y
    const det = cov.xx * cov.yy - cov.xy * cov.xy
    const nees =
      det > 1e-9 ? (ex * (cov.yy * ex - cov.xy * ey) + ey * (-cov.xy * ex + cov.xx * ey)) / det : 0
    const headErr = wrapPi(this.truth.theta - pose.theta)
    const barePose = this.bare.pose()
    const mitPose = this.mit.pose()
    const mapPose = this.config.acoustic.mitigation ? mitPose : barePose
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
      bareErr: Math.hypot(this.truth.x - barePose.x, this.truth.y - barePose.y),
      mitErr: Math.hypot(this.truth.x - mitPose.x, this.truth.y - mitPose.y),
      landmarkErr: this.slam ? this.slam.observedLandmarkError() : 0,
      mapErr: Math.hypot(this.truth.x - mapPose.x, this.truth.y - mapPose.y),
      slam: this.slam !== null,
      withDepthErr: Math.hypot(ex, ey),
      withoutDepthErr: this.slamPlain
        ? Math.hypot(this.truth.x - this.slamPlain.pose().x, this.truth.y - this.slamPlain.pose().y)
        : Math.hypot(ex, ey),
      withDepthLandmark: this.slam ? this.slam.observedLandmarkError() : 0,
      withoutDepthLandmark: this.slamPlain ? this.slamPlain.observedLandmarkError() : this.slam ? this.slam.observedLandmarkError() : 0,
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

  acousticReport(): { mitRmse: number; bareRmse: number; tp: number; fp: number; tn: number; fn: number } {
    const rows = this.history.filter((row) => row.t > 0.5)
    const rms = (pick: (row: Sample) => number) => {
      if (rows.length === 0) return 0
      let acc = 0
      for (const row of rows) acc += pick(row) ** 2
      return Math.sqrt(acc / rows.length)
    }
    return {
      mitRmse: rms((row) => row.mitErr),
      bareRmse: rms((row) => row.bareErr),
      ...this.acousticScore,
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
