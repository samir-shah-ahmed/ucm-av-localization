import { speedOfSound } from '../math/enu.ts'
import { Ekf } from '../fusion/ekf.ts'
import { CB, headingMeas, rangeMeas, TH, X, Y } from '../fusion/meas.ts'
import { mulberry32 } from '../math/rng.ts'
import { wrapPi } from '../math/angles.ts'
import { OffsetFilter, type NtpSample } from './clock.ts'
import { detectDelayedChirp, listChirpPeaks, synthesizeChirp, vehicleChirp, type ChirpSpec, type Detection } from './chirp.ts'
import { innovationGate, pickFirstArrival, predictedRange } from '../sensors/mitigate.ts'
import { decodeWav, downloadBlob, encodeWav, type WavMeta } from './wav.ts'
import { parseRealSenseMessage, type RealSenseFrame } from './realsense.ts'

export type DeviceRole = 'vehicle' | 'station'

export interface LivePeer {
  id: string
  name: string
  role: DeviceRole
  x: number | null
  y: number | null
}

export interface RangeReading {
  id: string
  stationId: string
  rangeM: number
  method: 'digital' | 'oneway' | 'twr'
  snr: number
  t: number
  accepted: boolean
}

export interface LiveSnapshot {
  connected: boolean
  selfId: string | null
  role: DeviceRole
  name: string
  peers: LivePeer[]
  clock: { offset: number; rtt: number; uncertainty: number } | null
  ranges: RangeReading[]
  audio: 'off' | 'live' | 'error'
  audioError: string | null
  motion: 'off' | 'live' | 'denied' | 'missing'
  est: { x: number; y: number; theta: number; v: number; pxx: number; pxy: number; pyy: number } | null
  selfTest: string | null
  digital: boolean
  virtualRange: number
  ranging: boolean
  mitigation: boolean
  place: { x: number; y: number } | null
  realsense: RealSenseFrame | null
}

type MotionEventLike = { requestPermission?: () => Promise<string> }

/**
 * One browser tab: a vehicle or a ground station.
 * Digital loopback runs the matched filter on a delayed copy of the chirp.
 * Acoustic mode plays and records real audio when the browser allows it.
 */
export class LiveSession {
  snapshot: LiveSnapshot
  private ws: WebSocket | null = null
  private readonly clock = new OffsetFilter()
  private ekf: Ekf | null = null
  private audioCtx: AudioContext | null = null
  private ranges: RangeReading[] = []
  private ntpTimer = 0
  private chirpTimer = 0
  private imuTimer = 0
  private yawRate = 0
  private accel = 0
  private heading: number | null = null
  private roll = new Float32Array(96000)
  private rollCount = 0
  private rollT0 = 0
  private lastCapture: { samples: Float32Array; sampleRate: number; spec: ChirpSpec } | null = null
  private readonly onMotion: (ev: DeviceMotionEvent) => void
  private readonly onOrient: (ev: DeviceOrientationEvent) => void
  private readonly emit: (snap: LiveSnapshot) => void

  constructor(emit: (snap: LiveSnapshot) => void) {
    this.emit = emit
    this.snapshot = {
      connected: false,
      selfId: null,
      role: 'station',
      name: defaultName(),
      peers: [],
      clock: null,
      ranges: [],
      audio: 'off',
      audioError: null,
      motion: 'off',
      est: null,
      selfTest: null,
      digital: true,
      virtualRange: 12,
      ranging: false,
      mitigation: true,
      place: null,
      realsense: null,
    }
    this.onMotion = (ev) => {
      const rate = ev.rotationRate?.alpha
      if (rate != null) this.yawRate = (rate * Math.PI) / 180
      const ax = ev.acceleration?.x
      if (ax != null) this.accel = ax
    }
    this.onOrient = (ev) => {
      const webkit = (ev as DeviceOrientationEvent & { webkitCompassHeading?: number }).webkitCompassHeading
      if (webkit != null) this.heading = wrapPi((Math.PI / 180) * (90 - webkit))
      else if (ev.absolute && ev.alpha != null) this.heading = wrapPi((Math.PI / 180) * (90 - ev.alpha))
    }
  }

  connect(): void {
    if (this.ws && this.ws.readyState <= WebSocket.OPEN) return
    const proto = location.protocol === 'https:' ? 'wss:' : 'ws:'
    const ws = new WebSocket(`${proto}//${location.host}/signal`)
    this.ws = ws
    ws.onopen = () => {
      this.send({ t: 'hello', name: this.snapshot.name, role: this.snapshot.role })
      this.ntpTimer = window.setInterval(() => this.ping(), 1000)
      this.ping()
    }
    ws.onclose = () => {
      this.snapshot = { ...this.snapshot, connected: false }
      this.publish()
    }
    ws.onmessage = (ev) => this.onMessage(String(ev.data))
  }

  disconnect(): void {
    window.clearInterval(this.ntpTimer)
    window.clearInterval(this.chirpTimer)
    window.clearInterval(this.imuTimer)
    this.ws?.close()
    this.ws = null
    this.snapshot = { ...this.snapshot, connected: false, ranging: false }
    this.publish()
  }

  setRole(role: DeviceRole): void {
    this.snapshot = { ...this.snapshot, role }
    this.send({ t: 'hello', name: this.snapshot.name, role })
    this.publish()
  }

  setName(name: string): void {
    this.snapshot = { ...this.snapshot, name }
    this.send({ t: 'hello', name, role: this.snapshot.role })
    this.publish()
  }

  setDigital(digital: boolean, virtualRange: number): void {
    this.snapshot = { ...this.snapshot, digital, virtualRange }
    this.publish()
  }

  place(x: number, y: number): void {
    const peers = this.snapshot.peers.map((p) => (p.id === this.snapshot.selfId ? { ...p, x, y } : p))
    this.snapshot = { ...this.snapshot, place: { x, y }, peers }
    this.send({ t: 'place', x, y })
    this.publish()
  }

  initPose(x: number, y: number, theta = 0): void {
    this.ekf = new Ekf([x, y, theta, 0, 0, 0], [25, 25, 0.4, 1, 0.01, 25])
    this.pushEst()
    this.send({ t: 'init', x, y, theta, v: 0 })
  }

  async enableMotion(): Promise<void> {
    const motion = DeviceMotionEvent as unknown as MotionEventLike
    const orient = DeviceOrientationEvent as unknown as MotionEventLike
    try {
      if (motion.requestPermission) {
        const result = await motion.requestPermission()
        if (result !== 'granted') {
          this.snapshot = { ...this.snapshot, motion: 'denied' }
          this.publish()
          return
        }
      }
      if (orient.requestPermission) await orient.requestPermission()
    } catch {
      this.snapshot = { ...this.snapshot, motion: 'denied' }
      this.publish()
      return
    }
    if (!('DeviceMotionEvent' in window)) {
      this.snapshot = { ...this.snapshot, motion: 'missing' }
      this.publish()
      return
    }
    window.addEventListener('devicemotion', this.onMotion)
    window.addEventListener('deviceorientation', this.onOrient)
    this.snapshot = { ...this.snapshot, motion: 'live' }
    this.imuTimer = window.setInterval(() => this.flushImu(), 100)
    this.publish()
  }

  async enableAudio(): Promise<void> {
    try {
      const Ctx = window.AudioContext || (window as unknown as { webkitAudioContext?: typeof AudioContext }).webkitAudioContext
      if (!Ctx) throw new Error('This browser has no AudioContext')
      const ctx = new Ctx()
      await ctx.resume()
      await ctx.audioWorklet.addModule('/capture-processor.js')
      const stream = await navigator.mediaDevices.getUserMedia({
        audio: { echoCancellation: false, noiseSuppression: false, autoGainControl: false },
        video: false,
      })
      const source = ctx.createMediaStreamSource(stream)
      const node = new AudioWorkletNode(ctx, 'capture-processor')
      node.port.onmessage = (event: MessageEvent<Float32Array>) => this.pushAudio(event.data)
      source.connect(node)
      this.audioCtx = ctx
      this.snapshot = { ...this.snapshot, audio: 'live', audioError: null }
    } catch (err) {
      this.snapshot = {
        ...this.snapshot,
        audio: 'error',
        audioError: err instanceof Error ? err.message : 'Microphone was blocked',
      }
    }
    this.publish()
  }

  async playChirp(): Promise<void> {
    if (!this.audioCtx) return
    const spec = vehicleChirp(this.audioCtx.sampleRate, false)
    const samples = synthesizeChirp(spec)
    const buffer = this.audioCtx.createBuffer(1, samples.length, spec.sampleRate)
    buffer.copyToChannel(new Float32Array(samples), 0)
    const node = this.audioCtx.createBufferSource()
    node.buffer = buffer
    node.connect(this.audioCtx.destination)
    const tTxServer = this.serverNow()
    node.start()
    this.send({
      t: 'chirp',
      id: `c${Date.now()}`,
      spec,
      tTxServer,
      digital: false,
    })
  }

  setMitigation(on: boolean): void {
    this.snapshot = { ...this.snapshot, mitigation: on }
    this.publish()
  }

  saveLastCapture(): void {
    if (!this.lastCapture) {
      this.snapshot = { ...this.snapshot, selfTest: 'No chirp has been captured yet.' }
      this.publish()
      return
    }
    const { samples, sampleRate, spec } = this.lastCapture
    const meta: WavMeta = {
      sampleRate,
      role: this.snapshot.role,
      note: 'Bobcat Fix chirp capture',
      chirpId: spec.id,
      f0: spec.f0,
      f1: spec.f1,
      duration: spec.duration,
      savedAt: new Date().toISOString(),
    }
    const stamp = meta.savedAt.replace(/[:.]/g, '-')
    downloadBlob(encodeWav(samples, sampleRate), `chirp-${stamp}.wav`)
    downloadBlob(new Blob([JSON.stringify(meta, null, 2)], { type: 'application/json' }), `chirp-${stamp}.json`)
  }

  async replayFile(file: File): Promise<void> {
    const decoded = decodeWav(await file.arrayBuffer())
    const spec = vehicleChirp(decoded.sampleRate, false)
    const peaks = listChirpPeaks(decoded.samples, synthesizeChirp(spec), decoded.sampleRate, 4)
    const chosen = this.pickPeak(peaks)
    const c = speedOfSound(20)
    this.snapshot = {
      ...this.snapshot,
      selfTest: chosen
        ? `Replay peak at ${(chosen.time * c).toFixed(2)} m, SNR ${chosen.snr.toFixed(1)}, ${this.snapshot.mitigation ? 'first arrival' : 'loudest peak'}`
        : 'Replay found no chirp peak.',
    }
    this.publish()
  }

  setRanging(on: boolean): void {
    window.clearInterval(this.chirpTimer)
    this.snapshot = { ...this.snapshot, ranging: on }
    if (on && this.snapshot.role === 'vehicle') {
      this.chirpTimer = window.setInterval(() => void this.emitChirp(), 1000)
      void this.emitChirp()
    }
    this.publish()
  }

  runSelfTest(): void {
    const spec = vehicleChirp(48000, false)
    const c = speedOfSound(20)
    const rng = mulberry32(3)
    let worst = 0
    for (const range of [4, 9, 15, 24]) {
      const det = detectDelayedChirp(spec, range / c, { noise: 0.04, rng })
      if (!det) {
        this.snapshot = { ...this.snapshot, selfTest: `No peak at ${range} m` }
        this.publish()
        return
      }
      worst = Math.max(worst, Math.abs(det.time * c - range))
    }
    const ok = worst < 0.08
    this.snapshot = {
      ...this.snapshot,
      selfTest: ok
        ? `Matched filter recovered 4 ranges within ${worst.toFixed(3)} m`
        : `Error ${worst.toFixed(2)} m is larger than expected`,
    }
    this.publish()
  }

  dispose(): void {
    this.disconnect()
    window.removeEventListener('devicemotion', this.onMotion)
    window.removeEventListener('deviceorientation', this.onOrient)
    void this.audioCtx?.close()
  }

  private async emitChirp(): Promise<void> {
    const c = speedOfSound(20)
    const spec = vehicleChirp(this.audioCtx?.sampleRate ?? 48000, false)
    const delaySeconds = this.snapshot.virtualRange / c
    if (!this.snapshot.digital && this.audioCtx) await this.playChirp()
    this.send({
      t: 'chirp',
      id: `c${Math.random().toString(36).slice(2, 8)}`,
      spec,
      tTxServer: this.serverNow(),
      digital: this.snapshot.digital,
      delaySeconds,
    })
  }

  private onMessage(raw: string): void {
    const msg = JSON.parse(raw) as Record<string, unknown>
    if (msg.t === 'realsense') {
      const frame = parseRealSenseMessage(msg)
      if (frame) {
        this.snapshot = { ...this.snapshot, realsense: frame }
        this.publish()
      }
      return
    }
    if (msg.t === 'welcome') {
      this.snapshot = {
        ...this.snapshot,
        connected: true,
        selfId: String(msg.id),
        peers: (msg.peers as LivePeer[]) ?? [],
      }
      this.publish()
      return
    }
    if (msg.t === 'peer') {
      const peer = msg.peer as LivePeer
      const peers = this.snapshot.peers.filter((p) => p.id !== peer.id)
      this.snapshot = { ...this.snapshot, peers: [...peers, peer], connected: true }
      this.publish()
      return
    }
    if (msg.t === 'bye') {
      this.snapshot = { ...this.snapshot, peers: this.snapshot.peers.filter((p) => p.id !== msg.id) }
      this.publish()
      return
    }
    if (msg.t === 'ntp') {
      const sample: NtpSample = {
        t1: Number(msg.t1),
        t2: Number(msg.t2),
        t3: Number(msg.t3),
        t4: performance.now() / 1000,
      }
      this.clock.push(sample)
      const est = this.clock.estimate()
      if (est) this.snapshot = { ...this.snapshot, clock: est }
      this.publish()
      return
    }
    if (msg.t === 'place' && typeof msg.from === 'string') {
      const peers = this.snapshot.peers.map((p) =>
        p.id === msg.from ? { ...p, x: Number(msg.x), y: Number(msg.y) } : p,
      )
      this.snapshot = { ...this.snapshot, peers }
      this.publish()
      return
    }
    if (msg.t === 'init') {
      this.ekf = new Ekf([Number(msg.x), Number(msg.y), Number(msg.theta), Number(msg.v) || 0, 0, 0], [25, 25, 0.4, 1, 0.01, 25])
      this.pushEst()
      return
    }
    if (msg.t === 'imu') {
      this.predictFromImu(Number(msg.dt) || 0.1, Number(msg.yawRate) || 0, Number(msg.accel) || 0, msg.heading)
      return
    }
    if (msg.t === 'chirp' && msg.from !== this.snapshot.selfId) {
      if (msg.digital) this.answerDigital(msg)
      else this.answerLive(msg)
      return
    }
    if (msg.t === 'range') {
      this.noteRange(msg)
    }
  }

  private answerDigital(msg: Record<string, unknown>): void {
    const spec = msg.spec as ChirpSpec
    const delay = Number(msg.delaySeconds)
    if (!spec || !Number.isFinite(delay)) return
    const det = detectDelayedChirp(spec, delay, { noise: 0.03 })
    if (!det) return
    const chosen = this.snapshot.mitigation ? det : det
    const c = speedOfSound(20)
    const rangeM = c * chosen.time
    const stationId = this.snapshot.selfId ?? 'local'
    this.lastCapture = {
      samples: synthesizeChirp(spec),
      sampleRate: spec.sampleRate,
      spec,
    }
    this.send({
      t: 'range',
      id: `r${Date.now()}`,
      stationId,
      rangeM,
      method: 'digital',
      snr: det.snr,
      at: this.serverNow(),
    })
    this.noteRange({ stationId, rangeM, method: 'digital', snr: det.snr, id: `local-${Date.now()}` })
  }

  private noteRange(msg: Record<string, unknown>): void {
    const reading: RangeReading = {
      id: String(msg.id ?? `r${Date.now()}`),
      stationId: String(msg.stationId ?? ''),
      rangeM: Number(msg.rangeM),
      method: (msg.method as RangeReading['method']) ?? 'digital',
      snr: Number(msg.snr) || 0,
      t: performance.now() / 1000,
      accepted: true,
    }
    if (!Number.isFinite(reading.rangeM)) return
    reading.accepted = this.gateRange(reading.stationId, reading.rangeM)
    this.ranges = [reading, ...this.ranges].slice(0, 8)
    this.snapshot = { ...this.snapshot, ranges: this.ranges }
    if (reading.accepted) this.fuseRange(reading)
    this.publish()
  }

  private fuseRange(reading: RangeReading): void {
    if (!this.ekf) return
    const peer =
      this.snapshot.peers.find((p) => p.id === reading.stationId) ??
      (this.snapshot.selfId === reading.stationId && this.snapshot.place
        ? { id: reading.stationId, name: this.snapshot.name, role: this.snapshot.role, ...this.snapshot.place }
        : null)
    if (!peer || peer.x == null || peer.y == null) return
    const pred = rangeMeas(this.ekf.x[X]!, this.ekf.x[Y]!, peer.x, peer.y, this.ekf.x[CB]!)
    this.ekf.update(reading.rangeM, pred.h, pred.H, 0.35 ** 2)
    this.pushEst()
  }

  private flushImu(): void {
    const dt = 0.1
    this.predictFromImu(dt, this.yawRate, this.accel, this.heading)
    this.send({ t: 'imu', dt, yawRate: this.yawRate, accel: this.accel, heading: this.heading, tLocal: performance.now() / 1000 })
  }

  private predictFromImu(dt: number, yawRate: number, accel: number, heading: unknown): void {
    if (!this.ekf || !(dt > 0)) return
    this.ekf.predict({
      dt,
      yawRate,
      accel,
      sigmaSpeed: 0.35,
      sigmaYaw: 0.03,
      sigmaAccel: 0.4,
      sigmaBiasWalk: 0.002,
      sigmaClockWalk: 0.05,
    })
    if (typeof heading === 'number' && Number.isFinite(heading)) {
      const h = headingMeas(this.ekf.x[TH]!)
      const std = (12 * Math.PI) / 180
      this.ekf.update(heading, h.h, h.H, std * std, { angle: true, gate: 16 })
    }
    this.pushEst()
  }

  private pushEst(): void {
    if (!this.ekf) return
    const pose = this.ekf.pose()
    const cov = this.ekf.positionCov()
    this.snapshot = {
      ...this.snapshot,
      est: { x: pose.x, y: pose.y, theta: pose.theta, v: pose.v, pxx: cov.xx, pxy: cov.xy, pyy: cov.yy },
    }
    this.publish()
  }

  private ping(): void {
    this.send({ t: 'ntp', id: `n${Date.now()}`, t1: performance.now() / 1000 })
  }

  private serverNow(): number {
    return performance.now() / 1000 + (this.snapshot.clock?.offset ?? 0)
  }

  private send(msg: unknown): void {
    if (this.ws?.readyState === WebSocket.OPEN) this.ws.send(JSON.stringify(msg))
  }

  private publish(): void {
    this.emit(this.snapshot)
  }

  private pushAudio(chunk: Float32Array): void {
    if (this.rollCount === 0) this.rollT0 = performance.now() / 1000
    for (let i = 0; i < chunk.length; i++) {
      this.roll[this.rollCount % this.roll.length] = chunk[i]!
      this.rollCount++
    }
  }

  private answerLive(msg: Record<string, unknown>): void {
    const spec = msg.spec as ChirpSpec
    const tTx = Number(msg.tTxServer)
    const sampleRate = this.audioCtx?.sampleRate ?? spec?.sampleRate ?? 48000
    window.setTimeout(() => {
      if (!spec) return
      const taken = this.copyRecent(sampleRate, 0.75)
      this.lastCapture = { samples: taken.samples, sampleRate, spec }
      const peaks = listChirpPeaks(taken.samples, synthesizeChirp({ ...spec, sampleRate }), sampleRate, 4)
      const chosen = this.pickPeak(peaks)
      if (!chosen) return
      const tRx = taken.t0 + chosen.time + (this.snapshot.clock?.offset ?? 0)
      const rangeM = speedOfSound(20) * (tRx - tTx)
      const stationId = this.snapshot.selfId ?? 'local'
      this.send({ t: 'range', id: `r${Date.now()}`, stationId, rangeM, method: 'oneway', snr: chosen.snr, at: this.serverNow() })
      this.noteRange({ stationId, rangeM, method: 'oneway', snr: chosen.snr, id: `live-${Date.now()}` })
    }, 300)
  }

  private copyRecent(sampleRate: number, seconds: number): { samples: Float32Array; t0: number } {
    const n = Math.min(this.roll.length, Math.round(seconds * sampleRate), this.rollCount)
    const samples = new Float32Array(Math.max(n, 1))
    const start = this.rollCount - n
    for (let i = 0; i < n; i++) samples[i] = this.roll[(start + i) % this.roll.length]!
    const t0 = (this.rollT0 || performance.now() / 1000) + start / sampleRate
    return { samples, t0 }
  }

  private pickPeak(peaks: Detection[]): Detection | null {
    if (peaks.length === 0) return null
    if (!this.snapshot.mitigation) {
      return peaks.reduce((best, peak) => (Math.abs(peak.peak) > Math.abs(best.peak) ? peak : best))
    }
    const first = pickFirstArrival(
      peaks.map((peak) => ({
        range: peak.time,
        amplitude: Math.abs(peak.peak),
        angle: 0,
        kind: 'direct' as const,
        points: [],
        order: 0,
      })),
    )
    return peaks.find((peak) => peak.time === first?.range) ?? peaks[0]!
  }

  private gateRange(stationId: string, rangeM: number): boolean {
    if (!this.snapshot.mitigation || !this.ekf || !(rangeM > 0) || rangeM > 80) return rangeM > 0 && rangeM < 80
    const station =
      this.snapshot.peers.find((peer) => peer.id === stationId) ??
      (this.snapshot.selfId === stationId ? this.snapshot.place : null)
    if (!station || station.x == null || station.y == null) return true
    const cov = this.ekf.positionCov()
    const prior = predictedRange(this.ekf.x[X]!, this.ekf.x[Y]!, station.x, station.y, cov.xx, cov.xy, cov.yy)
    return innovationGate(rangeM, prior.range + this.ekf.x[CB]!, prior.variance).accept
  }
}

function defaultName(): string {
  return `cart-${Math.random().toString(36).slice(2, 6)}`
}
