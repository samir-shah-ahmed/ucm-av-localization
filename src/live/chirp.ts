import { fft, nextPow2 } from '../math/fft.ts'

export interface ChirpSpec {
  id: string
  f0: number
  f1: number
  /** Seconds. */
  duration: number
  sampleRate: number
  amplitude?: number
}

export interface Detection {
  /** Fractional sample index of the template start. */
  index: number
  /** Seconds from the start of `received`. */
  time: number
  /** |peak| / RMS of the correlation away from the peak. */
  snr: number
  peak: number
}

/** Vehicle up-chirp and station down-chirps sit in different bands so a filter bank can tell them apart. */
export function vehicleChirp(sampleRate: number, ultrasonic: boolean): ChirpSpec {
  if (ultrasonic) {
    return { id: 'vehicle-us', f0: 17500, f1: 20500, duration: 0.04, sampleRate, amplitude: 0.8 }
  }
  return { id: 'vehicle', f0: 3200, f1: 5000, duration: 0.06, sampleRate, amplitude: 0.85 }
}

export function stationChirp(sampleRate: number, slot: number, ultrasonic: boolean): ChirpSpec {
  const k = ((slot % 6) + 6) % 6
  if (ultrasonic) {
    return {
      id: `station-us-${k}`,
      f0: 16800 + k * 250,
      f1: 14800 + k * 250,
      duration: 0.035,
      sampleRate,
      amplitude: 0.8,
    }
  }
  const f1 = 5600 + k * 350
  return { id: `station-${k}`, f0: f1 + 1800, f1, duration: 0.05, sampleRate, amplitude: 0.85 }
}

/** Linear chirp with a short raised-cosine fade so the speaker is not asked for a click. */
export function synthesizeChirp(spec: ChirpSpec): Float32Array {
  const n = Math.max(8, Math.round(spec.duration * spec.sampleRate))
  const y = new Float32Array(n)
  const amp = spec.amplitude ?? 0.8
  const rate = (spec.f1 - spec.f0) / spec.duration
  const fade = Math.max(2, Math.floor(n * 0.08))
  for (let i = 0; i < n; i++) {
    const t = i / spec.sampleRate
    let w = 1
    if (i < fade) w = 0.5 - 0.5 * Math.cos((Math.PI * i) / fade)
    else if (i > n - 1 - fade) w = 0.5 - 0.5 * Math.cos((Math.PI * (n - 1 - i)) / fade)
    const phase = 2 * Math.PI * (spec.f0 * t + 0.5 * rate * t * t)
    y[i] = amp * Math.sin(phase) * w
  }
  return y
}

/**
 * Sliding dot product corr[d] = Σ received[d+i] · template[i].
 * The peak index is the sample where the template starts in `received`.
 */
export function correlate(received: Float32Array, template: Float32Array): Float32Array {
  const n = nextPow2(received.length + template.length)
  const reA = new Float64Array(n)
  const imA = new Float64Array(n)
  const reB = new Float64Array(n)
  const imB = new Float64Array(n)
  for (let i = 0; i < received.length; i++) reA[i] = received[i]!
  for (let i = 0; i < template.length; i++) reB[i] = template[i]!
  fft(reA, imA, false)
  fft(reB, imB, false)
  for (let i = 0; i < n; i++) {
    const a = reA[i]!
    const b = imA[i]!
    const c = reB[i]!
    const d = -imB[i]!
    reA[i] = a * c - b * d
    imA[i] = a * d + b * c
  }
  fft(reA, imA, true)
  const out = new Float32Array(received.length)
  const limit = Math.max(1, received.length - template.length + 1)
  for (let i = 0; i < limit; i++) out[i] = reA[i]!
  return out
}

export function listChirpPeaks(
  received: Float32Array,
  template: Float32Array,
  sampleRate: number,
  minSnr = 6,
): Detection[] {
  if (received.length < template.length || sampleRate <= 0) return []
  const corr = correlate(received, template)
  const limit = received.length - template.length + 1
  let bestI = 0
  let best = 0
  for (let i = 0; i < limit; i++) {
    const v = Math.abs(corr[i]!)
    if (v > best) {
      best = v
      bestI = i
    }
  }
  const floor = sidelobeRms(corr, limit, bestI, 32)
  if (floor < 1e-12) return []
  const peaks: Detection[] = []
  for (let i = 1; i < limit - 1; i++) {
    const v = Math.abs(corr[i]!)
    if (v < Math.abs(corr[i - 1]!) || v < Math.abs(corr[i + 1]!)) continue
    const snr = v / floor
    if (snr < minSnr) continue
    const index = subsamplePeak(corr, i, limit)
    const sign = corr[i]! >= 0 ? 1 : -1
    peaks.push({ index, time: index / sampleRate, snr, peak: sign * v })
  }
  peaks.sort((a, b) => a.time - b.time)
  const kept: Detection[] = []
  for (const peak of peaks) {
    if (kept.some((other) => Math.abs(other.index - peak.index) < 24)) {
      const prev = kept[kept.length - 1]!
      if (Math.abs(peak.peak) > Math.abs(prev.peak)) kept[kept.length - 1] = peak
      continue
    }
    kept.push(peak)
  }
  return kept
}

function sidelobeRms(corr: Float32Array, limit: number, center: number, guard: number): number {
  let energy = 0
  let count = 0
  for (let i = 0; i < limit; i++) {
    if (Math.abs(i - center) <= guard) continue
    energy += corr[i]! * corr[i]!
    count++
  }
  return Math.sqrt(energy / Math.max(count, 1))
}

export function detectChirp(
  received: Float32Array,
  template: Float32Array,
  sampleRate: number,
  minSnr = 6,
): Detection | null {
  if (received.length < template.length || sampleRate <= 0) return null
  const corr = correlate(received, template)
  const limit = received.length - template.length + 1
  let bestI = 0
  let best = 0
  for (let i = 0; i < limit; i++) {
    const v = Math.abs(corr[i]!)
    if (v > best) {
      best = v
      bestI = i
    }
  }
  if (best === 0) return null
  const rms = sidelobeRms(corr, limit, bestI, 32)
  const snr = rms > 1e-12 ? best / rms : 0
  if (snr < minSnr) return null
  const index = subsamplePeak(corr, bestI, limit)
  const sign = corr[bestI]! >= 0 ? 1 : -1
  return { index, time: index / sampleRate, snr, peak: sign * best }
}

function subsamplePeak(corr: Float32Array, i: number, limit: number): number {
  if (i <= 0 || i >= limit - 1) return i
  const a = Math.abs(corr[i - 1]!)
  const b = Math.abs(corr[i]!)
  const c = Math.abs(corr[i + 1]!)
  const denom = a - 2 * b + c
  if (Math.abs(denom) < 1e-12) return i
  const delta = 0.5 * (a - c) / denom
  return i + Math.max(-0.6, Math.min(0.6, delta))
}

/**
 * Build a noisy buffer with the template starting at `delaySeconds` and run the matched filter.
 * Fractional delays are placed with linear interpolation. This is the digital loopback path.
 */
export function detectDelayedChirp(
  spec: ChirpSpec,
  delaySeconds: number,
  opts?: { noise?: number; rng?: () => number; minSnr?: number },
): Detection | null {
  const template = synthesizeChirp(spec)
  const delaySamples = Math.max(0, delaySeconds * spec.sampleRate)
  const i0 = Math.floor(delaySamples)
  const frac = delaySamples - i0
  const length = i0 + template.length + 64
  const rec = new Float32Array(length)
  const noise = opts?.noise ?? 0
  const rng = opts?.rng ?? Math.random
  if (noise > 0) {
    for (let i = 0; i < length; i++) {
      const u = Math.max(rng(), 1e-12)
      const v = rng()
      rec[i] = noise * Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * v)
    }
  }
  for (let i = 0; i < template.length; i++) {
    const pos = i + frac
    const j = Math.floor(pos)
    const f = pos - j
    const at = i0 + j
    if (at >= 0 && at < length) rec[at]! += template[i]! * (1 - f)
    if (at + 1 >= 0 && at + 1 < length) rec[at + 1]! += template[i]! * f
  }
  return detectChirp(rec, template, spec.sampleRate, opts?.minSnr ?? 6)
}
