import { describe, expect, it } from 'vitest'
import { speedOfSound } from '../src/math/enu.ts'
import { mulberry32 } from '../src/math/rng.ts'
import { fft } from '../src/math/fft.ts'
import { correlate, detectChirp, detectDelayedChirp, stationChirp, synthesizeChirp, vehicleChirp } from '../src/live/chirp.ts'
import { oneWayRange, twoWayRange } from '../src/live/clock.ts'

describe('chirp matched filter', () => {
  it('round-trips a short FFT', () => {
    const re = new Float64Array([1, 2, 3, 4])
    const im = new Float64Array(4)
    const original = re.slice()
    fft(re, im, false)
    fft(re, im, true)
    for (let i = 0; i < 4; i++) expect(re[i]!).toBeCloseTo(original[i]!, 8)
  })

  it('finds an integer delay to a fraction of a sample', () => {
    const spec = vehicleChirp(48000, false)
    const template = synthesizeChirp(spec)
    const delay = 180
    const received = new Float32Array(delay + template.length + 32)
    received.set(template, delay)
    const det = detectChirp(received, template, spec.sampleRate, 6)
    expect(det).not.toBeNull()
    expect(Math.abs(det!.index - delay)).toBeLessThan(0.35)
  })

  it('recovers range from a noisy fractional delay', () => {
    const spec = vehicleChirp(48000, false)
    const c = speedOfSound(20)
    const rng = mulberry32(11)
    for (const range of [5, 12.4, 21]) {
      const det = detectDelayedChirp(spec, range / c, { noise: 0.05, rng })
      expect(det).not.toBeNull()
      expect(Math.abs(det!.time * c - range)).toBeLessThan(0.05)
    }
  })

  it('does not lock onto the wrong sweep', () => {
    const rate = 48000
    const vehicle = synthesizeChirp(vehicleChirp(rate, false))
    const station = synthesizeChirp(stationChirp(rate, 0, false))
    const received = new Float32Array(vehicle.length + 64)
    received.set(vehicle, 20)
    const wrong = correlate(received, station)
    const right = correlate(received, vehicle)
    let wrongPeak = 0
    let rightPeak = 0
    for (let i = 0; i < wrong.length; i++) wrongPeak = Math.max(wrongPeak, Math.abs(wrong[i]!))
    for (let i = 0; i < right.length; i++) rightPeak = Math.max(rightPeak, Math.abs(right[i]!))
    expect(rightPeak).toBeGreaterThan(wrongPeak * 4)
  })
})

describe('ranging clocks', () => {
  it('two-way range cancels a clock offset and the turnaround', () => {
    const c = speedOfSound(18)
    const range = 12.5
    const tof = range / c
    const offset = 4.2
    const turnaround = 0.08
    const tATx = 100
    const tBRx = tATx + tof + offset
    const tBTx = tBRx + turnaround
    const tARx = tATx + turnaround + 2 * tof
    const got = twoWayRange({ tATx, tARx, tBRx, tBTx, speed: c })
    expect(got).toBeCloseTo(range, 6)
  })

  it('one-way range is just c times the synced interval', () => {
    const c = 343
    expect(oneWayRange(10, 10.02, c)).toBeCloseTo(c * 0.02, 8)
  })
})
