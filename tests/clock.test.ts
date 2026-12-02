import { describe, expect, it } from 'vitest'
import { ntpOffset, OffsetFilter } from '../src/live/clock.ts'

describe('NTP offset', () => {
  it('recovers a constant offset when the path delay is symmetric', () => {
    const offset = -0.037
    const delay = 0.004
    const t1 = 10
    const t2 = t1 + delay + offset
    const t3 = t2 + 0.0002
    const t4 = t3 + delay - offset
    const est = ntpOffset({ t1, t2, t3, t4 })
    expect(est.offset).toBeCloseTo(offset, 8)
    expect(est.rtt).toBeCloseTo(2 * delay, 8)
  })

  it('prefers the low-delay samples', () => {
    const filter = new OffsetFilter()
    filter.push({ t1: 0, t2: 1.01, t3: 1.02, t4: 0.2 })
    filter.push({ t1: 1, t2: 2.002, t3: 2.003, t4: 1.006 })
    const est = filter.estimate()
    expect(est).not.toBeNull()
    expect(Math.abs(est!.offset - 1)).toBeLessThan(0.02)
    expect(est!.rtt).toBeLessThan(0.02)
  })
})
