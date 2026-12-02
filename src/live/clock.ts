export interface NtpSample {
  /** Client send, client clock. */
  t1: number
  /** Server receive, server clock. */
  t2: number
  /** Server send, server clock. */
  t3: number
  /** Client receive, client clock. */
  t4: number
}

/**
 * NTP offset. `offset` is added to the client clock to estimate the server clock:
 * server ≈ client + offset. Symmetric delay is assumed.
 */
export function ntpOffset(sample: NtpSample): { offset: number; rtt: number } {
  const rtt = sample.t4 - sample.t1 - (sample.t3 - sample.t2)
  const offset = (sample.t2 - sample.t1 + (sample.t3 - sample.t4)) / 2
  return { offset, rtt }
}

export interface ClockEstimate {
  offset: number
  rtt: number
  /** Half the spread of the low-delay samples, and at least half the best RTT. */
  uncertainty: number
  samples: number
}

/** Keeps a short window and prefers the samples with the smallest round trip. */
export class OffsetFilter {
  private readonly window: { offset: number; rtt: number }[] = []

  push(sample: NtpSample): void {
    const est = ntpOffset(sample)
    if (!Number.isFinite(est.offset) || !Number.isFinite(est.rtt) || est.rtt < 0) return
    this.window.push(est)
    if (this.window.length > 15) this.window.shift()
  }

  estimate(): ClockEstimate | null {
    if (this.window.length === 0) return null
    const minRtt = Math.min(...this.window.map((s) => s.rtt))
    const slack = Math.max(0.004, minRtt * 0.75)
    const kept = this.window.filter((s) => s.rtt <= minRtt + slack)
    const offsets = kept.map((s) => s.offset).sort((a, b) => a - b)
    const mid = offsets[offsets.length >> 1] ?? 0
    const spread = (offsets[offsets.length - 1] ?? mid) - (offsets[0] ?? mid)
    return {
      offset: mid,
      rtt: minRtt,
      uncertainty: Math.max(spread / 2, minRtt / 2),
      samples: this.window.length,
    }
  }

  reset(): void {
    this.window.length = 0
  }
}

/**
 * Two-way acoustic range. Times may be on different clocks.
 * Only the two local intervals are used, so a constant clock offset cancels.
 * `tBTx - tBRx` is the station's turnaround. Result is meters.
 */
export function twoWayRange(args: {
  tATx: number
  tARx: number
  tBRx: number
  tBTx: number
  speed: number
}): number {
  const rtt = args.tARx - args.tATx - (args.tBTx - args.tBRx)
  return (args.speed * rtt) / 2
}

/** One-way range once both timestamps are on the same clock. */
export function oneWayRange(tTx: number, tRx: number, speed: number): number {
  return speed * (tRx - tTx)
}
