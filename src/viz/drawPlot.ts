import type { Sample } from '../sim/simulator.ts'

export function drawPlot(ctx: CanvasRenderingContext2D, width: number, height: number, samples: Sample[]): void {
  ctx.clearRect(0, 0, width, height)
  ctx.fillStyle = '#14120e'
  ctx.fillRect(0, 0, width, height)
  const padL = 42
  const padR = 12
  const padT = 16
  const padB = 22
  const plotW = Math.max(10, width - padL - padR)
  const plotH = Math.max(10, height - padT - padB)
  ctx.strokeStyle = 'rgba(243, 234, 214, 0.12)'
  ctx.lineWidth = 1
  for (let i = 0; i <= 4; i++) {
    const y = padT + (plotH * i) / 4
    ctx.beginPath()
    ctx.moveTo(padL, y)
    ctx.lineTo(width - padR, y)
    ctx.stroke()
  }
  if (samples.length < 2) {
    ctx.fillStyle = '#a39886'
    ctx.font = '12px "IBM Plex Sans", sans-serif'
    ctx.fillText('Position error appears as the cart moves.', padL, padT + 18)
    return
  }
  const t0 = samples[0]!.t
  const t1 = samples[samples.length - 1]!.t
  const span = Math.max(0.5, t1 - t0)
  const slam = samples.some((s) => s.slam)
  let maxE = 0.5
  for (const s of samples) {
    maxE = Math.max(maxE, s.posErr)
    if (slam) maxE = Math.max(maxE, s.landmarkErr, s.mapErr)
  }
  maxE = niceCeil(maxE)
  const xOf = (t: number) => padL + ((t - t0) / span) * plotW
  const yOf = (e: number) => padT + (1 - e / maxE) * plotH
  const stroke = (pick: (s: Sample) => number, color: string, widthPx: number) => {
    ctx.strokeStyle = color
    ctx.lineWidth = widthPx
    ctx.beginPath()
    samples.forEach((s, i) => {
      const x = xOf(s.t)
      const y = yOf(pick(s))
      if (i === 0) ctx.moveTo(x, y)
      else ctx.lineTo(x, y)
    })
    ctx.stroke()
  }

  if (slam) stroke((s) => s.mapErr, 'rgba(167, 196, 214, 0.85)', 1.2)
  stroke((s) => s.posErr, '#e25b2a', 1.6)
  if (slam) stroke((s) => s.landmarkErr, '#e2b340', 1.5)

  ctx.fillStyle = '#a39886'
  ctx.font = '11px "IBM Plex Mono", ui-monospace, monospace'
  ctx.fillText(`${maxE.toFixed(maxE >= 10 ? 0 : 1)} m`, 4, padT + 8)
  ctx.fillText('0', 18, padT + plotH)
  ctx.fillText(`${span.toFixed(0)} s`, width - padR - 28, height - 6)
  ctx.fillStyle = '#e25b2a'
  ctx.fillText(slam ? 'cart' : 'position error', padL, height - 6)
  if (slam) {
    ctx.fillStyle = '#e2b340'
    ctx.fillText('landmarks', padL + 36, height - 6)
    ctx.fillStyle = '#a7c4d6'
    ctx.fillText('known map', padL + 108, height - 6)
  }
}

function niceCeil(v: number): number {
  const pow = 10 ** Math.floor(Math.log10(Math.max(v, 1e-6)))
  const n = v / pow
  const step = n <= 1 ? 1 : n <= 2 ? 2 : n <= 5 ? 5 : 10
  return step * pow
}
