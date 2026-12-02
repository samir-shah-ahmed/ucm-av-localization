/** Wrap radians into (-π, π]. */
export function wrapPi(angle: number): number {
  const tau = Math.PI * 2
  let x = (angle + Math.PI) % tau
  if (x < 0) x += tau
  return x - Math.PI
}

export function deg(rad: number): number {
  return (rad * 180) / Math.PI
}

export function rad(degrees: number): number {
  return (degrees * Math.PI) / 180
}
