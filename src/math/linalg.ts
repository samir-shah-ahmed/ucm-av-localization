export type Vec = number[]
export type Mat = number[][]

export function zeros(n: number): Vec {
  return Array.from({ length: n }, () => 0)
}

export function eye(n: number): Mat {
  const m = mat(n, n)
  for (let i = 0; i < n; i++) m[i]![i] = 1
  return m
}

export function mat(rows: number, cols: number, fill = 0): Mat {
  return Array.from({ length: rows }, () => Array.from({ length: cols }, () => fill))
}

export function cloneVec(v: Vec): Vec {
  return v.slice()
}

export function cloneMat(a: Mat): Mat {
  return a.map((row) => row.slice())
}

export function matVec(a: Mat, x: Vec): Vec {
  return a.map((row) => {
    let s = 0
    for (let j = 0; j < row.length; j++) s += row[j]! * x[j]!
    return s
  })
}

export function matMul(a: Mat, b: Mat): Mat {
  const rows = a.length
  const cols = b[0]?.length ?? 0
  const inner = b.length
  const out = mat(rows, cols)
  for (let i = 0; i < rows; i++) {
    for (let k = 0; k < inner; k++) {
      const aik = a[i]![k]!
      if (aik === 0) continue
      for (let j = 0; j < cols; j++) out[i]![j]! += aik * b[k]![j]!
    }
  }
  return out
}

export function transpose(a: Mat): Mat {
  const rows = a.length
  const cols = a[0]?.length ?? 0
  const out = mat(cols, rows)
  for (let i = 0; i < rows; i++) {
    for (let j = 0; j < cols; j++) out[j]![i] = a[i]![j]!
  }
  return out
}

export function addMat(a: Mat, b: Mat): Mat {
  return a.map((row, i) => row.map((v, j) => v + b[i]![j]!))
}

export function scaleMat(a: Mat, s: number): Mat {
  return a.map((row) => row.map((v) => v * s))
}

export function outer(a: Vec, b: Vec): Mat {
  return a.map((ai) => b.map((bj) => ai * bj))
}

/** Invert a square matrix with partial-pivot Gauss-Jordan. Throws if singular. */
export function invert(a: Mat): Mat {
  const n = a.length
  const m = a.map((row, i) => {
    const ext = row.slice()
    for (let j = 0; j < n; j++) ext.push(i === j ? 1 : 0)
    return ext
  })
  for (let col = 0; col < n; col++) {
    let pivot = col
    let best = Math.abs(m[col]![col]!)
    for (let r = col + 1; r < n; r++) {
      const v = Math.abs(m[r]![col]!)
      if (v > best) {
        best = v
        pivot = r
      }
    }
    if (best < 1e-14) throw new Error('singular matrix')
    if (pivot !== col) {
      const tmp = m[col]!
      m[col] = m[pivot]!
      m[pivot] = tmp
    }
    const div = m[col]![col]!
    for (let j = col; j < 2 * n; j++) m[col]![j]! /= div
    for (let r = 0; r < n; r++) {
      if (r === col) continue
      const f = m[r]![col]!
      if (f === 0) continue
      for (let j = col; j < 2 * n; j++) m[r]![j]! -= f * m[col]![j]!
    }
  }
  return m.map((row) => row.slice(n))
}

export function symmetrize(a: Mat): Mat {
  const n = a.length
  const out = cloneMat(a)
  for (let i = 0; i < n; i++) {
    for (let j = i + 1; j < n; j++) {
      const s = 0.5 * (out[i]![j]! + out[j]![i]!)
      out[i]![j] = s
      out[j]![i] = s
    }
    if (out[i]![i]! < 1e-12) out[i]![i] = 1e-12
  }
  return out
}

/** Position covariance ellipse at nSigma. angle is radians, x-axis CCW. */
export function covEllipse(
  pxx: number,
  pxy: number,
  pyy: number,
  nSigma = 2,
): { rx: number; ry: number; angle: number } {
  const tr = pxx + pyy
  const det = pxx * pyy - pxy * pxy
  const disc = Math.sqrt(Math.max(0, (tr * tr) / 4 - det))
  const l1 = Math.max(tr / 2 + disc, 1e-9)
  const l2 = Math.max(tr / 2 - disc, 1e-9)
  return {
    rx: nSigma * Math.sqrt(l1),
    ry: nSigma * Math.sqrt(l2),
    angle: 0.5 * Math.atan2(2 * pxy, pxx - pyy),
  }
}
