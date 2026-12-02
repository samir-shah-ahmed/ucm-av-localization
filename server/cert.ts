import { createRequire } from 'node:module'
import { existsSync, mkdirSync, readFileSync, writeFileSync } from 'node:fs'
import { networkInterfaces } from 'node:os'
import { join } from 'node:path'

const require = createRequire(import.meta.url)
const selfsigned = require('selfsigned') as {
  generate: (
    attrs: { name: string; value: string }[],
    opts: Record<string, unknown>,
  ) => { private: string; cert: string }
}

export function lanIPv4(): string[] {
  const out: string[] = []
  for (const list of Object.values(networkInterfaces())) {
    for (const net of list ?? []) {
      const family = net.family as string | number
      if ((family === 'IPv4' || family === 4) && !net.internal) out.push(net.address)
    }
  }
  return out
}

/** Self-signed cert covering localhost and the current LAN addresses. */
export function ensureCert(dir: string): { key: string; cert: string; ips: string[] } {
  const ips = lanIPv4()
  const certPath = join(dir, 'cert.pem')
  const keyPath = join(dir, 'key.pem')
  const metaPath = join(dir, 'meta.json')
  if (existsSync(certPath) && existsSync(keyPath) && existsSync(metaPath)) {
    const meta = JSON.parse(readFileSync(metaPath, 'utf8')) as { ips?: string[] }
    const known = meta.ips ?? []
    if (ips.every((ip) => known.includes(ip))) {
      return { key: readFileSync(keyPath, 'utf8'), cert: readFileSync(certPath, 'utf8'), ips }
    }
  }
  const altNames: { type: number; value?: string; ip?: string }[] = [
    { type: 2, value: 'localhost' },
    { type: 7, ip: '127.0.0.1' },
    ...ips.map((ip) => ({ type: 7, ip })),
  ]
  const pems = selfsigned.generate([{ name: 'commonName', value: 'bobcat-fix.local' }], {
    days: 365,
    keySize: 2048,
    algorithm: 'sha256',
    extensions: [
      { name: 'basicConstraints', cA: false },
      { name: 'keyUsage', digitalSignature: true, keyEncipherment: true },
      { name: 'extKeyUsage', serverAuth: true },
      { name: 'subjectAltName', altNames },
    ],
  })
  mkdirSync(dir, { recursive: true })
  writeFileSync(keyPath, pems.private)
  writeFileSync(certPath, pems.cert)
  writeFileSync(metaPath, JSON.stringify({ ips, created: new Date().toISOString() }, null, 2))
  return { key: pems.private, cert: pems.cert, ips }
}
