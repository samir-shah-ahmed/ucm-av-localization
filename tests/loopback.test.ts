import https from 'node:https'
import type { AddressInfo } from 'node:net'
import { afterAll, describe, expect, it } from 'vitest'
import { WebSocket } from 'ws'
import { speedOfSound } from '../src/math/enu.ts'
import { detectDelayedChirp, vehicleChirp } from '../src/live/chirp.ts'
import { attachSignal } from '../server/hub.ts'
import { ensureCert } from '../server/cert.ts'
import { mkdtempSync } from 'node:fs'
import { tmpdir } from 'node:os'
import { join } from 'node:path'

const pem = ensureCert(join(mkdtempSync(join(tmpdir(), 'bobcat-')), 'certs'))
const server = https.createServer({ key: pem.key, cert: pem.cert })
attachSignal(server)

function connect(port: number): Promise<WebSocket> {
  return new Promise((resolve, reject) => {
    const ws = new WebSocket(`wss://127.0.0.1:${port}/signal`, { rejectUnauthorized: false })
    ws.on('open', () => resolve(ws))
    ws.on('error', reject)
  })
}

describe('two-socket digital loopback', () => {
  let port = 0

  afterAll(async () => {
    await new Promise<void>((resolve) => server.close(() => resolve()))
  })

  it('recovers a virtual range between two clients', async () => {
    await new Promise<void>((resolve) => server.listen(0, '127.0.0.1', () => resolve()))
    port = (server.address() as AddressInfo).port
    const vehicle = await connect(port)
    const station = await connect(port)
    const wait = (ws: WebSocket, pred: (msg: Record<string, unknown>) => boolean) =>
      new Promise<Record<string, unknown>>((resolve) => {
        const on = (raw: unknown) => {
          const msg = JSON.parse(String(raw)) as Record<string, unknown>
          if (pred(msg)) {
            ws.off('message', on)
            resolve(msg)
          }
        }
        ws.on('message', on)
      })

    vehicle.send(JSON.stringify({ t: 'hello', name: 'cart', role: 'vehicle' }))
    station.send(JSON.stringify({ t: 'hello', name: 'library', role: 'station' }))
    const welcome = await wait(station, (msg) => msg.t === 'welcome')
    expect(welcome.id).toBeTruthy()

    const c = speedOfSound(20)
    const range = 14
    const spec = vehicleChirp(48000, false)
    station.on('message', (raw) => {
      const msg = JSON.parse(String(raw)) as Record<string, unknown>
      if (msg.t !== 'chirp' || !msg.digital) return
      const det = detectDelayedChirp(spec, Number(msg.delaySeconds), { noise: 0.02 })
      if (!det) return
      station.send(
        JSON.stringify({
          t: 'range',
          id: 'r1',
          stationId: welcome.id,
          rangeM: c * det.time,
          method: 'digital',
          snr: det.snr,
        }),
      )
    })

    const ranged = wait(vehicle, (msg) => msg.t === 'range')
    vehicle.send(
      JSON.stringify({
        t: 'chirp',
        id: 'c1',
        spec,
        tTxServer: 1,
        digital: true,
        delaySeconds: range / c,
      }),
    )
    const msg = await ranged
    expect(Math.abs(Number(msg.rangeM) - range)).toBeLessThan(0.05)
    expect(Number(msg.snr)).toBeGreaterThan(6)
    vehicle.close()
    station.close()
  })
})
