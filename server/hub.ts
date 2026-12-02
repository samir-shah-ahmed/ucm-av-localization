import type { Server } from 'node:http'
import { WebSocketServer, type WebSocket } from 'ws'

interface Peer {
  id: string
  name: string
  role: 'vehicle' | 'station'
  x: number | null
  y: number | null
}

/**
 * Device-to-device relay. NTP pings are answered with the server clock;
 * every other JSON message is broadcast with a `from` id.
 * The path is `/signal` so it can share an HTTPS server with Vite's HMR socket.
 */
export function attachSignal(server: Server): WebSocketServer {
  const wss = new WebSocketServer({ server, path: '/signal' })
  const peers = new Map<WebSocket, Peer>()
  let seq = 1

  const send = (ws: WebSocket, msg: unknown) => {
    if (ws.readyState === ws.OPEN) ws.send(JSON.stringify(msg))
  }
  const broadcast = (msg: unknown, except?: WebSocket) => {
    for (const client of peers.keys()) {
      if (client !== except) send(client, msg)
    }
  }

  wss.on('connection', (ws) => {
    const peer: Peer = { id: `p${seq++}`, name: 'device', role: 'station', x: null, y: null }
    peers.set(ws, peer)

    ws.on('message', (data) => {
      let msg: Record<string, unknown>
      try {
        msg = JSON.parse(String(data)) as Record<string, unknown>
      } catch {
        return
      }
      if (msg.t === 'hello') {
        peer.name = String(msg.name ?? 'device').slice(0, 40)
        peer.role = msg.role === 'vehicle' ? 'vehicle' : 'station'
        send(ws, { t: 'welcome', id: peer.id, peers: [...peers.values()] })
        broadcast({ t: 'peer', peer }, ws)
        return
      }
      if (msg.t === 'ntp') {
        const t2 = performance.now() / 1000
        const t3 = performance.now() / 1000
        send(ws, { t: 'ntp', id: msg.id, t1: msg.t1, t2, t3 })
        return
      }
      if (msg.t === 'place') {
        const x = Number(msg.x)
        const y = Number(msg.y)
        if (Number.isFinite(x) && Number.isFinite(y)) {
          peer.x = x
          peer.y = y
        }
      }
      broadcast({ ...msg, from: peer.id }, ws)
    })

    ws.on('close', () => {
      peers.delete(ws)
      broadcast({ t: 'bye', id: peer.id })
    })
  })

  return wss
}
