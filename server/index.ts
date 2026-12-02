import { createReadStream, existsSync, statSync } from 'node:fs'
import http from 'node:http'
import https from 'node:https'
import type { IncomingMessage, ServerResponse } from 'node:http'
import { extname, join, normalize } from 'node:path'
import { fileURLToPath } from 'node:url'
import { ensureCert, lanIPv4 } from './cert.ts'
import { attachSignal } from './hub.ts'

const root = fileURLToPath(new URL('..', import.meta.url))
const prod = process.argv.includes('--prod')
const httpsPort = Number(process.env.PORT ?? 8443)
const httpPort = Number(process.env.HTTP_PORT ?? 8091)

const MIME: Record<string, string> = {
  '.html': 'text/html; charset=utf-8',
  '.js': 'text/javascript; charset=utf-8',
  '.css': 'text/css; charset=utf-8',
  '.json': 'application/json',
  '.svg': 'image/svg+xml',
  '.png': 'image/png',
  '.ico': 'image/x-icon',
  '.woff2': 'font/woff2',
  '.pem': 'application/x-pem-file',
  '.geojson': 'application/geo+json',
}

function listen(server: http.Server | https.Server, port: number, host: string): Promise<void> {
  return new Promise((resolve, reject) => {
    server.once('error', reject)
    server.listen(port, host, () => resolve())
  })
}

function sendCert(res: ServerResponse, cert: string): void {
  res.setHeader('Content-Type', 'application/x-pem-file')
  res.setHeader('Content-Disposition', 'attachment; filename="bobcat-fix.pem"')
  res.end(cert)
}

function staticHandler(dist: string, cert: string) {
  return (req: IncomingMessage, res: ServerResponse) => {
    const url = new URL(req.url ?? '/', 'http://localhost')
    if (url.pathname === '/cert.pem') {
      sendCert(res, cert)
      return
    }
    const rel = normalize(decodeURIComponent(url.pathname)).replace(/^(\.\.[/\\])+/, '')
    let file = join(dist, rel)
    if (!file.startsWith(dist)) {
      res.statusCode = 403
      res.end('forbidden')
      return
    }
    if (!existsSync(file) || statSync(file).isDirectory()) file = join(dist, 'index.html')
    if (!existsSync(file)) {
      res.statusCode = 404
      res.end('Build the app first: npm run build')
      return
    }
    res.setHeader('Content-Type', MIME[extname(file)] ?? 'application/octet-stream')
    createReadStream(file).pipe(res)
  }
}

const { key, cert, ips } = ensureCert(join(root, 'certs'))
const httpsServer = https.createServer({ key, cert })
const httpServer = http.createServer()

let requestHandler: (req: IncomingMessage, res: ServerResponse) => void

if (prod) {
  requestHandler = staticHandler(join(root, 'dist'), cert)
} else {
  const { createServer } = await import('vite')
  const vite = await createServer({
    root,
    configFile: join(root, 'vite.config.ts'),
    server: {
      middlewareMode: true,
      // The laptop page is HTTP. Attach Vite's socket there so the dev client connects.
      hmr: { server: httpServer },
    },
    appType: 'spa',
  })
  requestHandler = (req, res) => {
    const url = new URL(req.url ?? '/', 'http://localhost')
    if (url.pathname === '/cert.pem') {
      sendCert(res, cert)
      return
    }
    vite.middlewares(req, res, () => {
      res.statusCode = 404
      res.end('not found')
    })
  }
}

httpsServer.on('request', requestHandler)
httpServer.on('request', requestHandler)
attachSignal(httpsServer)
attachSignal(httpServer)

await listen(httpsServer, httpsPort, '0.0.0.0')
await listen(httpServer, httpPort, '127.0.0.1')

const shown = ips.length > 0 ? ips : lanIPv4()
console.log('')
console.log('Bobcat Fix is up')
console.log(`  laptop, simulation (HTTP):  http://127.0.0.1:${httpPort}`)
console.log(`  laptop, live audio (HTTPS): https://localhost:${httpsPort}`)
for (const ip of shown) console.log(`  phone on this Wi-Fi:        https://${ip}:${httpsPort}`)
console.log('  certificate download:       /cert.pem')
console.log('  signaling socket:           /signal')
console.log('')
