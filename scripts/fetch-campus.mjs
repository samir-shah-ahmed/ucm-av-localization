/**
 * Refresh the bundled UC Merced map snapshot from OpenStreetMap.
 *
 * Usage: node scripts/fetch-campus.mjs
 *
 * The campus extent is the OSM way for the university (way/170555864),
 * padded by ~80 m so edge roads and lots are included. Output is a
 * GeoJSON FeatureCollection in WGS84. The app projects it to a local
 * east-north frame at runtime.
 *
 * © OpenStreetMap contributors — https://www.openstreetmap.org/copyright (ODbL)
 */

import { writeFileSync, mkdirSync } from 'node:fs'
import { dirname, join } from 'node:path'
import { fileURLToPath } from 'node:url'

const ROOT = join(dirname(fileURLToPath(import.meta.url)), '..')
const OUT = join(ROOT, 'data', 'ucm-campus.geojson')

const MIRRORS = (
  process.env.OVERPASS_URL
    ? [process.env.OVERPASS_URL]
    : [
        'https://maps.mail.ru/osm/tools/overpass/api/interpreter',
        'https://overpass-api.de/api/interpreter',
        'https://overpass.kumi.systems/api/interpreter',
      ]
)
const CAMPUS_WAY = 170555864
/** Bounds of OSM way/170555864, verified 2026-12-02. Used if the lookup query is rate-limited. */
const KNOWN_BOUNDS = { minlat: 37.3590554, minlon: -120.43216, maxlat: 37.3712675, maxlon: -120.4129987 }

/** ~80 m of padding around the university way, in degrees at this latitude. */
const PAD_LAT = 80 / 111320
const PAD_LON = 80 / (111320 * Math.cos((37.366 * Math.PI) / 180))

async function sleep(ms) {
  await new Promise((resolve) => setTimeout(resolve, ms))
}

async function overpass(query) {
  let lastError = 'no mirrors attempted'
  for (const endpoint of MIRRORS) {
    for (let attempt = 1; attempt <= 2; attempt++) {
      try {
        const res = await fetch(endpoint, {
          method: 'POST',
          headers: {
            'Content-Type': 'application/x-www-form-urlencoded; charset=UTF-8',
            'User-Agent': 'BobcatFix/0.1 (UC Merced campus localization research; educational)',
            Accept: 'application/json',
          },
          body: new URLSearchParams({ data: query }),
          signal: AbortSignal.timeout(90_000),
        })
        if (res.ok) {
          console.log('  ok', endpoint)
          return res.json()
        }
        const text = await res.text()
        lastError = `${endpoint} ${res.status}: ${text.slice(0, 180).replaceAll('\n', ' ')}`
        console.warn(`  ${lastError} (attempt ${attempt})`)
      } catch (err) {
        lastError = `${endpoint} ${err instanceof Error ? err.message : String(err)}`
        console.warn(`  ${lastError} (attempt ${attempt})`)
      }
      await sleep(2000 * attempt)
    }
  }
  throw new Error(lastError)
}

function ringFromGeometry(geometry) {
  if (!geometry || geometry.length < 3) return null
  const ring = geometry.map((p) => [round6(p.lon), round6(p.lat)])
  const first = ring[0]
  const last = ring[ring.length - 1]
  if (first[0] !== last[0] || first[1] !== last[1]) ring.push([first[0], first[1]])
  return ring.length >= 4 ? ring : null
}

function round6(n) {
  return Math.round(n * 1e6) / 1e6
}

function wayLine(el) {
  if (!el.geometry || el.geometry.length < 2) return null
  return el.geometry.map((p) => [round6(p.lon), round6(p.lat)])
}

function isClosed(coords) {
  if (coords.length < 4) return false
  const a = coords[0]
  const b = coords[coords.length - 1]
  return a[0] === b[0] && a[1] === b[1]
}

function feature(id, layer, properties, geometry) {
  return {
    type: 'Feature',
    id,
    properties: { layer, ...properties },
    geometry,
  }
}

function relationPolygons(el) {
  const outers = []
  const inners = []
  for (const member of el.members ?? []) {
    if (member.type !== 'way' || !member.geometry) continue
    const ring = ringFromGeometry(member.geometry)
    if (!ring) continue
    if (member.role === 'inner') inners.push(ring)
    else outers.push(ring)
  }
  if (outers.length === 0) return []
  // One polygon per outer ring. Assign an inner ring to the first outer that contains its first vertex.
  const polygons = outers.map((outer) => ({ outer, holes: [] }))
  for (const hole of inners) {
    const [lon, lat] = hole[0]
    const host = polygons.find((p) => pointInRing(lon, lat, p.outer))
    if (host) host.holes.push(hole)
  }
  return polygons.map((p) => [p.outer, ...p.holes])
}

function pointInRing(lon, lat, ring) {
  let inside = false
  for (let i = 0, j = ring.length - 1; i < ring.length; j = i++) {
    const [xi, yi] = ring[i]
    const [xj, yj] = ring[j]
    const intersect = yi > lat !== yj > lat && lon < ((xj - xi) * (lat - yi)) / (yj - yi + 0.0) + xi
    if (intersect) inside = !inside
  }
  return inside
}

function baseProps(el) {
  const tags = el.tags ?? {}
  const props = {
    osmId: `${el.type}/${el.id}`,
    name: tags.name ?? tags['name:en'] ?? null,
  }
  for (const key of ['building', 'highway', 'amenity', 'service', 'footway', 'surface', 'natural', 'waterway', 'height', 'building:levels']) {
    if (tags[key]) props[key] = tags[key]
  }
  if (tags.area) props.area = tags.area
  if (tags.ref) props.ref = tags.ref
  return props
}

console.log('Looking up campus way', CAMPUS_WAY)
let campusBounds = KNOWN_BOUNDS
let campusTags = { name: 'University of California, Merced' }
let campusGeometry = null
try {
  const campus = await overpass(`[out:json][timeout:60];way(${CAMPUS_WAY});out geom;`)
  const way = campus.elements?.find((el) => el.type === 'way' && el.id === CAMPUS_WAY)
  if (way?.bounds) {
    campusBounds = way.bounds
    campusTags = way.tags ?? campusTags
    campusGeometry = way.geometry ?? null
  }
} catch (err) {
  console.warn('Campus way lookup failed, using verified bounds.', err instanceof Error ? err.message : err)
}
const south = campusBounds.minlat - PAD_LAT
const west = campusBounds.minlon - PAD_LON
const north = campusBounds.maxlat + PAD_LAT
const east = campusBounds.maxlon + PAD_LON
const bbox = `${south},${west},${north},${east}`
console.log('Campus bounds', campusBounds)
console.log('Query bbox', bbox)

const tileBoxes = []
const tiles = 2
const dLat = (north - south) / tiles
const dLon = (east - west) / tiles
for (let i = 0; i < tiles; i++) {
  for (let j = 0; j < tiles; j++) {
    const s = south + i * dLat
    const w = west + j * dLon
    tileBoxes.push(`${s},${w},${s + dLat},${w + dLon}`)
  }
}
const raw = { elements: [], osm3s: { timestamp_osm_base: null } }
const seen = new Set()
for (const [index, box] of tileBoxes.entries()) {
  const queries = [
    ['buildings', `[out:json][timeout:50];(way["building"](${box});relation["building"](${box}););out geom;`],
    ['roads', `[out:json][timeout:50];way["highway"](${box});out geom;`],
    ['parking', `[out:json][timeout:40];(way["amenity"="parking"](${box});relation["amenity"="parking"](${box}););out geom;`],
    ['water', `[out:json][timeout:30];(way["natural"="water"](${box});way["waterway"](${box}););out geom;`],
  ]
  for (const [label, query] of queries) {
    console.log(`Tile ${index + 1}/${tileBoxes.length}`, label)
    const part = await overpass(query)
    for (const el of part.elements ?? []) {
      const key = `${el.type}/${el.id}`
      if (seen.has(key)) continue
      seen.add(key)
      raw.elements.push(el)
    }
    raw.osm3s.timestamp_osm_base = part.osm3s?.timestamp_osm_base ?? raw.osm3s.timestamp_osm_base
  }
}
if (campusGeometry) {
  raw.elements.push({
    type: 'way',
    id: CAMPUS_WAY,
    tags: campusTags,
    geometry: campusGeometry,
  })
}
const features = []

for (const el of raw.elements ?? []) {
  const tags = el.tags ?? {}
  const props = baseProps(el)

  if (el.type === 'way' && el.id === CAMPUS_WAY) {
    const ring = ringFromGeometry(el.geometry)
    if (ring) {
      features.push(
        feature(`campus/${el.id}`, 'campus', props, { type: 'Polygon', coordinates: [ring] }),
      )
    }
    continue
  }

  if (tags.building) {
    if (el.type === 'way') {
      const ring = ringFromGeometry(el.geometry)
      if (ring) {
        features.push(
          feature(`building/${el.id}`, 'building', props, { type: 'Polygon', coordinates: [ring] }),
        )
      }
    } else if (el.type === 'relation') {
      for (const [index, coordinates] of relationPolygons(el).entries()) {
        features.push(
          feature(`building/${el.id}/${index}`, 'building', props, { type: 'Polygon', coordinates }),
        )
      }
    }
    continue
  }

  if (tags.amenity === 'parking') {
    if (el.type === 'way') {
      const line = wayLine(el)
      if (!line) continue
      if (isClosed(line)) {
        features.push(
          feature(`parking/${el.id}`, 'parking', props, { type: 'Polygon', coordinates: [line] }),
        )
      } else {
        features.push(feature(`parking/${el.id}`, 'parking', props, { type: 'LineString', coordinates: line }))
      }
    } else if (el.type === 'relation') {
      for (const [index, coordinates] of relationPolygons(el).entries()) {
        features.push(
          feature(`parking/${el.id}/${index}`, 'parking', props, { type: 'Polygon', coordinates }),
        )
      }
    }
    continue
  }

  if (tags.natural === 'water' || tags.waterway) {
    const line = wayLine(el)
    if (!line) continue
    const layer = 'water'
    if (isClosed(line) && tags.natural === 'water') {
      features.push(feature(`water/${el.id}`, layer, props, { type: 'Polygon', coordinates: [line] }))
    } else {
      features.push(feature(`water/${el.id}`, layer, props, { type: 'LineString', coordinates: line }))
    }
    continue
  }

  if (tags.highway && el.type === 'way') {
    const line = wayLine(el)
    if (!line) continue
    const area = tags.area === 'yes' && isClosed(line)
    if (area) {
      features.push(feature(`road/${el.id}`, 'road', props, { type: 'Polygon', coordinates: [line] }))
    } else {
      features.push(feature(`road/${el.id}`, 'road', props, { type: 'LineString', coordinates: line }))
    }
  }
}

const collection = {
  type: 'FeatureCollection',
  name: 'UC Merced campus',
  metadata: {
    source: 'OpenStreetMap',
    license: 'Open Database License (ODbL) 1.0',
    copyright: '© OpenStreetMap contributors',
    credit: 'https://www.openstreetmap.org/copyright',
    campusWay: `way/${CAMPUS_WAY}`,
    campusName: campusTags.name ?? 'University of California, Merced',
    fetchedAt: new Date().toISOString(),
    overpass: MIRRORS[0],
    osmTimestamp: raw.osm3s?.timestamp_osm_base ?? null,
    bbox: { south, west, north, east },
    origin: {
      lat: 37.366,
      lon: -120.424,
      frame: 'local ENU meters, x east, y north, equirectangular about this origin',
    },
  },
  features,
}

mkdirSync(dirname(OUT), { recursive: true })
writeFileSync(OUT, JSON.stringify(collection))

const counts = {}
for (const f of features) counts[f.properties.layer] = (counts[f.properties.layer] ?? 0) + 1
const named = features.filter((f) => f.properties.layer === 'building' && f.properties.name).length
console.log('Wrote', OUT)
console.log('Features', features.length, counts)
console.log('Named buildings', named)
