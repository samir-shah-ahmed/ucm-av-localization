import * as THREE from 'three'
import { OrbitControls } from 'three/addons/controls/OrbitControls.js'
import type { Campus } from '../world/campus.ts'
import type { Vec2 } from '../world/geom.ts'
import type { LandmarkDraw, RadarBlip, SimRay } from '../sim/simulator.ts'
import { frustumCorners } from '../sensors/depth.ts'
import { bodyToWorld } from '../live/realsense.ts'
import {
  acousticRole,
  buildingHeightAt,
  displayHeight,
  ellipsoidFrame,
  lidarPointCloud,
  liftRay,
  roadHalfWidth,
  roadRibbon,
  summarizeCampus,
  type CampusBuild,
} from './sceneBuild.ts'

export type CameraMode = 'chase' | 'orbit' | 'top'

export interface SenseFrame {
  truth: { x: number; y: number; theta: number } | null
  est: { x: number; y: number; theta: number; pxx: number; pxy: number; pyy: number } | null
  trails: { truth: Vec2[]; est: Vec2[] }
  lidar: Vec2[]
  rays: SimRay[]
  radar: RadarBlip[]
  landmarks: LandmarkDraw[]
  sources: { id: string; name: string; x: number; y: number }[]
  showLidar: boolean
  showRadar: boolean
  showAcoustic: boolean
  showDepth: boolean
  depth: { x: number; y: number; z: number }[]
}

const MAX_LIDAR = 5000
const MAX_TUBES = 160
const MAX_RADAR = 8
const MAX_ELLIPSOIDS = 16

/**
 * Sensing view of the campus. Buildings use the OSM height already stored on
 * each footprint. The animation loop only renders; `sync` pushes the latest
 * cart, cloud, rays, and covariances.
 */
export class CampusScene {
  private readonly renderer: THREE.WebGLRenderer
  private readonly scene = new THREE.Scene()
  private readonly camera: THREE.PerspectiveCamera
  private readonly controls: OrbitControls
  private readonly truthCart: THREE.Group
  private readonly ghostCart: THREE.Group
  private readonly lidarPoints: THREE.Points
  private readonly lidarPos: Float32Array
  private readonly lidarCol: Float32Array
  private readonly depthPoints: THREE.Points
  private readonly depthPos: Float32Array
  private readonly depthCol: Float32Array
  private readonly frustum: THREE.LineSegments
  private readonly tubes: THREE.Mesh[]
  private readonly tubeGeo: THREE.CylinderGeometry
  private readonly directMat: THREE.MeshStandardMaterial
  private readonly echoKeptMat: THREE.MeshStandardMaterial
  private readonly echoDropMat: THREE.MeshStandardMaterial
  private readonly radarGroup: THREE.Group
  private readonly radarLine: THREE.LineSegments
  private readonly ellipsoids: THREE.Mesh[]
  private readonly sphere: THREE.SphereGeometry
  private readonly trailTruth: THREE.Line
  private readonly trailEst: THREE.Line
  private readonly sourceMarks: THREE.Mesh[]
  private readonly sourceGeo: THREE.SphereGeometry
  private cameraMode: CameraMode = 'chase'
  private follow: { x: number; y: number; theta: number } | null = null
  private disposed = false

  constructor(canvas: HTMLCanvasElement, campus: Campus) {
    this.renderer = new THREE.WebGLRenderer({ canvas, antialias: true })
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2))
    this.scene.background = new THREE.Color('#1a2820')
    this.scene.fog = new THREE.Fog('#1a2820', 220, 1100)
    const cx = (campus.bounds.minX + campus.bounds.maxX) / 2
    const cz = (campus.bounds.minY + campus.bounds.maxY) / 2
    this.camera = new THREE.PerspectiveCamera(48, 1, 0.4, 4000)
    this.camera.position.set(cx - 40, 28, cz + 40)
    this.controls = new OrbitControls(this.camera, canvas)
    this.controls.target.set(cx, 1, cz)
    this.controls.enableDamping = true
    this.controls.maxPolarAngle = Math.PI / 2.02
    this.controls.enabled = false
    this.scene.add(new THREE.HemisphereLight('#d7e6f4', '#6a5434', 1.2))
    const sun = new THREE.DirectionalLight('#ffe0b0', 1.55)
    sun.position.set(120, 180, 60)
    this.scene.add(sun)
    this.scene.add(new THREE.AmbientLight('#f3ead6', 0.18))

    addCampusStatic(this.scene, campus)

    this.truthCart = makeCart(false)
    this.ghostCart = makeCart(true)
    this.scene.add(this.truthCart, this.ghostCart)

    this.lidarPos = new Float32Array(MAX_LIDAR * 3)
    this.lidarCol = new Float32Array(MAX_LIDAR * 3)
    const lidarGeo = new THREE.BufferGeometry()
    lidarGeo.setAttribute('position', new THREE.BufferAttribute(this.lidarPos, 3))
    lidarGeo.setAttribute('color', new THREE.BufferAttribute(this.lidarCol, 3))
    lidarGeo.setDrawRange(0, 0)
    this.lidarPoints = new THREE.Points(
      lidarGeo,
      new THREE.PointsMaterial({ size: 0.42, vertexColors: true, sizeAttenuation: true }),
    )
    this.lidarPoints.frustumCulled = false
    this.scene.add(this.lidarPoints)

    this.depthPos = new Float32Array(800 * 3)
    this.depthCol = new Float32Array(800 * 3)
    const depthGeo = new THREE.BufferGeometry()
    depthGeo.setAttribute('position', new THREE.BufferAttribute(this.depthPos, 3))
    depthGeo.setAttribute('color', new THREE.BufferAttribute(this.depthCol, 3))
    depthGeo.setDrawRange(0, 0)
    this.depthPoints = new THREE.Points(
      depthGeo,
      new THREE.PointsMaterial({ size: 0.28, vertexColors: true, sizeAttenuation: true }),
    )
    this.depthPoints.frustumCulled = false
    this.scene.add(this.depthPoints)
    const frustumGeo = new THREE.BufferGeometry()
    frustumGeo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(16 * 3), 3))
    frustumGeo.setDrawRange(0, 0)
    this.frustum = new THREE.LineSegments(frustumGeo, new THREE.LineBasicMaterial({ color: '#9fd0ff' }))
    this.frustum.frustumCulled = false
    this.scene.add(this.frustum)

    this.tubeGeo = new THREE.CylinderGeometry(0.07, 0.07, 1, 5)
    this.directMat = new THREE.MeshStandardMaterial({ color: '#7ec8e8', emissive: '#1a4a5a', roughness: 0.45 })
    this.echoKeptMat = new THREE.MeshStandardMaterial({ color: '#b060c8', emissive: '#401848', roughness: 0.45 })
    this.echoDropMat = new THREE.MeshStandardMaterial({ color: '#ff4dff', emissive: '#6a1060', roughness: 0.4 })
    this.tubes = []
    for (let i = 0; i < MAX_TUBES; i++) {
      const mesh = new THREE.Mesh(this.tubeGeo, this.directMat)
      mesh.visible = false
      mesh.frustumCulled = false
      this.scene.add(mesh)
      this.tubes.push(mesh)
    }

    this.radarGroup = new THREE.Group()
    const cone = new THREE.ConeGeometry(0.45, 1, 8)
    const dot = new THREE.SphereGeometry(0.38, 8, 8)
    for (let i = 0; i < MAX_RADAR; i++) {
      const group = new THREE.Group()
      group.add(new THREE.Mesh(cone, new THREE.MeshStandardMaterial({ color: '#ffb020', emissive: '#6a3a08' })))
      group.add(new THREE.Mesh(dot, new THREE.MeshStandardMaterial({ color: '#ff7a3a', emissive: '#5a2010' })))
      group.visible = false
      this.radarGroup.add(group)
    }
    this.scene.add(this.radarGroup)
    const radarGeo = new THREE.BufferGeometry()
    radarGeo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(MAX_RADAR * 2 * 3), 3))
    radarGeo.setDrawRange(0, 0)
    this.radarLine = new THREE.LineSegments(radarGeo, new THREE.LineBasicMaterial({ color: '#ff8a3a' }))
    this.radarLine.frustumCulled = false
    this.scene.add(this.radarLine)

    this.sphere = new THREE.SphereGeometry(1, 18, 12)
    this.ellipsoids = []
    for (let i = 0; i < MAX_ELLIPSOIDS; i++) {
      const mesh = new THREE.Mesh(
        this.sphere,
        new THREE.MeshStandardMaterial({
          color: '#e2b340',
          transparent: true,
          opacity: 0.34,
          depthWrite: false,
          roughness: 0.6,
        }),
      )
      mesh.add(new THREE.Mesh(this.sphere, new THREE.MeshBasicMaterial({ color: '#e2b340', wireframe: true, transparent: true, opacity: 0.85 })))
      mesh.visible = false
      this.scene.add(mesh)
      this.ellipsoids.push(mesh)
    }

    this.trailTruth = trailLine('#e25b2a')
    this.trailEst = trailLine('#3ec6c6')
    this.scene.add(this.trailTruth, this.trailEst)

    this.sourceGeo = new THREE.SphereGeometry(0.55, 10, 8)
    this.sourceMarks = []
    for (let i = 0; i < 6; i++) {
      const mark = new THREE.Mesh(
        this.sourceGeo,
        new THREE.MeshStandardMaterial({ color: '#9fd0ea', emissive: '#1a3a4a' }),
      )
      mark.visible = false
      this.scene.add(mark)
      this.sourceMarks.push(mark)
    }

    this.renderer.setAnimationLoop(() => {
      if (this.disposed) return
      if (this.controls.enabled) this.controls.update()
      this.renderer.render(this.scene, this.camera)
    })
  }

  resize(width: number, height: number): void {
    this.camera.aspect = width / Math.max(1, height)
    this.camera.updateProjectionMatrix()
    this.renderer.setSize(width, height, false)
  }

  setCamera(mode: CameraMode): void {
    const changed = mode !== this.cameraMode
    this.cameraMode = mode
    this.controls.enabled = mode === 'orbit'
    if (changed && mode === 'orbit' && this.follow) {
      this.controls.target.set(this.follow.x, 1.2, this.follow.y)
      this.controls.update()
    }
    this.applyCamera(true)
  }

  sync(frame: SenseFrame, campus: Campus): void {
    if (frame.truth) {
      this.follow = frame.truth
      placeCart(this.truthCart, frame.truth)
    } else {
      this.truthCart.visible = false
    }
    if (frame.est) {
      placeCart(this.ghostCart, frame.est)
      placeEllipsoid(this.ellipsoids[0]!, frame.est.x, frame.est.y, 1.3, frame.est.pxx, frame.est.pxy, frame.est.pyy, '#3ec6c6')
    } else {
      this.ghostCart.visible = false
      this.ellipsoids[0]!.visible = false
    }

    this.syncLidar(frame, campus)
    this.syncDepth(frame)
    this.syncAcoustic(frame)
    this.syncRadar(frame)
    this.syncLandmarks(frame)
    this.syncSources(frame)
    setTrail(this.trailTruth, frame.trails.truth, 0.35)
    setTrail(this.trailEst, frame.trails.est, 0.5)
    this.applyCamera(false)
  }

  dispose(): void {
    this.disposed = true
    this.renderer.setAnimationLoop(null)
    this.controls.dispose()
    const seen = new Set<THREE.BufferGeometry | THREE.Material>()
    this.scene.traverse((obj) => {
      const mesh = obj as THREE.Mesh
      if (mesh.geometry && !seen.has(mesh.geometry)) {
        seen.add(mesh.geometry)
        mesh.geometry.dispose()
      }
      const material = mesh.material
      const list = Array.isArray(material) ? material : material ? [material] : []
      for (const item of list) {
        if (!seen.has(item)) {
          seen.add(item)
          item.dispose()
        }
      }
    })
    this.renderer.dispose()
  }

  private syncLidar(frame: SenseFrame, campus: Campus): void {
    const origin = frame.truth
    const cloud =
      frame.showLidar && origin
        ? lidarPointCloud(origin, frame.lidar, (hit) => buildingHeightAt(hit, campus.buildings))
        : []
    const n = Math.min(cloud.length, MAX_LIDAR)
    for (let i = 0; i < n; i++) {
      const point = cloud[i]!
      this.lidarPos[i * 3] = point.x
      this.lidarPos[i * 3 + 1] = point.z
      this.lidarPos[i * 3 + 2] = point.y
      const [r, g, b] = rangeColor(point.range)
      this.lidarCol[i * 3] = r
      this.lidarCol[i * 3 + 1] = g
      this.lidarCol[i * 3 + 2] = b
    }
    const geo = this.lidarPoints.geometry
    geo.setDrawRange(0, n)
    geo.attributes.position!.needsUpdate = true
    geo.attributes.color!.needsUpdate = true
    this.lidarPoints.visible = n > 0
  }

  private syncDepth(frame: SenseFrame): void {
    const pose = frame.truth
    const points = frame.showDepth ? frame.depth : []
    const n = Math.min(points.length, 800)
    for (let i = 0; i < n; i++) {
      const point = points[i]!
      this.depthPos[i * 3] = point.x
      this.depthPos[i * 3 + 1] = point.z
      this.depthPos[i * 3 + 2] = point.y
      const t = Math.min(1, Math.hypot(point.x - (pose?.x ?? point.x), point.y - (pose?.y ?? point.y)) / 10)
      this.depthCol[i * 3] = 0.55 + 0.4 * t
      this.depthCol[i * 3 + 1] = 0.75 - 0.35 * t
      this.depthCol[i * 3 + 2] = 1
    }
    const geo = this.depthPoints.geometry
    geo.setDrawRange(0, n)
    geo.attributes.position!.needsUpdate = true
    geo.attributes.color!.needsUpdate = true
    this.depthPoints.visible = n > 0
    const attr = this.frustum.geometry.attributes.position as THREE.BufferAttribute
    const array = attr.array as Float32Array
    if (!frame.showDepth || !pose) {
      this.frustum.geometry.setDrawRange(0, 0)
      this.frustum.visible = false
      return
    }
    const origin = bodyToWorld(pose, { bx: 0, by: 0, bz: 0 })
    const corners = frustumCorners().map((corner) => {
      const world = bodyToWorld(pose, corner)
      world.z = Math.max(0.08, world.z)
      return world
    })
    const segments: { x: number; y: number; z: number }[][] = [
      [origin, corners[0]!],
      [origin, corners[1]!],
      [origin, corners[2]!],
      [origin, corners[3]!],
      [corners[0]!, corners[1]!],
      [corners[1]!, corners[3]!],
      [corners[3]!, corners[2]!],
      [corners[2]!, corners[0]!],
    ]
    segments.forEach((segment, index) => {
      array[index * 6] = segment[0]!.x
      array[index * 6 + 1] = segment[0]!.z
      array[index * 6 + 2] = segment[0]!.y
      array[index * 6 + 3] = segment[1]!.x
      array[index * 6 + 4] = segment[1]!.z
      array[index * 6 + 5] = segment[1]!.y
    })
    this.frustum.geometry.setDrawRange(0, 16)
    attr.needsUpdate = true
    this.frustum.visible = true
  }

  private syncAcoustic(frame: SenseFrame): void {
    let slot = 0
    if (frame.showAcoustic && frame.truth) {
      for (const ray of frame.rays) {
        const role = acousticRole(ray)
        if (role === 'other') continue
        const raw = ray.points && ray.points.length > 1 ? ray.points : [{ x: ray.x0, y: ray.y0 }, { x: ray.x1, y: ray.y1 }]
        const lifted = liftRay(raw, frame.truth)
        const material = role === 'direct' ? this.directMat : role === 'echo-kept' ? this.echoKeptMat : this.echoDropMat
        const fat = role === 'echo-rejected' ? 1.7 : 1
        for (let i = 1; i < lifted.length && slot < MAX_TUBES; i++) {
          const a = lifted[i - 1]!
          const b = lifted[i]!
          const mesh = this.tubes[slot]!
          if (orientTube(mesh, a, b, fat)) {
            mesh.material = material
            mesh.visible = true
            slot++
          }
        }
      }
    }
    for (let i = slot; i < this.tubes.length; i++) this.tubes[i]!.visible = false
  }

  private syncRadar(frame: SenseFrame): void {
    const positions = (this.radarLine.geometry.attributes.position as THREE.BufferAttribute).array as Float32Array
    let segments = 0
    const origin = frame.truth
    const blips = frame.showRadar ? frame.radar.slice(0, MAX_RADAR) : []
    for (let i = 0; i < MAX_RADAR; i++) {
      const group = this.radarGroup.children[i] as THREE.Group
      const blip = blips[i]
      if (!blip || !origin) {
        group.visible = false
        continue
      }
      group.visible = true
      const closing = blip.radial < 0
      const cone = group.children[0] as THREE.Mesh
      const dot = group.children[1] as THREE.Mesh
      const length = Math.max(0.9, Math.min(7, Math.abs(blip.radial) * 4))
      cone.scale.set(1, length, 1)
      const dx = blip.x - origin.x
      const dz = blip.y - origin.y
      const horizontal = Math.hypot(dx, dz) || 1
      const dir = new THREE.Vector3(dx / horizontal, 0, dz / horizontal)
      if (closing) dir.multiplyScalar(-1)
      cone.position.set(0, 1.4, 0)
      cone.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), dir)
      ;(cone.material as THREE.MeshStandardMaterial).color.set(closing ? '#ffb020' : '#ff5a3c')
      dot.position.set(0, 1.2, 0)
      group.position.set(blip.x, 0, blip.y)
      const base = segments * 6
      positions[base] = origin.x
      positions[base + 1] = 1.2
      positions[base + 2] = origin.y
      positions[base + 3] = blip.x
      positions[base + 4] = 1.4
      positions[base + 5] = blip.y
      segments++
    }
    this.radarLine.geometry.setDrawRange(0, segments * 2)
    this.radarLine.geometry.attributes.position!.needsUpdate = true
    this.radarLine.visible = segments > 0
  }

  private syncLandmarks(frame: SenseFrame): void {
    const marks = frame.landmarks.slice(0, MAX_ELLIPSOIDS - 1)
    for (let i = 0; i < marks.length; i++) {
      const mark = marks[i]!
      const color = mark.kind === 'source' ? '#9fd0ea' : mark.surveyed ? '#f3ead6' : '#e2b340'
      placeEllipsoid(this.ellipsoids[i + 1]!, mark.x, mark.y, 2.2, mark.xx, mark.xy, mark.yy, color)
    }
    for (let i = marks.length + 1; i < this.ellipsoids.length; i++) this.ellipsoids[i]!.visible = false
  }

  private syncSources(frame: SenseFrame): void {
    const known = new Set(frame.landmarks.filter((mark) => mark.kind === 'source').map((mark) => mark.id))
    const pending = frame.sources.filter((source) => !known.has(source.id))
    for (let i = 0; i < this.sourceMarks.length; i++) {
      const source = pending[i]
      const mark = this.sourceMarks[i]!
      if (!source) {
        mark.visible = false
        continue
      }
      mark.visible = true
      mark.position.set(source.x, 1.4, source.y)
    }
  }

  private applyCamera(snap: boolean): void {
    const pose = this.follow
    if (!pose) return
    if (this.cameraMode === 'orbit') {
      this.controls.target.lerp(new THREE.Vector3(pose.x, 1.2, pose.y), 0.12)
      return
    }
    const fx = Math.cos(pose.theta)
    const fz = Math.sin(pose.theta)
    if (this.cameraMode === 'top') {
      this.camera.position.set(pose.x, 86, pose.y + 0.6)
      this.camera.lookAt(pose.x, 0, pose.y)
      return
    }
    const desired = new THREE.Vector3(pose.x - fx * 16, 7.4, pose.y - fz * 16)
    if (snap) this.camera.position.copy(desired)
    else this.camera.position.lerp(desired, 0.35)
    this.camera.lookAt(pose.x + fx * 9, 1.5, pose.y + fz * 9)
  }
}

/** Static campus meshes. Safe to call without a WebGL renderer. */
export function addCampusStatic(scene: THREE.Scene, campus: Campus): CampusBuild {
  const summary = summarizeCampus(campus)
  const cx = (campus.bounds.minX + campus.bounds.maxX) / 2
  const cz = (campus.bounds.minY + campus.bounds.maxY) / 2
  const span = Math.hypot(campus.bounds.maxX - campus.bounds.minX, campus.bounds.maxY - campus.bounds.minY)
  const ground = new THREE.Mesh(
    new THREE.CircleGeometry(Math.max(900, span), 64),
    new THREE.MeshStandardMaterial({ color: '#314438', roughness: 1 }),
  )
  ground.rotation.x = -Math.PI / 2
  ground.position.set(cx, -0.04, cz)
  scene.add(ground)

  addRibbon(scene, campus.roads.filter((road) => road.name && !road.area), '#d9c7a2', 0.08)
  addRibbon(scene, campus.roads.filter((road) => !road.name && !road.area), '#8d978c', 0.05)
  for (const lot of campus.parking) addPrism(scene, lot.pts, lot.holes, 0.12, '#4a4036')
  for (const pond of campus.water) addPrism(scene, pond.pts, pond.holes, 0.05, '#2a6576')
  for (const building of campus.buildings) {
    addPrism(scene, building.pts, building.holes, displayHeight(building), building.area > 800 ? '#e7d7b6' : '#cbb892')
  }
  if (campus.route.length > 1) {
    const points = campus.route.map((point) => new THREE.Vector3(point.x, 0.28, point.y))
    scene.add(new THREE.Line(new THREE.BufferGeometry().setFromPoints(points), new THREE.LineBasicMaterial({ color: '#e25b2a' })))
  }
  for (const station of campus.stations) {
    const pole = new THREE.Mesh(
      new THREE.CylinderGeometry(0.28, 0.34, 5.2, 8),
      new THREE.MeshStandardMaterial({ color: '#e2b340', roughness: 0.55 }),
    )
    pole.position.set(station.x, 2.6, station.y)
    const head = new THREE.Mesh(
      new THREE.BoxGeometry(0.7, 0.28, 0.45),
      new THREE.MeshStandardMaterial({ color: '#f3ead6' }),
    )
    head.position.set(station.x, 5.2, station.y)
    scene.add(pole, head)
  }
  return summary
}

function addRibbon(scene: THREE.Scene, roads: Campus['roads'], color: string, y: number): void {
  const chunks: number[] = []
  for (const road of roads) {
    if (road.pts.length < 2) continue
    const ribbon = roadRibbon(road.pts, roadHalfWidth(road), y)
    for (let i = 0; i < ribbon.length; i++) chunks.push(ribbon[i]!)
  }
  if (chunks.length === 0) return
  const geo = new THREE.BufferGeometry()
  geo.setAttribute('position', new THREE.Float32BufferAttribute(chunks, 3))
  geo.computeVertexNormals()
  scene.add(new THREE.Mesh(geo, new THREE.MeshStandardMaterial({ color, roughness: 0.95 })))
}

function addPrism(scene: THREE.Scene, pts: Vec2[], holes: Vec2[][] | undefined, height: number, color: string): void {
  if (pts.length < 3) return
  const shape = new THREE.Shape()
  shape.moveTo(pts[0]!.x, -pts[0]!.y)
  for (let i = 1; i < pts.length; i++) shape.lineTo(pts[i]!.x, -pts[i]!.y)
  shape.closePath()
  for (const hole of holes ?? []) {
    if (hole.length < 3) continue
    const path = new THREE.Path()
    path.moveTo(hole[0]!.x, -hole[0]!.y)
    for (let i = 1; i < hole.length; i++) path.lineTo(hole[i]!.x, -hole[i]!.y)
    path.closePath()
    shape.holes.push(path)
  }
  const geo = new THREE.ExtrudeGeometry(shape, { depth: Math.max(0.05, height), bevelEnabled: false })
  geo.rotateX(-Math.PI / 2)
  scene.add(new THREE.Mesh(geo, new THREE.MeshStandardMaterial({ color, roughness: 0.86 })))
}

function makeCart(ghost: boolean): THREE.Group {
  const group = new THREE.Group()
  const paint = ghost ? '#7ee0e0' : '#e25b2a'
  const material = (color: string, opacity = ghost ? 0.4 : 1) =>
    new THREE.MeshStandardMaterial({
      color,
      transparent: ghost,
      opacity,
      depthWrite: !ghost,
      roughness: 0.55,
      metalness: 0.05,
    })
  const chassis = new THREE.Mesh(new THREE.BoxGeometry(2.7, 0.42, 1.22), material(paint))
  chassis.position.set(0, 0.52, 0)
  const nose = new THREE.Mesh(new THREE.BoxGeometry(0.7, 0.28, 1.05), material(ghost ? '#b7f0f0' : '#f2d2c4'))
  nose.position.set(1.15, 0.62, 0)
  const seat = new THREE.Mesh(new THREE.BoxGeometry(0.7, 0.42, 1.05), material('#2a241c', ghost ? 0.45 : 1))
  seat.position.set(-0.15, 0.88, 0)
  const back = new THREE.Mesh(new THREE.BoxGeometry(0.12, 0.55, 1.05), material('#2a241c', ghost ? 0.45 : 1))
  back.position.set(-0.48, 1.15, 0)
  const glass = new THREE.Mesh(new THREE.BoxGeometry(0.06, 0.42, 1.05), material('#c5e4f2', ghost ? 0.3 : 0.55))
  glass.position.set(0.72, 1.15, 0)
  const roof = new THREE.Mesh(new THREE.BoxGeometry(1.7, 0.06, 1.2), material(ghost ? '#d7f6f6' : '#f4efe4'))
  roof.position.set(0.05, 1.78, 0)
  group.add(chassis, nose, seat, back, glass, roof)
  if (ghost) {
    const shells = [chassis, nose, roof, seat]
    for (const part of shells) {
      const edges = new THREE.LineSegments(
        new THREE.EdgesGeometry(part.geometry, 18),
        new THREE.LineBasicMaterial({ color: '#bffff8' }),
      )
      part.add(edges)
    }
  }
  for (const [x, z] of [
    [0.85, 0.58],
    [0.85, -0.58],
    [-0.85, 0.58],
    [-0.85, -0.58],
  ] as const) {
    const wheel = new THREE.Mesh(new THREE.CylinderGeometry(0.28, 0.28, 0.16, 10), material('#1c1a17', ghost ? 0.45 : 1))
    wheel.rotation.x = Math.PI / 2
    wheel.position.set(x, 0.28, z)
    group.add(wheel)
  }
  for (const z of [-0.48, 0.48]) {
    const post = new THREE.Mesh(new THREE.CylinderGeometry(0.035, 0.035, 0.7, 6), material('#d9d0c2', ghost ? 0.4 : 1))
    post.position.set(0.55, 1.4, z)
    group.add(post)
  }
  return group
}

function placeCart(group: THREE.Group, pose: { x: number; y: number; theta: number }): void {
  group.visible = true
  group.position.set(pose.x, 0, pose.y)
  group.rotation.y = -pose.theta
}

function placeEllipsoid(
  mesh: THREE.Mesh,
  x: number,
  y: number,
  z: number,
  pxx: number,
  pxy: number,
  pyy: number,
  color: string,
): void {
  const frame = ellipsoidFrame(pxx, pxy, pyy)
  mesh.visible = true
  mesh.position.set(x, z, y)
  mesh.scale.set(frame.hx, frame.vz, frame.hy)
  mesh.rotation.y = frame.yaw
  ;(mesh.material as THREE.MeshStandardMaterial).color.set(color)
  const wire = mesh.children[0] as THREE.Mesh | undefined
  if (wire) (wire.material as THREE.MeshBasicMaterial).color.set(color)
}

function orientTube(
  mesh: THREE.Mesh,
  a: { x: number; y: number; z: number },
  b: { x: number; y: number; z: number },
  fat: number,
): boolean {
  const dir = new THREE.Vector3(b.x - a.x, b.z - a.z, b.y - a.y)
  const length = dir.length()
  if (length < 0.3) return false
  dir.multiplyScalar(1 / length)
  mesh.position.set((a.x + b.x) / 2, (a.z + b.z) / 2, (a.y + b.y) / 2)
  mesh.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), dir)
  mesh.scale.set(fat, length, fat)
  return true
}

function trailLine(color: string): THREE.Line {
  const geo = new THREE.BufferGeometry()
  geo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(1800 * 3), 3))
  geo.setDrawRange(0, 0)
  const line = new THREE.Line(geo, new THREE.LineBasicMaterial({ color }))
  line.frustumCulled = false
  return line
}

function setTrail(line: THREE.Line, points: readonly Vec2[], y: number): void {
  const attr = line.geometry.attributes.position as THREE.BufferAttribute
  const array = attr.array as Float32Array
  const n = Math.min(points.length, 1800)
  const start = points.length - n
  for (let i = 0; i < n; i++) {
    const point = points[start + i]!
    array[i * 3] = point.x
    array[i * 3 + 1] = y
    array[i * 3 + 2] = point.y
  }
  line.geometry.setDrawRange(0, n)
  attr.needsUpdate = true
}

function rangeColor(range: number): [number, number, number] {
  const t = Math.min(1, range / 36)
  return [0.35 + 0.6 * t, 0.82 - 0.5 * t, 0.28]
}
