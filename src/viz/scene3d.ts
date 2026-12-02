import * as THREE from 'three'
import { OrbitControls } from 'three/addons/controls/OrbitControls.js'
import type { Campus } from '../world/campus.ts'

/**
 * Extruded view of the same campus snapshot. Heights are a visual stand-in
 * (footprints are surveyed in OSM; roof heights usually are not).
 */
export class CampusScene {
  private readonly renderer: THREE.WebGLRenderer
  private readonly scene = new THREE.Scene()
  private readonly camera: THREE.PerspectiveCamera
  private readonly controls: OrbitControls
  private readonly truth: THREE.Group
  private readonly estimate: THREE.Group
  private disposed = false

  constructor(canvas: HTMLCanvasElement, campus: Campus) {
    this.renderer = new THREE.WebGLRenderer({ canvas, antialias: true })
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2))
    this.scene.background = new THREE.Color('#1a2820')
    this.scene.fog = new THREE.Fog('#1a2820', 180, 900)
    const cx = (campus.routeBounds.minX + campus.routeBounds.maxX) / 2
    const cz = (campus.routeBounds.minY + campus.routeBounds.maxY) / 2
    this.camera = new THREE.PerspectiveCamera(42, 1, 0.5, 4000)
    this.camera.position.set(cx - 90, 120, cz + 140)
    this.controls = new OrbitControls(this.camera, canvas)
    this.controls.target.set(cx, 0, cz)
    this.controls.maxPolarAngle = Math.PI / 2.05
    this.controls.enableDamping = true
    this.scene.add(new THREE.HemisphereLight('#d5e4f2', '#6a5434', 1.15))
    const sun = new THREE.DirectionalLight('#ffe0b0', 1.6)
    sun.position.set(80, 140, 40)
    this.scene.add(sun)

    const ground = new THREE.Mesh(
      new THREE.CircleGeometry(1600, 48),
      new THREE.MeshStandardMaterial({ color: '#314438', roughness: 1 }),
    )
    ground.rotation.x = -Math.PI / 2
    ground.position.set(cx, -0.05, cz)
    this.scene.add(ground)

    for (const lot of campus.parking) {
      this.addShape(lot.pts, 0.15, '#4a4036')
    }
    for (const road of campus.roads) {
      if (road.area || road.pts.length < 2) continue
      const points = road.pts.map((p) => new THREE.Vector3(p.x, 0.08, p.y))
      const geo = new THREE.BufferGeometry().setFromPoints(points)
      const mat = new THREE.LineBasicMaterial({ color: road.name ? '#e6d3ae' : '#9aa394' })
      this.scene.add(new THREE.Line(geo, mat))
    }
    for (const building of campus.buildings) {
      const height = building.area > 2500 ? 16 : building.area > 800 ? 12 : building.area > 200 ? 7 : 4
      this.addShape(building.pts, height, building.area > 800 ? '#e7d7b6' : '#cbb892')
    }
    const routePts = campus.route.map((p) => new THREE.Vector3(p.x, 0.25, p.y))
    this.scene.add(
      new THREE.Line(
        new THREE.BufferGeometry().setFromPoints(routePts),
        new THREE.LineBasicMaterial({ color: '#e25b2a' }),
      ),
    )
    for (const station of campus.stations) {
      const pole = new THREE.Mesh(
        new THREE.CylinderGeometry(0.35, 0.35, 6, 8),
        new THREE.MeshStandardMaterial({ color: '#e2b340' }),
      )
      pole.position.set(station.x, 3, station.y)
      this.scene.add(pole)
    }
    this.truth = cartMesh('#e25b2a')
    this.estimate = cartMesh('#3ec6c6')
    this.scene.add(this.truth, this.estimate)
    this.renderer.setAnimationLoop(() => {
      if (this.disposed) return
      this.controls.update()
      this.renderer.render(this.scene, this.camera)
    })
  }

  resize(width: number, height: number): void {
    this.camera.aspect = width / Math.max(1, height)
    this.camera.updateProjectionMatrix()
    this.renderer.setSize(width, height, false)
  }

  setPoses(
    truth: { x: number; y: number; theta: number } | null,
    est: { x: number; y: number; theta: number } | null,
  ): void {
    place(this.truth, truth)
    place(this.estimate, est)
  }

  dispose(): void {
    this.disposed = true
    this.renderer.setAnimationLoop(null)
    this.controls.dispose()
    this.renderer.dispose()
  }

  private addShape(pts: { x: number; y: number }[], height: number, color: string): void {
    if (pts.length < 3) return
    const shape = new THREE.Shape()
    shape.moveTo(pts[0]!.x, -pts[0]!.y)
    for (let i = 1; i < pts.length; i++) shape.lineTo(pts[i]!.x, -pts[i]!.y)
    shape.closePath()
    const geo = new THREE.ExtrudeGeometry(shape, { depth: height, bevelEnabled: false })
    geo.rotateX(-Math.PI / 2)
    const mesh = new THREE.Mesh(geo, new THREE.MeshStandardMaterial({ color, roughness: 0.85 }))
    this.scene.add(mesh)
  }
}

function cartMesh(color: string): THREE.Group {
  const group = new THREE.Group()
  const body = new THREE.Mesh(
    new THREE.BoxGeometry(2.4, 1.1, 1.3),
    new THREE.MeshStandardMaterial({ color }),
  )
  body.position.y = 0.9
  group.add(body)
  return group
}

function place(group: THREE.Group, pose: { x: number; y: number; theta: number } | null): void {
  if (!pose) {
    group.visible = false
    return
  }
  group.visible = true
  group.position.set(pose.x, 0, pose.y)
  group.rotation.y = -pose.theta
}
