import { useEffect, useMemo, useRef, useState, type PointerEvent as ReactPointerEvent } from 'react'
import { speedOfSound } from './math/enu.ts'
import { LiveSession, type LiveSnapshot } from './live/session.ts'
import { applyPreset, defaultConfig, type PresetName, type SimConfig } from './sim/config.ts'
import { computeHeatmap, type Heatmap } from './sim/gdop.ts'
import { Simulator } from './sim/simulator.ts'
import { loadCampus, OSM_CREDIT, see, type Campus } from './world/campus.ts'
import { pointInPoly } from './world/geom.ts'
import { drawMap, renderHeat, type MapLayers } from './viz/drawMap.ts'
import { drawPlot } from './viz/drawPlot.ts'
import { fitCamera, screenToWorld, type Camera } from './viz/project.ts'
import { CampusScene, type CameraMode } from './viz/scene3d.ts'
import { bodyToWorld, cameraToBody, parsePointCloud, type CameraPoint } from './live/realsense.ts'

type Mode = 'sim' | 'live'
type Tool = 'pan' | 'add' | 'init' | 'place'

const LAYERS: MapLayers = {
  heatmap: true,
  roads: true,
  parking: true,
  water: true,
  buildings: true,
  route: true,
  rays: true,
  lidar: true,
  ellipse: true,
  trails: true,
  labels: true,
}

export default function App() {
  const campus = useMemo(() => loadCampus(), [])
  const [config, setConfig] = useState<SimConfig>(() => demoConfig())
  const simRef = useRef<Simulator | null>(null)
  if (!simRef.current) simRef.current = new Simulator(campus, config)
  const sim = simRef.current

  const mapRef = useRef<HTMLCanvasElement>(null)
  const plotRef = useRef<HTMLCanvasElement>(null)
  const view3dRef = useRef<HTMLCanvasElement>(null)
  const camRef = useRef<Camera | null>(null)
  const [mode, setMode] = useState<Mode>('sim')
  const [view, setView] = useState<'2d' | '3d'>('2d')
  const [camMode, setCamMode] = useState<CameraMode>('chase')
  const camModeRef = useRef<CameraMode>('chase')
  const [depthSource, setDepthSource] = useState<'sim' | 'live' | 'bag' | 'upload'>('sim')
  const depthSourceRef = useRef(depthSource)
  const uploadRef = useRef<CameraPoint[] | null>(null)
  const depthCanvasRef = useRef<HTMLCanvasElement | null>(null)
  depthSourceRef.current = depthSource
  const sceneRef = useRef<CampusScene | null>(null)
  camModeRef.current = camMode
  const [tool, setTool] = useState<Tool>('pan')
  const [layers, setLayers] = useState<MapLayers>(LAYERS)
  const [speed, setSpeed] = useState(1)
  const [heat, setHeat] = useState<Heatmap | null>(null)
  const [tick, setTick] = useState(0)
  const [live, setLive] = useState<LiveSnapshot | null>(null)
  const liveRef = useRef<LiveSession | null>(null)
  const layersRef = useRef(layers)
  const modeRef = useRef(mode)
  const heatCanvas = useRef<HTMLCanvasElement | null>(null)
  const heatRef = useRef<Heatmap | null>(null)
  const [layoutRev, setLayoutRev] = useState(0)
  layersRef.current = layers
  modeRef.current = mode
  heatRef.current = heat
  sim.config = config

  useEffect(() => {
    const canvas = mapRef.current
    if (!canvas || view !== '2d') return
    const onWheel = (event: WheelEvent) => {
      const cam = camRef.current
      if (!cam) return
      event.preventDefault()
      cam.ppm = Math.min(8, Math.max(0.15, cam.ppm * (event.deltaY > 0 ? 0.9 : 1.1)))
    }
    canvas.addEventListener('wheel', onWheel, { passive: false })
    return () => canvas.removeEventListener('wheel', onWheel)
  }, [view])

  useEffect(() => {
    const session = new LiveSession(setLive)
    liveRef.current = session
    session.connect()
    return () => session.dispose()
  }, [])

  useEffect(() => {
    let frame = 0
    let last = performance.now()
    let acc = 0
    let ui = 0
    const loop = (now: number) => {
      const dt = Math.min(0.05, (now - last) / 1000)
      last = now
      acc += dt * speed
      ui += dt
      const step = 0.05
      while (acc >= step) {
        sim.step(step)
        acc -= step
      }
      paint()
      if (ui > 0.2) {
        ui = 0
        setTick((n) => n + 1)
      }
      frame = requestAnimationFrame(loop)
    }
    frame = requestAnimationFrame(loop)
    return () => cancelAnimationFrame(frame)
  }, [sim, speed])

  useEffect(() => {
    if (!layers.heatmap) return
    const id = window.setTimeout(() => {
      const b = campus.routeBounds
      const next = computeHeatmap({
        minX: b.minX,
        minY: b.minY,
        maxX: b.maxX,
        maxY: b.maxY,
        cell: 16,
        theta: sim.truth.theta,
        stations: sim.stations.map((s) => ({ x: s.x, y: s.y, enabled: s.enabled, heading: s.heading })),
        los: (x, y, sx, sy) => {
          if (campus.buildings.some((building) => pointInPoly({ x, y }, building.pts))) return false
          return see(campus.buildings, { x, y }, { x: sx, y: sy })
        },
        mode: config.acoustic.mode,
        noise: {
          temperatureC: config.temperatureC,
          sigmaTime: config.acoustic.sigmaTime,
          sigmaSync: config.acoustic.sigmaSync,
          ultrasonic: config.acoustic.ultrasonic,
          maxRange: config.acoustic.maxRange,
        },
        stationAoa: config.acoustic.stationAoa,
        vehicleAoa: config.acoustic.vehicleAoa,
        aoaBase: config.acoustic.aoaSigma,
      })
      heatCanvas.current = renderHeat(next)
      setHeat(next)
    }, 50)
    return () => window.clearTimeout(id)
  }, [campus, config, layers.heatmap, sim, layoutRev])

  useEffect(() => {
    if (view !== '3d') return
    const canvas = view3dRef.current
    if (!canvas) return
    let scene: CampusScene
    try {
      scene = new CampusScene(canvas, campus)
    } catch (err) {
      console.error(err)
      return
    }
    sceneRef.current = scene
    scene.setCamera(camModeRef.current)
    const resize = () => {
      const rect = canvas.parentElement?.getBoundingClientRect()
      if (!rect) return
      scene.resize(rect.width, rect.height)
    }
    resize()
    const obs = new ResizeObserver(resize)
    if (canvas.parentElement) obs.observe(canvas.parentElement)
    let frame = 0
    const follow = () => {
      scene.setCamera(camModeRef.current)
      const pose = sim.estimate()
      scene.sync(
        {
          truth: sim.truth,
          est: pose,
          trails: { truth: sim.trailTruth, est: sim.trailEst },
          lidar: sim.lidarPoints,
          rays: sim.rays,
          radar: sim.radarBlips,
          landmarks: sim.landmarkViews(),
          sources: sim.sources,
          showLidar: sim.config.lidar.enabled,
          showRadar: sim.config.radar.enabled,
          showAcoustic: sim.config.acoustic.enabled || sim.config.acoustic.vehicleAoa,
          showDepth: sim.config.realsense.enabled || depthSourceRef.current !== 'sim',
          depth: depthForScene(sim.truth, sim.depthCloud, sim.config.realsense.enabled, depthSourceRef.current, liveRef.current?.snapshot.realsense ?? null, uploadRef.current),
        },
        campus,
      )
      frame = requestAnimationFrame(follow)
    }
    frame = requestAnimationFrame(follow)
    return () => {
      cancelAnimationFrame(frame)
      obs.disconnect()
      scene.dispose()
      sceneRef.current = null
    }
  }, [view, campus, sim])

  function paint() {
    const map = mapRef.current
    const plot = plotRef.current
    if (map) {
      const rect = map.getBoundingClientRect()
      const dpr = Math.min(window.devicePixelRatio || 1, 2)
      const w = Math.max(1, Math.floor(rect.width * dpr))
      const h = Math.max(1, Math.floor(rect.height * dpr))
      if (map.width !== w || map.height !== h) {
        map.width = w
        map.height = h
      }
      if (!camRef.current) {
          const here = sim.truth
          camRef.current = fitCamera(
            { minX: here.x - 180, minY: here.y - 140, maxX: here.x + 220, maxY: here.y + 160 },
            w,
            h,
          )
        }
      const ctx = map.getContext('2d')
      if (ctx) {
        ctx.setTransform(dpr, 0, 0, dpr, 0, 0)
        const pose = sim.estimate()
        const livePose = modeRef.current === 'live' ? liveRef.current?.snapshot.est : null
        drawMap(ctx, rect.width, rect.height, camRef.current, {
          campus,
          stations:
            modeRef.current === 'sim'
              ? sim.stations
              : stationsFromLive(campus, liveRef.current?.snapshot ?? null),
          truth: modeRef.current === 'sim' ? sim.truth : null,
          est:
            modeRef.current === 'sim'
              ? pose
              : livePose
                ? { x: livePose.x, y: livePose.y, theta: livePose.theta, pxx: livePose.pxx, pxy: livePose.pxy, pyy: livePose.pyy }
                : null,
          trailTruth: modeRef.current === 'sim' ? sim.trailTruth : [],
          trailEst: modeRef.current === 'sim' ? sim.trailEst : [],
          rays: modeRef.current === 'sim' ? sim.rays : [],
          lidar: modeRef.current === 'sim' ? sim.lidarPoints : [],
          landmarks: modeRef.current === 'sim' ? sim.landmarkViews() : [],
          sources: modeRef.current === 'sim' ? sim.sources : [],
          circles: rangeCircles(liveRef.current?.snapshot ?? null, modeRef.current),
          heatmap: heatRef.current,
          heatCanvas: heatCanvas.current,
          layers: layersRef.current,
          dragId: drag.current,
        })
      }
    }
    if (plot && modeRef.current === 'sim') {
      const rect = plot.getBoundingClientRect()
      const dpr = Math.min(window.devicePixelRatio || 1, 2)
      plot.width = Math.max(1, Math.floor(rect.width * dpr))
      plot.height = Math.max(1, Math.floor(rect.height * dpr))
      const ctx = plot.getContext('2d')
      if (ctx) {
        ctx.setTransform(dpr, 0, 0, dpr, 0, 0)
        drawPlot(ctx, rect.width, rect.height, sim.history)
      }
    }
    const depthCanvas = depthCanvasRef.current
    if (depthCanvas && sim.depthImage && depthSourceRef.current === 'sim') paintDepth(depthCanvas, sim.depthImage)
  }

  const drag = useRef<string | null>(null)
  const pan = useRef<{ x: number; y: number; cx: number; cy: number } | null>(null)

  function worldAt(event: ReactPointerEvent<HTMLCanvasElement>) {
    const canvas = mapRef.current
    const cam = camRef.current
    if (!canvas || !cam) return null
    const rect = canvas.getBoundingClientRect()
    return screenToWorld(cam, rect.width, rect.height, event.clientX - rect.left, event.clientY - rect.top)
  }

  function onPointerDown(event: ReactPointerEvent<HTMLCanvasElement>) {
    const at = worldAt(event)
    const cam = camRef.current
    if (!at || !cam) return
    const hit = sim.stations.find((s) => Math.hypot(s.x - at.x, s.y - at.y) < 14 / cam.ppm)
    if (mode === 'sim' && hit && tool === 'pan') {
      drag.current = hit.id
      return
    }
    if (mode === 'sim' && tool === 'add') {
      sim.addStation(at.x, at.y)
      return
    }
    if (mode === 'live' && tool === 'place') liveRef.current?.place(at.x, at.y)
    if (mode === 'live' && tool === 'init') liveRef.current?.initPose(at.x, at.y, sim.truth.theta)
    pan.current = { x: event.clientX, y: event.clientY, cx: cam.x, cy: cam.y }
  }

  function onPointerMove(event: ReactPointerEvent<HTMLCanvasElement>) {
    const cam = camRef.current
    if (!cam) return
    if (drag.current) {
      const at = worldAt(event)
      const station = sim.stations.find((s) => s.id === drag.current)
      if (at && station) {
        station.x = at.x
        station.y = at.y
        sim.syncStation(station.id)
      }
      return
    }
    if (!pan.current) return
    cam.x = pan.current.cx - (event.clientX - pan.current.x) / cam.ppm
    cam.y = pan.current.cy + (event.clientY - pan.current.y) / cam.ppm
  }

  function onPointerUp() {
    if (drag.current) setLayoutRev((n) => n + 1)
    drag.current = null
    pan.current = null
  }

  useEffect(() => {
    const down = (event: KeyboardEvent) => {
      if (event.target instanceof HTMLInputElement || event.target instanceof HTMLSelectElement) return
      if (event.key === 'w' || event.key === 'ArrowUp') {
        sim.drive = 'manual'
        sim.manual.throttle = 1
      }
      if (event.key === 's' || event.key === 'ArrowDown') {
        sim.drive = 'manual'
        sim.manual.throttle = -0.3
      }
      if (event.key === 'a' || event.key === 'ArrowLeft') sim.manual.steer = 1
      if (event.key === 'd' || event.key === 'ArrowRight') sim.manual.steer = -1
    }
    const up = (event: KeyboardEvent) => {
      if (['w', 's', 'ArrowUp', 'ArrowDown'].includes(event.key)) sim.manual.throttle = 0
      if (['a', 'd', 'ArrowLeft', 'ArrowRight'].includes(event.key)) sim.manual.steer = 0
    }
    window.addEventListener('keydown', down)
    window.addEventListener('keyup', up)
    return () => {
      window.removeEventListener('keydown', down)
      window.removeEventListener('keyup', up)
    }
  }, [sim])

  const patchSensor = (partial: Partial<SimConfig>) => {
    const next = { ...config, ...partial }
    setConfig(next)
    sim.config = next
  }

  const rmse = sim.rmse()
  const recent = sim.rmse(20)
  const latest = sim.history[sim.history.length - 1]
  const c = speedOfSound(config.temperatureC)
  void tick

  return (
    <div className="app">
      <header className="top">
        <div className="brand">
          <strong>Bobcat Fix</strong>
          <span>UC Merced cart · acoustic, radar, lidar, IMU</span>
        </div>
        <div className="modes">
          <button className={mode === 'sim' ? 'on' : ''} onClick={() => setMode('sim')}>Simulation</button>
          <button className={mode === 'live' ? 'on' : ''} onClick={() => setMode('live')}>Live devices</button>
        </div>
        <div className="stats">
          <div className="orange"><b>{latest ? latest.posErr.toFixed(2) : '—'} m</b>error now</div>
          <div><b>{rmse.pos.toFixed(2)} m</b>RMSE</div>
          <div className="cyan"><b>{recent.pos.toFixed(2)} m</b>last 20 s</div>
          {config.slam && latest && (
            <div className="cyan"><b>{latest.landmarkErr.toFixed(2)} m</b>landmarks</div>
          )}
          <div><b>{c.toFixed(1)}</b>m/s sound</div>
          <div className="modes">
            <button onClick={() => setSpeed(1)}>1×</button>
            <button onClick={() => setSpeed(3)}>3×</button>
          </div>
        </div>
      </header>

      <aside className="side">
        {mode === 'sim' ? (
          <SimPanel
            campus={campus}
            sim={sim}
            config={config}
            setConfig={setConfig}
            onPreset={(name) => {
              const next = applyPreset(config, name)
              setConfig(next)
              sim.config = next
              sim.reset(false)
            }}
          />
        ) : (
          <LivePanel snap={live} session={liveRef.current} />
        )}
        <section className="card">
          <h2>Map layers</h2>
          {(
            [
              ['buildings', 'Buildings'],
              ['roads', 'Roads and paths'],
              ['parking', 'Parking'],
              ['water', 'Water'],
              ['route', 'Cart route'],
              ['heatmap', 'Accuracy heatmap'],
              ['rays', 'Measurement rays'],
              ['lidar', 'Lidar returns'],
              ['ellipse', 'Covariance'],
              ['trails', 'Trails'],
              ['labels', 'Names'],
            ] as const
          ).map(([key, label]) => (
            <label className="check" key={key}>
              <input
                type="checkbox"
                checked={layers[key]}
                onChange={(event) => setLayers({ ...layers, [key]: event.target.checked })}
              />
              {label}
            </label>
          ))}
          <p className="note">{OSM_CREDIT}. Footprints, roads, paths, and lots are from OpenStreetMap, not a survey.</p>
        </section>
      </aside>

      <div className="mapwrap">
        <div className="overlay">
          <button onClick={() => setView(view === '2d' ? '3d' : '2d')}>{view === '2d' ? '3D' : '2D'}</button>
          {view === '3d' ? (
            <>
              <button className={camMode === 'chase' ? 'on' : ''} onClick={() => setCamMode('chase')}>Chase</button>
              <button className={camMode === 'orbit' ? 'on' : ''} onClick={() => setCamMode('orbit')}>Orbit</button>
              <button className={camMode === 'top' ? 'on' : ''} onClick={() => setCamMode('top')}>Top</button>
            </>
          ) : (
            <>
          <button
            onClick={() => {
              const canvas = mapRef.current
              if (!canvas || !camRef.current) return
              const rect = canvas.getBoundingClientRect()
              camRef.current = fitCamera(mode === 'sim' ? campus.routeBounds : campus.bounds, rect.width, rect.height)
            }}
          >
            Fit
          </button>
          <button onClick={() => camRef.current && (camRef.current.ppm *= 1.25)}>＋</button>
          <button onClick={() => camRef.current && (camRef.current.ppm /= 1.25)}>－</button>
            </>
          )}
          {mode === 'sim' && view === '2d' && (
            <>
              <button className={tool === 'pan' ? 'on' : ''} onClick={() => setTool('pan')}>Drag stations</button>
              <button className={tool === 'add' ? 'on' : ''} onClick={() => setTool('add')}>Add station</button>
            </>
          )}
          {mode === 'live' && (
            <>
              <button className={tool === 'place' ? 'on' : ''} onClick={() => setTool('place')}>Mark this device</button>
              <button className={tool === 'init' ? 'on' : ''} onClick={() => setTool('init')}>Set start pose</button>
            </>
          )}
        </div>
        {view === '2d' ? (
          <canvas
            key="map2d"
            ref={mapRef}
            onPointerDown={onPointerDown}
            onPointerMove={onPointerMove}
            onPointerUp={onPointerUp}
            onPointerLeave={onPointerUp}
          />
        ) : (
          <canvas key="map3d" ref={view3dRef} />
        )}
        {view === '3d' && (
          <div className="hud">
            <p>
              Cart <strong>{latest ? latest.posErr.toFixed(2) : '—'} m</strong>
              {' · '}landmarks <strong>{latest ? latest.landmarkErr.toFixed(2) : '—'} m</strong>
              {' · '}NEES <strong>{latest ? latest.nees.toFixed(2) : '—'}</strong>
            </p>
            <div className="row">
              <label className="check">
                <input
                  type="checkbox"
                  checked={config.lidar.enabled}
                  onChange={(event) => patchSensor({ lidar: { ...config.lidar, enabled: event.target.checked } })}
                />
                Lidar
              </label>
              <label className="check">
                <input
                  type="checkbox"
                  checked={config.radar.enabled}
                  onChange={(event) => patchSensor({ radar: { ...config.radar, enabled: event.target.checked } })}
                />
                Radar
              </label>
              <label className="check">
                <input
                  type="checkbox"
                  checked={config.acoustic.enabled}
                  onChange={(event) => patchSensor({ acoustic: { ...config.acoustic, enabled: event.target.checked } })}
                />
                Acoustic
              </label>
            </div>
            <p className="legend">
              <span><i className="swatch" style={{ background: '#7ec8e8' }} />direct</span>
              <span><i className="swatch" style={{ background: '#b060c8' }} />echo kept</span>
              <span><i className="swatch" style={{ background: '#ff4dff' }} />echo rejected</span>
              <span><i className="swatch" style={{ background: '#b6d36a' }} />lidar</span>
              <span><i className="swatch" style={{ background: '#ff8a3a' }} />radar</span>
              <span><i className="swatch" style={{ background: '#9fd0ff' }} />depth</span>
            </p>
            <label className="check">
              <input
                type="checkbox"
                checked={config.realsense.enabled}
                onChange={(event) => {
                  const next = { ...config, realsense: { ...config.realsense, enabled: event.target.checked } }
                  setConfig(next)
                  sim.config = next
                  sim.reset(false)
                }}
              />
              Depth fusion
            </label>
            <label className="check">
              <input
                type="checkbox"
                checked={config.realsense.imu}
                onChange={(event) => patchSensor({ realsense: { ...config.realsense, imu: event.target.checked } })}
              />
              RealSense gyro
            </label>
            <DepthReadout sim={sim} />
            <label className="slider">
              RealSense source
              <select value={depthSource} onChange={(event) => setDepthSource(event.target.value as typeof depthSource)}>
                <option value="sim">simulated</option>
                <option value="live">live</option>
                <option value="bag">bag replay</option>
                <option value="upload">upload</option>
              </select>
            </label>
            <label className="note">
              PLY or JSON cloud
              <input
                type="file"
                accept=".ply,.json,.txt"
                onChange={(event) => {
                  const file = event.target.files?.[0]
                  if (!file) return
                  void file.text().then((text) => {
                    const points = parsePointCloud(text)
                    if (!points) return
                    uploadRef.current = points
                    setDepthSource('upload')
                  })
                }}
              />
            </label>
            <canvas className="depth" ref={depthCanvasRef} width={28} height={18} />
          </div>
        )}
      </div>
      <div className="plot">
        <canvas ref={plotRef} />
      </div>
    </div>
  )
}

function SimPanel({
  campus,
  sim,
  config,
  setConfig,
  onPreset,
}: {
  campus: Campus
  sim: Simulator
  config: SimConfig
  setConfig: (cfg: SimConfig) => void
  onPreset: (name: PresetName) => void
}) {
  const patch = (partial: Partial<SimConfig>) => setConfig({ ...config, ...partial })
  return (
    <>
      <section className="card">
        <h2>Cart</h2>
        <div className="row">
          <button onClick={() => (sim.playing = !sim.playing)}>{sim.playing ? 'Pause' : 'Play'}</button>
          <button
            onClick={() => {
              sim.reset(false)
            }}
          >
            Reset
          </button>
          <button
            onClick={() => {
              sim.drive = sim.drive === 'route' ? 'manual' : 'route'
            }}
          >
            {sim.drive === 'route' ? 'Following roads' : 'Manual drive'}
          </button>
        </div>
        <p className="keys">W/S throttle, A/D steer, when manual. Route length {Math.round(routeLength(campus))} m.</p>
        <div className="legend">
          <span><i className="swatch" style={{ background: '#e25b2a' }} />truth</span>
          <span><i className="swatch" style={{ background: '#3ec6c6' }} />estimate</span>
          <span><i className="swatch" style={{ background: '#e2b340' }} />station</span>
          <span><i className="swatch" style={{ background: '#9fd0ea' }} />source</span>
          <span><i className="swatch" style={{ background: '#7eb0e0' }} />acoustic</span>
          <span><i className="swatch" style={{ background: '#e27a4a' }} />radar</span>
          <span><i className="swatch" style={{ background: '#b6d36a' }} />lidar</span>
        </div>
      </section>
      <section className="card">
        <h2>Presets</h2>
        <div className="presets row">
          <button onClick={() => onPreset('all')}>All sensors</button>
          <button onClick={() => onPreset('dead')}>Dead reckoning</button>
          <button onClick={() => onPreset('acoustic')}>Acoustic</button>
          <button onClick={() => onPreset('lidar')}>Lidar</button>
          <button onClick={() => onPreset('radar')}>Radar</button>
        </div>
        <label className="check">
          <input
            type="checkbox"
            checked={config.slam}
            onChange={(event) => {
              const next = { ...config, slam: event.target.checked }
              setConfig(next)
              sim.config = next
              sim.reset(false)
            }}
          />
          EKF-SLAM (cart and landmarks, with cross-covariance)
        </label>
        <SlamReadout sim={sim} />
        <p className="note">
          {config.slam
            ? 'Two stations are surveyed anchors. The others start a few meters off, and a fountain and an HVAC unit are initialized from the first two bearings. The known-map filter keeps running beside this one.'
            : 'Known-map localization. Station positions are fixed. The state is position, heading, speed, gyro bias, and one acoustic clock.'}
        </p>
      </section>
      <section className="card">
        <h2>Acoustic stations</h2>
        <label className="check">
          <input
            type="checkbox"
            checked={config.acoustic.enabled}
            onChange={(event) => patch({ acoustic: { ...config.acoustic, enabled: event.target.checked } })}
          />
          Ranges (TDOA / TOA)
        </label>
        <label className="slider">
          Mode
          <select
            value={config.acoustic.mode}
            onChange={(event) =>
              patch({ acoustic: { ...config.acoustic, mode: event.target.value as SimConfig['acoustic']['mode'] } })
            }
          >
            <option value="auto">Auto: TDOA if two or more stations are in view</option>
            <option value="tdoa">TDOA only</option>
            <option value="toa">One-way ranges, with clock bias</option>
          </select>
        </label>
        <label className="check">
          <input
            type="checkbox"
            checked={config.acoustic.vehicleAoa}
            onChange={(event) => patch({ acoustic: { ...config.acoustic, vehicleAoa: event.target.checked } })}
          />
          Vehicle array angle of arrival
        </label>
        <label className="check">
          <input
            type="checkbox"
            checked={config.acoustic.stationAoa}
            onChange={(event) => patch({ acoustic: { ...config.acoustic, stationAoa: event.target.checked } })}
          />
          Station array angle of arrival
        </label>
        <label className="check">
          <input
            type="checkbox"
            checked={config.acoustic.ultrasonic}
            onChange={(event) => patch({ acoustic: { ...config.acoustic, ultrasonic: event.target.checked } })}
          />
          Ultrasonic band (much shorter range)
        </label>
        <label className="check">
          <input
            type="checkbox"
            checked={config.acoustic.rayTrace}
            onChange={(event) => patch({ acoustic: { ...config.acoustic, rayTrace: event.target.checked } })}
          />
          Ray-traced echoes (specular, diffuse, ground)
        </label>
        <label className="check">
          <input
            type="checkbox"
            checked={config.acoustic.mitigation}
            onChange={(event) => patch({ acoustic: { ...config.acoustic, mitigation: event.target.checked } })}
          />
          Multipath mitigation
        </label>
        <MitigationReadout sim={sim} />
        <Slider
          label="Timing noise"
          unit="ms"
          min={0.05}
          max={3}
          step={0.05}
          value={config.acoustic.sigmaTime * 1000}
          onChange={(value) => patch({ acoustic: { ...config.acoustic, sigmaTime: value / 1000 } })}
        />
        <Slider
          label="Station sync error, drawn at reset"
          unit="ms"
          min={0}
          max={5}
          step={0.05}
          value={config.acoustic.sigmaSync * 1000}
          onChange={(value) => patch({ acoustic: { ...config.acoustic, sigmaSync: value / 1000 } })}
        />
        <Slider
          label="Multipath probability"
          unit=""
          min={0}
          max={0.4}
          step={0.01}
          value={config.acoustic.multipathProb}
          onChange={(value) => patch({ acoustic: { ...config.acoustic, multipathProb: value } })}
        />
        <Slider
          label="Air temperature"
          unit="°C"
          min={-5}
          max={40}
          step={1}
          value={config.temperatureC}
          onChange={(value) => patch({ temperatureC: value })}
        />
        {sim.stations.map((station) => (
          <div className="station" key={station.id}>
            <input
              type="checkbox"
              checked={station.enabled}
              onChange={(event) => {
                station.enabled = event.target.checked
              }}
            />
            <span>{station.name}</span>
            <button onClick={() => sim.removeStation(station.id)}>Remove</button>
          </div>
        ))}
        <p className="note">
          Echoes are traced off the extruded footprints. Purple rays are reflections, labeled LOS, multipath, or
          NLOS. Mitigation keeps the first arrival, gates it against the pose prior, down-weights leftovers with a
          Huber cost, drops a station that disagrees with the others, and treats a lidar return in front of a
          station as a blocked path. The readout compares that filter with one that simply takes the loudest peak.
        </p>
      </section>
      <section className="card">
        <h2>Radar, lidar, motion</h2>
        <label className="check">
          <input
            type="checkbox"
            checked={config.radar.enabled}
            onChange={(event) => patch({ radar: { ...config.radar, enabled: event.target.checked } })}
          />
          Radar range and bearing
        </label>
        <label className="check">
          <input
            type="checkbox"
            checked={config.radar.doppler}
            onChange={(event) => patch({ radar: { ...config.radar, doppler: event.target.checked } })}
          />
          Doppler
        </label>
        <Slider
          label="Radar range noise"
          unit="m"
          min={0.02}
          max={1.5}
          step={0.02}
          value={config.radar.sigmaRange}
          onChange={(value) => patch({ radar: { ...config.radar, sigmaRange: value } })}
        />
        <label className="check">
          <input
            type="checkbox"
            checked={config.lidar.enabled}
            onChange={(event) => patch({ lidar: { ...config.lidar, enabled: event.target.checked } })}
          />
          Lidar scan against footprints
        </label>
        <Slider
          label="Lidar range"
          unit="m"
          min={8}
          max={80}
          step={1}
          value={config.lidar.maxRange}
          onChange={(value) => patch({ lidar: { ...config.lidar, maxRange: value } })}
        />
        <label className="check">
          <input
            type="checkbox"
            checked={config.imu.enabled}
            onChange={(event) => patch({ imu: { ...config.imu, enabled: event.target.checked } })}
          />
          IMU gyro (bias is estimated)
        </label>
        <label className="check">
          <input
            type="checkbox"
            checked={config.wheel.enabled}
            onChange={(event) => patch({ wheel: { ...config.wheel, enabled: event.target.checked } })}
          />
          Wheel odometry
        </label>
        <Slider
          label="Wheel speed noise"
          unit="m/s"
          min={0}
          max={0.4}
          step={0.01}
          value={config.wheel.sigmaV}
          onChange={(value) => patch({ wheel: { ...config.wheel, sigmaV: value } })}
        />
      </section>
    </>
  )
}

function LivePanel({ snap, session }: { snap: LiveSnapshot | null; session: LiveSession | null }) {
  if (!snap || !session) return null
  return (
    <>
      <section className="card">
        <h2>This device</h2>
        <p className="note warn">
          <strong>One ground station measures range only.</strong> That is a circle of possible cart positions, drawn
          around the station. It does not fix a pose. A second station, or motion plus the filter, is what turns ranges
          into a track. Phone accelerometers drift quickly; treat the live estimate as a ranging bench.
        </p>
        <div className="row">
          <button className={snap.role === 'vehicle' ? 'on' : ''} onClick={() => session.setRole('vehicle')}>
            Vehicle
          </button>
          <button className={snap.role === 'station' ? 'on' : ''} onClick={() => session.setRole('station')}>
            Ground station
          </button>
        </div>
        <label className="slider">
          Name
          <input value={snap.name} onChange={(event) => session.setName(event.target.value)} />
        </label>
        <p className="note">{snap.connected ? `Connected as ${snap.selfId}` : 'Socket disconnected'}</p>
        <div className="row">
          <button onClick={() => void session.enableAudio()}>Enable microphone</button>
          <button onClick={() => void session.enableMotion()}>Enable motion</button>
          <button onClick={() => void session.playChirp()}>Play one chirp</button>
        </div>
        <p className="note">
          Audio {snap.audio}
          {snap.audioError ? ` — ${snap.audioError}` : ''}. Motion {snap.motion}. Use HTTPS on the phone. Download the
          certificate at <a href="/cert.pem">/cert.pem</a> if the browser will not open the page.
        </p>
      </section>
      <section className="card">
        <h2>Clock and ranging</h2>
        <p className="note">
          {snap.clock
            ? `Offset ${snap.clock.offset.toFixed(4)} s, RTT ${(snap.clock.rtt * 1000).toFixed(1)} ms, uncertainty ${(snap.clock.uncertainty * 1000).toFixed(1)} ms. Two-way ranging cancels this offset; one-way ranging does not.`
            : 'Waiting for a clock sample.'}
        </p>
        <label className="check">
          <input
            type="checkbox"
            checked={snap.digital}
            onChange={(event) => session.setDigital(event.target.checked, snap.virtualRange)}
          />
          Digital loopback (no speaker). Injects a virtual delay and runs the matched filter.
        </label>
        <Slider
          label="Virtual range"
          unit="m"
          min={2}
          max={40}
          step={0.5}
          value={snap.virtualRange}
          onChange={(value) => session.setDigital(snap.digital, value)}
        />
        <label className="check">
          <input type="checkbox" checked={snap.mitigation} onChange={(event) => session.setMitigation(event.target.checked)} />
          First-arrival detection and pose gating
        </label>
        <div className="row">
          <button className={snap.ranging ? 'on' : ''} onClick={() => session.setRanging(!snap.ranging)}>
            {snap.ranging ? 'Stop ranging' : 'Start ranging'}
          </button>
          <button onClick={() => session.runSelfTest()}>Self-test matched filter</button>
          <button onClick={() => session.saveLastCapture()}>Save last chirp</button>
        </div>
        <label className="note">
          Replay a saved WAV
          <input
            type="file"
            accept="audio/wav"
            onChange={(event) => {
              const file = event.target.files?.[0]
              if (file) void session.replayFile(file)
            }}
          />
        </label>
        {snap.selfTest && <p className="note">{snap.selfTest}</p>}
        {snap.ranges.length === 0 && <p className="note">No ranges yet.</p>}
        {snap.ranges.map((range) => (
          <p className="note" key={range.id}>
            {range.rangeM.toFixed(2)} m · {range.method} · SNR {range.snr.toFixed(1)} · {range.accepted ? 'kept' : 'gated out'}
          </p>
        ))}
        <p className="note">Peers: {snap.peers.map((peer) => `${peer.name} (${peer.role})`).join(', ') || 'none yet'}</p>
      </section>
    </>
  )
}

function SlamReadout({ sim }: { sim: Simulator }) {
  const report = sim.slamReport()
  if (!report) return null
  const marks = sim.landmarkViews().filter((mark) => !mark.surveyed)
  return (
    <div className="note">
      <p>
        Cart RMSE <strong>{report.cartRmse.toFixed(2)} m</strong>. Known-map RMSE{' '}
        <strong>{report.mapRmse.toFixed(2)} m</strong>. Landmark RMSE <strong>{report.landmarkRmse.toFixed(2)} m</strong>.
        NEES median <strong>{report.nees.toFixed(2)}</strong> (about 2 when the position covariance is honest).
      </p>
      {marks.length > 0 && (
        <p>
          {marks
            .map((mark) =>
              mark.updates === 0
                ? `${mark.name} still at its prior`
                : `${mark.name} ${Math.hypot(mark.x - mark.truthX, mark.y - mark.truthY).toFixed(1)} m`,
            )
            .join(' · ')}
        </p>
      )}
    </div>
  )
}

function MitigationReadout({ sim }: { sim: Simulator }) {
  const report = sim.acousticReport()
  const decided = report.tp + report.fp + report.tn + report.fn
  const rejectRate = decided > 0 ? ((report.tp + report.fp) / decided) * 100 : 0
  return (
    <div className="note">
      <p>
        With mitigation: <strong>{report.mitRmse.toFixed(2)} m</strong> RMSE. Loudest-peak only:{' '}
        <strong>{report.bareRmse.toFixed(2)} m</strong> RMSE.
      </p>
      <p>
        Rejected arrivals: {report.tp} true outliers, {report.fp} good LOS paths ({rejectRate.toFixed(0)}% of
        decisions). Kept {report.fn} echoes and {report.tn} direct paths.
      </p>
    </div>
  )
}

function Slider({
  label,
  unit,
  min,
  max,
  step,
  value,
  onChange,
}: {
  label: string
  unit: string
  min: number
  max: number
  step: number
  value: number
  onChange: (value: number) => void
}) {
  return (
    <label className="slider">
      <span>{label}</span>
      <span>
        {value.toFixed(step < 0.1 ? 2 : 1)} {unit}
      </span>
      <input type="range" min={min} max={max} step={step} value={value} onChange={(event) => onChange(Number(event.target.value))} />
    </label>
  )
}

function DepthReadout({ sim }: { sim: Simulator }) {
  const report = sim.depthReport()
  if (!report) return <p>Depth fusion is off. The second filter is not running.</p>
  return (
    <p>
      With depth <strong>{report.withCart.toFixed(2)} m</strong> cart, <strong>{report.withLandmark.toFixed(2)} m</strong> landmarks.
      Without <strong>{report.withoutCart.toFixed(2)} m</strong> cart, <strong>{report.withoutLandmark.toFixed(2)} m</strong> landmarks.
    </p>
  )
}

function depthForScene(
  pose: { x: number; y: number; theta: number },
  simulated: { x: number; y: number; z: number }[],
  fusionOn: boolean,
  source: 'sim' | 'live' | 'bag' | 'upload',
  frame: { source: string; points: CameraPoint[] } | null,
  upload: CameraPoint[] | null,
): { x: number; y: number; z: number }[] {
  if (source === 'sim') return fusionOn ? simulated : []
  const points = source === 'upload' ? upload : frame && frame.source === source ? frame.points : frame && source === 'live' && frame.source === 'fake' ? frame.points : null
  if (!points) return []
  return points.map((point) => bodyToWorld(pose, cameraToBody(point)))
}

function paintDepth(canvas: HTMLCanvasElement, image: { cols: number; rows: number; ranges: number[] }): void {
  const ctx = canvas.getContext('2d')
  if (!ctx) return
  if (canvas.width !== image.cols || canvas.height !== image.rows) {
    canvas.width = image.cols
    canvas.height = image.rows
  }
  const pixels = ctx.createImageData(image.cols, image.rows)
  for (let i = 0; i < image.ranges.length; i++) {
    const range = image.ranges[i] ?? 0
    const shade = range <= 0 ? 8 : Math.round(40 + 200 * (1 - Math.min(1, range / 10)))
    pixels.data[i * 4] = shade
    pixels.data[i * 4 + 1] = Math.round(shade * 0.85)
    pixels.data[i * 4 + 2] = 255
    pixels.data[i * 4 + 3] = 255
  }
  ctx.putImageData(pixels, 0, 0)
}

function demoConfig(): SimConfig {
  const cfg = defaultConfig()
  cfg.slam = true
  cfg.realsense.enabled = true
  return cfg
}

function routeLength(campus: Campus): number {
  let n = 0
  const pts = campus.route
  for (let i = 1; i < pts.length; i++) n += Math.hypot(pts[i]!.x - pts[i - 1]!.x, pts[i]!.y - pts[i - 1]!.y)
  return n
}

function stationsFromLive(campus: Campus, snap: LiveSnapshot | null) {
  if (!snap) return campus.stations.map((s) => ({ ...s, enabled: true }))
  const fromPeers = snap.peers
    .filter((peer) => peer.x != null && peer.y != null)
    .map((peer) => ({
      id: peer.id,
      name: peer.name,
      x: peer.x ?? 0,
      y: peer.y ?? 0,
      heading: 0,
      enabled: true,
    }))
  if (fromPeers.length > 0) return fromPeers
  return campus.stations.map((s) => ({ ...s, enabled: true }))
}

function rangeCircles(snap: LiveSnapshot | null, mode: Mode) {
  if (mode !== 'live' || !snap) return []
  return snap.ranges.slice(0, 3).flatMap((range) => {
    const station =
      snap.peers.find((peer) => peer.id === range.stationId) ??
      (snap.selfId === range.stationId ? snap.place : null)
    if (!station || station.x == null || station.y == null) return []
    return [{ x: station.x, y: station.y, r: range.rangeM }]
  })
}
