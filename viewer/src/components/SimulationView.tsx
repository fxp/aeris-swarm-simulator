import { useEffect, useRef } from 'react'
import * as THREE from 'three'
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js'
import { mergeGeometries } from 'three/examples/jsm/utils/BufferGeometryUtils.js'
import type { FrameData } from '../sim/types'

interface SimulationViewProps {
  subscribe: (listener: (frame: FrameData) => void) => () => void
  showGrid: boolean
  showLabels: boolean
  cameraMode: 'perspective' | 'top'
  selected: number | null
  onSelect: (id: number | null) => void
  onFps: (fps: number) => void
}

function createDroneGeometry() {
  const parts: THREE.BufferGeometry[] = []
  const body = new THREE.BoxGeometry(5.2, 1.1, 2.3)
  parts.push(body)
  const armA = new THREE.BoxGeometry(2.8, 0.35, 9)
  armA.rotateY(Math.PI / 4)
  parts.push(armA)
  const armB = new THREE.BoxGeometry(2.8, 0.35, 9)
  armB.rotateY(-Math.PI / 4)
  parts.push(armB)
  const rotorPositions = [
    [-3.15, -3.15], [-3.15, 3.15], [3.15, -3.15], [3.15, 3.15],
  ]
  rotorPositions.forEach(([x, z]) => {
    const rotor = new THREE.RingGeometry(1.1, 1.35, 10)
    rotor.rotateX(-Math.PI / 2)
    rotor.translate(x, 0.35, z)
    parts.push(rotor)
  })
  const nose = new THREE.ConeGeometry(1.15, 2.2, 4)
  nose.rotateZ(-Math.PI / 2)
  nose.translate(3.5, 0, 0)
  parts.push(nose)
  const geometry = mergeGeometries(parts, false)!
  geometry.scale(1.6, 1.6, 1.6)
  parts.forEach((part) => part.dispose())
  geometry.computeVertexNormals()
  return geometry
}

function makeLabel(text: string, color: string) {
  const canvas = document.createElement('canvas')
  canvas.width = 512
  canvas.height = 96
  const context = canvas.getContext('2d')!
  context.font = '500 28px ui-monospace, monospace'
  context.fillStyle = color
  context.textAlign = 'center'
  context.fillText(text, 256, 48)
  const texture = new THREE.CanvasTexture(canvas)
  texture.colorSpace = THREE.SRGBColorSpace
  const sprite = new THREE.Sprite(new THREE.SpriteMaterial({ map: texture, transparent: true, depthTest: false }))
  sprite.scale.set(150, 28, 1)
  return sprite
}

export default function SimulationView(props: SimulationViewProps) {
  const mountRef = useRef<HTMLDivElement>(null)
  const { subscribe } = props
  const liveFrameRef = useRef<FrameData | null>(null)
  const gridRef = useRef(props.showGrid)
  const labelsRef = useRef(props.showLabels)
  const selectedRef = useRef(props.selected)
  const selectCallbackRef = useRef(props.onSelect)
  const fpsCallbackRef = useRef(props.onFps)
  const cameraModeRef = useRef(props.cameraMode)
  const cameraCommandRef = useRef(0)

  useEffect(() => { gridRef.current = props.showGrid }, [props.showGrid])
  useEffect(() => { labelsRef.current = props.showLabels }, [props.showLabels])
  useEffect(() => { selectedRef.current = props.selected }, [props.selected])
  useEffect(() => { selectCallbackRef.current = props.onSelect }, [props.onSelect])
  useEffect(() => { fpsCallbackRef.current = props.onFps }, [props.onFps])
  useEffect(() => {
    cameraModeRef.current = props.cameraMode
    cameraCommandRef.current++
  }, [props.cameraMode])

  useEffect(() => subscribe((frame) => { liveFrameRef.current = frame }), [subscribe])

  useEffect(() => {
    const mount = mountRef.current
    if (!mount) return
    let renderer: THREE.WebGLRenderer
    try {
      renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true, powerPreference: 'high-performance' })
    } catch {
      mount.dataset.error = 'true'
      return
    }
    mount.dataset.ready = 'true'
    renderer.setPixelRatio(Math.min(window.devicePixelRatio, 1.75))
    renderer.setSize(mount.clientWidth, mount.clientHeight)
    renderer.outputColorSpace = THREE.SRGBColorSpace
    renderer.toneMapping = THREE.ACESFilmicToneMapping
    renderer.toneMappingExposure = 1.15
    renderer.domElement.setAttribute('aria-label', '可旋转缩放的三维红蓝无人机对抗空域')
    renderer.domElement.setAttribute('role', 'img')
    mount.appendChild(renderer.domElement)

    const scene = new THREE.Scene()
    scene.background = new THREE.Color('#0b1215')
    scene.fog = new THREE.FogExp2('#0b1215', 0.00072)
    const camera = new THREE.PerspectiveCamera(50, mount.clientWidth / mount.clientHeight, 1, 5000)
    camera.position.set(0, 850, 1250)
    const controls = new OrbitControls(camera, renderer.domElement)
    controls.target.set(-50, 70, 0)
    controls.enableDamping = true
    controls.dampingFactor = 0.07
    controls.minDistance = 100
    controls.maxDistance = 1900
    controls.maxPolarAngle = Math.PI * 0.49
    controls.update()

    scene.add(new THREE.HemisphereLight('#bfe9f2', '#142023', 2.2))
    const sun = new THREE.DirectionalLight('#d7f0ef', 2.4)
    sun.position.set(-250, 600, 300)
    scene.add(sun)

    const ground = new THREE.Mesh(
      new THREE.PlaneGeometry(2100, 1450),
      new THREE.MeshStandardMaterial({ color: '#111b1d', roughness: 0.96, metalness: 0.06 }),
    )
    ground.rotation.x = -Math.PI / 2
    ground.position.y = -0.8
    scene.add(ground)

    const grid = new THREE.GridHelper(2000, 50, '#355158', '#203236')
    grid.position.y = 0
    const gridMaterials = Array.isArray(grid.material) ? grid.material : [grid.material]
    gridMaterials.forEach((material) => { material.transparent = true; material.opacity = 0.38 })
    scene.add(grid)

    const sectorGroup = new THREE.Group()
    for (let ringIndex = 1; ringIndex <= 3; ringIndex++) {
      const radius = ringIndex * 100
      const ring = new THREE.Mesh(
        new THREE.RingGeometry(radius - 0.65, radius + 0.65, 128),
        new THREE.MeshBasicMaterial({ color: ringIndex === 1 ? '#54bdd4' : '#31545c', transparent: true, opacity: ringIndex === 1 ? 0.72 : 0.35, side: THREE.DoubleSide }),
      )
      ring.rotation.x = -Math.PI / 2
      ring.position.set(350, 0.45, 0)
      sectorGroup.add(ring)
    }
    const protectedFill = new THREE.Mesh(
      new THREE.CircleGeometry(100, 96),
      new THREE.MeshBasicMaterial({ color: '#3ca4c0', transparent: true, opacity: 0.035, depthWrite: false }),
    )
    protectedFill.rotation.x = -Math.PI / 2
    protectedFill.position.set(350, 0.3, 0)
    sectorGroup.add(protectedFill)
    scene.add(sectorGroup)

    const asset = new THREE.Group()
    const base = new THREE.Mesh(
      new THREE.CylinderGeometry(26, 32, 5, 32),
      new THREE.MeshStandardMaterial({ color: '#33464b', metalness: 0.65, roughness: 0.35 }),
    )
    base.position.set(350, 2.5, 0)
    asset.add(base)
    const core = new THREE.Mesh(
      new THREE.CylinderGeometry(7, 10, 29, 16),
      new THREE.MeshStandardMaterial({ color: '#7bc4ce', emissive: '#1d7b8d', emissiveIntensity: 1.2, metalness: 0.55 }),
    )
    core.position.set(350, 17, 0)
    asset.add(core)
    const beacon = new THREE.PointLight('#65d7e9', 28, 160)
    beacon.position.set(350, 35, 0)
    asset.add(beacon)
    for (let i = 0; i < 12; i++) {
      const angle = i * 2.399
      const radius = 44 + (i % 3) * 14
      const height = 5 + (i % 4) * 3
      const building = new THREE.Mesh(
        new THREE.BoxGeometry(8 + (i % 2) * 4, height, 10),
        new THREE.MeshStandardMaterial({ color: '#263a3f', roughness: 0.8 }),
      )
      building.position.set(350 + Math.cos(angle) * radius, height / 2, Math.sin(angle) * radius)
      building.rotation.y = -angle
      asset.add(building)
    }
    scene.add(asset)

    const labels = new THREE.Group()
    const assetLabel = makeLabel('A-07  /  防护任务区', '#8bd9e6')
    assetLabel.position.set(350, 58, 0)
    labels.add(assetLabel)
    const entryLabel = makeLabel('RED  /  集群进入方向', '#e9948e')
    entryLabel.position.set(-670, 35, -300)
    labels.add(entryLabel)
    scene.add(labels)

    const geometry = createDroneGeometry()
    const material = new THREE.MeshStandardMaterial({ color: '#ffffff', roughness: 0.45, metalness: 0.25, side: THREE.DoubleSide })
    const redMesh = new THREE.InstancedMesh(geometry, material, 1000)
    const blueMesh = new THREE.InstancedMesh(geometry, material, 1000)
    redMesh.instanceMatrix.setUsage(THREE.DynamicDrawUsage)
    blueMesh.instanceMatrix.setUsage(THREE.DynamicDrawUsage)
    redMesh.frustumCulled = false
    blueMesh.frustumCulled = false
    redMesh.userData.indices = []
    blueMesh.userData.indices = []
    scene.add(redMesh, blueMesh)

    const selectedMarker = new THREE.Mesh(
      new THREE.TorusGeometry(8, 0.45, 6, 40),
      new THREE.MeshBasicMaterial({ color: '#f3d998', depthTest: false, transparent: true, opacity: 0.9 }),
    )
    selectedMarker.rotation.x = Math.PI / 2
    selectedMarker.visible = false
    selectedMarker.renderOrder = 4
    scene.add(selectedMarker)

    const trailPositions = new Float32Array(64 * 3)
    const trailGeometry = new THREE.BufferGeometry()
    trailGeometry.setAttribute('position', new THREE.BufferAttribute(trailPositions, 3))
    trailGeometry.setDrawRange(0, 0)
    const trail = new THREE.Line(trailGeometry, new THREE.LineBasicMaterial({ color: '#eed58c', transparent: true, opacity: 0.65 }))
    scene.add(trail)
    let trailCount = 0
    let previousSelected: number | null = null

    const dummy = new THREE.Object3D()
    const color = new THREE.Color()
    let lastRenderedFrame: FrameData | null = null
    let lastCameraCommand = -1

    const updateInstances = (frame: FrameData) => {
      let redIndex = 0
      let blueIndex = 0
      const redIndices: number[] = []
      const blueIndices: number[] = []
      for (let i = 0; i < frame.teams.length; i++) {
        const p = i * 3
        const isRed = frame.teams[i] === 0
        const mesh = isRed ? redMesh : blueMesh
        const instanceIndex = isRed ? redIndex++ : blueIndex++
        ;(isRed ? redIndices : blueIndices).push(i)
        dummy.position.set(frame.positions[p], frame.positions[p + 2], -frame.positions[p + 1])
        const vx = frame.velocities[p]
        const vy = frame.velocities[p + 2]
        const vz = -frame.velocities[p + 1]
        const orientationIndex = i * 4
        if (frame.orientations && frame.orientations.length >= orientationIndex + 4) {
          dummy.quaternion.set(
            frame.orientations[orientationIndex + 1],
            frame.orientations[orientationIndex + 3],
            -frame.orientations[orientationIndex + 2],
            frame.orientations[orientationIndex],
          )
        } else {
          dummy.rotation.set(0, -Math.atan2(vz, vx), Math.max(-0.24, Math.min(0.24, vy * 0.018)))
        }
        const state = frame.states[i]
        const scale = state === 7 ? 0 : state === 6 ? 0.88 : 1
        dummy.scale.setScalar(scale)
        dummy.updateMatrix()
        mesh.setMatrixAt(instanceIndex, dummy.matrix)
        if (state === 7) color.set('#526267')
        else if (state === 6) color.set('#8ad9b0')
        else if (state === 4) color.set('#a5a9a3')
        else if (state === 3) color.set(isRed ? '#ffd08a' : '#c0f2ff')
        else color.set(isRed ? '#ff7168' : '#56c8ef')
        mesh.setColorAt(instanceIndex, color)
      }
      redMesh.count = redIndex
      blueMesh.count = blueIndex
      mount.dataset.redInstances = String(redIndex)
      mount.dataset.blueInstances = String(blueIndex)
      redMesh.userData.indices = redIndices
      blueMesh.userData.indices = blueIndices
      redMesh.instanceMatrix.needsUpdate = true
      blueMesh.instanceMatrix.needsUpdate = true
      if (redMesh.instanceColor) redMesh.instanceColor.needsUpdate = true
      if (blueMesh.instanceColor) blueMesh.instanceColor.needsUpdate = true
    }

    const raycaster = new THREE.Raycaster()
    const pointer = new THREE.Vector2()
    let pointerDown = { x: 0, y: 0 }
    const onPointerDown = (event: PointerEvent) => { pointerDown = { x: event.clientX, y: event.clientY } }
    const onPointerUp = (event: PointerEvent) => {
      if (Math.hypot(event.clientX - pointerDown.x, event.clientY - pointerDown.y) > 5) return
      const rect = renderer.domElement.getBoundingClientRect()
      pointer.x = ((event.clientX - rect.left) / rect.width) * 2 - 1
      pointer.y = -((event.clientY - rect.top) / rect.height) * 2 + 1
      raycaster.setFromCamera(pointer, camera)
      const hits = raycaster.intersectObjects([redMesh, blueMesh], false)
      const hit = hits.find((item) => item.instanceId !== undefined)
      if (hit && hit.instanceId !== undefined) {
        selectCallbackRef.current(hit.object.userData.indices[hit.instanceId] ?? null)
      } else {
        selectCallbackRef.current(null)
      }
    }
    renderer.domElement.addEventListener('pointerdown', onPointerDown)
    renderer.domElement.addEventListener('pointerup', onPointerUp)

    const resize = new ResizeObserver(() => {
      const width = mount.clientWidth
      const height = mount.clientHeight
      if (!width || !height) return
      camera.aspect = width / height
      camera.updateProjectionMatrix()
      renderer.setSize(width, height)
    })
    resize.observe(mount)

    let frames = 0
    let fpsTime = performance.now()
    renderer.setAnimationLoop(() => {
      const frame = liveFrameRef.current
      if (frame && frame !== lastRenderedFrame) {
        updateInstances(frame)
        lastRenderedFrame = frame
        const selected = selectedRef.current
        if (selected !== previousSelected) {
          trailCount = 0
          previousSelected = selected
        }
        if (selected !== null && selected < frame.teams.length && frame.states[selected] < 7) {
          const p = selected * 3
          selectedMarker.visible = true
          selectedMarker.position.set(frame.positions[p], frame.positions[p + 2] - 3, -frame.positions[p + 1])
          if (trailCount < 64) trailCount++
          else trailPositions.copyWithin(0, 3)
          const t = (trailCount - 1) * 3
          trailPositions[t] = frame.positions[p]
          trailPositions[t + 1] = frame.positions[p + 2]
          trailPositions[t + 2] = -frame.positions[p + 1]
          trailGeometry.attributes.position.needsUpdate = true
          trailGeometry.setDrawRange(0, trailCount)
        } else {
          selectedMarker.visible = false
          trailGeometry.setDrawRange(0, 0)
        }
      }
      grid.visible = gridRef.current
      labels.visible = labelsRef.current
      if (lastCameraCommand !== cameraCommandRef.current) {
        lastCameraCommand = cameraCommandRef.current
        if (cameraModeRef.current === 'top') {
          camera.position.set(-10, 1100, 1)
          controls.target.set(-10, 0, 0)
        } else {
          camera.position.set(0, 850, 1250)
          controls.target.set(-50, 70, 0)
        }
        controls.update()
      }
      controls.update()
      renderer.render(scene, camera)
      frames++
      const now = performance.now()
      if (now - fpsTime > 1000) {
        fpsCallbackRef.current(Math.round((frames * 1000) / (now - fpsTime)))
        frames = 0
        fpsTime = now
      }
    })

    return () => {
      renderer.setAnimationLoop(null)
      resize.disconnect()
      controls.dispose()
      renderer.domElement.removeEventListener('pointerdown', onPointerDown)
      renderer.domElement.removeEventListener('pointerup', onPointerUp)
      scene.traverse((object) => {
        if (object instanceof THREE.Mesh || object instanceof THREE.Line || object instanceof THREE.Sprite) {
          object.geometry?.dispose()
          const materials = Array.isArray(object.material) ? object.material : [object.material]
          materials.forEach((item) => {
            if ('map' in item && item.map instanceof THREE.Texture) item.map.dispose()
            item.dispose()
          })
        }
      })
      renderer.dispose()
      renderer.domElement.remove()
    }
  }, [])

  return (
    <div className="scene-mount" ref={mountRef}>
      <div className="scene-fallback">
        <span>三维空域初始化中</span>
        <small>若持续显示，请确认浏览器已启用 WebGL</small>
      </div>
    </div>
  )
}
