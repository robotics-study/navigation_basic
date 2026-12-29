import {useCallback, useEffect, useRef, useState} from "react"
import * as THREE from "three"
import {OrbitControls} from "three/examples/jsm/controls/OrbitControls.js"

// 3D 장면이 함께 쓰는 무대. renderer, 조명, 그림자, 카메라 조작, 테마와 크기 변화를 맡는다.
// MuJoCo처럼 z가 위쪽이고 단위는 m다.

type Point = [number, number, number]

// 버튼으로 시점을 옮긴다.
export interface View {
    zoom: (factor: number) => void
    // 화면의 가로 방향으로 움직인다. 양수면 오른쪽을 본다.
    pan: (amount: number) => void
    reset: () => void
}

export type Move = (use: (view: View) => void) => void

export interface Stage {
    scene: THREE.Scene
    camera: THREE.PerspectiveCamera
    controls: OrbitControls
    canvas: HTMLCanvasElement
    // CSS 색(변수와 color-mix 포함)을 지금 테마의 값으로 바꾼다.
    color: (css: string) => THREE.Color
    // 테마가 바뀔 때마다, 그리고 처음에 한 번 부른다.
    onTheme: (paint: () => void) => void
    // 조명과 카메라를 바닥의 한 점으로 옮긴다. 사용자가 돌려 놓은 각도는 그대로 둔다.
    follow: (x: number, y: number) => void
    // 카메라를 옮기고, 시점을 초기화할 때 돌아올 자리로 삼는다.
    aim: (from: Point, target: Point) => void
    // 비동기로 받은 물체를 더한다. 그 사이 장면이 닫혔으면 버린다.
    load: <T>(pending: Promise<T>, use: (value: T) => void) => void
}

export interface StageOptions {
    from: Point                         // 바라보는 점에서 잰 카메라의 위치
    target?: Point
    shadow?: number                     // 그림자를 계산하는 범위의 절반(m)
    fov?: number
    wide?: number                       // 화면이 이 가로세로비보다 좁으면 좌우가 잘리지 않게 시야를 넓힌다
    ambient?: boolean                   // 배경 그림. 조작을 끄고 카메라가 천천히 돈다
}

// elapsed는 지난 화면 이후의 시간(초), still은 움직임을 줄여 달라고 설정한 독자인지.
export type Tick = (elapsed: number, still: boolean) => void

export const useStage = (
    {from, target = [0, 0, 0], shadow = 1.2, fov = 35, wide = 0, ambient}: StageOptions,
    build: (stage: Stage) => Tick,
    deps: unknown[],
) => {
    const box = useRef<HTMLDivElement>(null)
    const view = useRef<View | null>(null)
    const [error, setError] = useState<string | null>(null)

    useEffect(() => {
        const el = box.current
        if (!el) return
        const fail = (e: unknown) => setError(e instanceof Error ? e.message : String(e))
        let renderer: THREE.WebGLRenderer
        try {
            renderer = new THREE.WebGLRenderer({antialias: true, alpha: true})
        } catch (e) {
            fail(e)
            return
        }
        renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2))
        renderer.shadowMap.enabled = true
        el.appendChild(renderer.domElement)
        renderer.domElement.style.display = "block"

        const scene = new THREE.Scene()
        const camera = new THREE.PerspectiveCamera(fov, 1, 0.05, 200)
        camera.up.set(0, 0, 1)
        const controls = new OrbitControls(camera, renderer.domElement)
        const home = {offset: new THREE.Vector3(), target: new THREE.Vector3()}
        const goHome = () => {
            controls.target.copy(home.target)
            camera.position.copy(home.target).add(home.offset)
            controls.update()
        }
        const aim = (offset: Point, at: Point) => {
            home.offset.set(...offset)
            home.target.set(...at)
            controls.minDistance = 0.2 * home.offset.length()
            controls.maxDistance = 2.5 * home.offset.length()
            goHome()
        }
        controls.enablePan = !ambient
        controls.enableZoom = !ambient
        // 세로로 미는 손가락은 페이지를 넘긴다. 두 손가락은 확대와 이동에 쓴다.
        renderer.domElement.style.touchAction = "pan-y"
        // 그냥 굴린 휠은 페이지를 넘기고, Ctrl이나 Cmd와 함께 굴리거나 트랙패드를 벌리면 확대한다.
        const wheel = (e: WheelEvent) => {
            if (!e.ctrlKey && !e.metaKey) e.stopPropagation()
        }
        el.addEventListener("wheel", wheel, {capture: true, passive: true})
        view.current = {
            zoom: (factor) => {
                camera.position.sub(controls.target).divideScalar(factor).add(controls.target)
                controls.update()
            },
            pan: (amount) => {
                const right = new THREE.Vector3().setFromMatrixColumn(camera.matrix, 0)
                right.multiplyScalar(amount * camera.position.distanceTo(controls.target))
                camera.position.add(right)
                controls.target.add(right)
                controls.update()
            },
            reset: goHome,
        }
        controls.enableRotate = !ambient
        controls.autoRotate = Boolean(ambient)
        controls.autoRotateSpeed = 0.8
        controls.maxPolarAngle = Math.PI / 2 - 0.03
        aim(from, target)

        const reach = Math.max(3, 2.5 * shadow)
        scene.add(new THREE.HemisphereLight(0xffffff, 0x8890a0, 1.6))
        const sun = new THREE.DirectionalLight(0xffffff, 2.2)
        sun.castShadow = true
        sun.shadow.mapSize.set(1024, 1024)
        sun.shadow.normalBias = 0.01 * shadow
        Object.assign(sun.shadow.camera, {left: -shadow, right: shadow, top: shadow, bottom: -shadow, near: 0.1, far: 3 * reach})
        scene.add(sun, sun.target)

        const probe = document.createElement("canvas").getContext("2d", {willReadFrequently: true})
        const known = new Map<string, THREE.Color>()
        const color = (css: string): THREE.Color => {
            const hit = known.get(css)
            if (hit) return hit
            el.style.color = css
            const out = new THREE.Color()
            if (probe) {
                probe.fillStyle = getComputedStyle(el).color
                probe.fillRect(0, 0, 1, 1)
                const [r, g, b] = probe.getImageData(0, 0, 1, 1).data
                out.setRGB(r / 255, g / 255, b / 255, THREE.SRGBColorSpace)
            }
            el.style.color = ""
            known.set(css, out)
            return out
        }
        const painters: Array<() => void> = []
        const repaint = () => {
            known.clear()
            painters.forEach((paint) => paint())
        }
        const theme = new MutationObserver(repaint)
        theme.observe(document.documentElement, {attributes: true, attributeFilter: ["data-theme"]})
        const system = window.matchMedia("(prefers-color-scheme: dark)")
        system.addEventListener("change", repaint)

        // 독자가 옮겨 둔 시점을 지키려고, 바라보는 점이 아니라 따라가는 점이 움직인 만큼만 옮긴다.
        const followed = new THREE.Vector3(target[0], target[1], 0)
        const shift = new THREE.Vector3()
        const follow = (x: number, y: number) => {
            shift.set(x - followed.x, y - followed.y, 0)
            followed.add(shift)
            camera.position.add(shift)
            controls.target.add(shift)
            home.target.add(shift)
            sun.target.position.set(x, y, 0)
            sun.position.set(x + 0.4 * reach, y - 0.5 * reach, reach)
        }
        follow(target[0], target[1])

        let gone = false
        const tick = build({
            scene, camera, controls, canvas: renderer.domElement, color, follow, aim,
            onTheme: (paint) => {
                painters.push(paint)
                paint()
            },
            load: (pending, use) => {
                pending.then((value) => {
                    if (!gone) use(value)
                }).catch(fail)
            },
        })

        let visible = false
        const seen = new IntersectionObserver(([entry]) => {
            visible = entry.isIntersecting
        })
        seen.observe(el)
        const resize = new ResizeObserver(() => {
            const [w, h] = [el.clientWidth, el.clientHeight]
            if (!w || !h) return
            renderer.setSize(w, h)
            camera.aspect = w / h
            const widen = Math.max(1, wide / camera.aspect)
            camera.fov = 2 * THREE.MathUtils.RAD2DEG * Math.atan(widen * Math.tan(fov * THREE.MathUtils.DEG2RAD / 2))
            camera.updateProjectionMatrix()
        })
        resize.observe(el)

        const still = window.matchMedia("(prefers-reduced-motion: reduce)").matches
        let before = performance.now()
        let handle = 0
        const draw = (stamp: number) => {
            handle = requestAnimationFrame(draw)
            const elapsed = Math.min((stamp - before) / 1000, 0.1)
            before = stamp
            if (!visible) return
            tick(elapsed, still)
            controls.update()
            renderer.render(scene, camera)
        }
        handle = requestAnimationFrame(draw)

        return () => {
            gone = true
            cancelAnimationFrame(handle)
            theme.disconnect()
            system.removeEventListener("change", repaint)
            seen.disconnect()
            resize.disconnect()
            el.removeEventListener("wheel", wheel, {capture: true})
            view.current = null
            controls.dispose()
            scene.traverse((o) => {
                if (o instanceof THREE.Mesh || o instanceof THREE.LineSegments) {
                    o.geometry.dispose()
                    for (const m of [o.material].flat()) m.dispose()
                }
            })
            renderer.dispose()
            renderer.domElement.remove()
        }
        // build는 장면을 처음 만들 때만 부른다. 바뀌는 값은 build가 ref로 읽는다.
        // eslint-disable-next-line react-hooks/exhaustive-deps
    }, deps)

    const move: Move = useCallback((use) => {
        if (view.current) use(view.current)
    }, [])
    return {box, error, move}
}
