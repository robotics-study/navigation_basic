import {useRef, useState} from "react"
import * as THREE from "three"
import {useTr} from "../../libs/i18n"
import {useCanvasColors} from "../../libs/useTheme"
import {WheeledRobot} from "../../libs/wheeledRobot"
import {fieldAspect, FieldProps, Ground, Layer, RobotLayer, wholeOf, XY} from "./Field"
import {fieldObject, floorGrid, paintable} from "./fieldObjects"
import StageBox from "./StageBox"
import {useStage} from "./useStage"

const FOV = 24
const SLANT: [number, number, number] = [0, -0.62, 1]
const ABOVE: [number, number, number] = [0, -0.004, 1]
const FOLLOW = 45           // 로봇이 목표 자세를 따라잡는 빠르기(1/초)

// 지도의 네 모서리가 화면에 꽉 차게 들어오는 카메라 거리와, 그때 바라볼 점이 지도 중심에서 y로 벗어난 양.
const fit = ([rx, ry]: XY, slant: [number, number, number], aspect: number): {distance: number; shift: number} => {
    const back = new THREE.Vector3(...slant).normalize()
    const up = new THREE.Vector3(0, back.z, -back.y)
    const tan = Math.tan(FOV * THREE.MathUtils.DEG2RAD / 2) * 0.95
    // 먼 변(위)과 가까운 변(아래)이 각각 요구하는 거리.
    const need = (shift: number) => [1, -1].map((side) => {
        const corner = new THREE.Vector3(0, side * ry - shift, 0)
        return corner.dot(back) + Math.max(rx / aspect, side * corner.dot(up)) / tan
    })
    let [low, high] = [-ry, ry]
    for (let k = 0; k < 30; k++) {
        const shift = (low + high) / 2
        const [far, near] = need(shift)
        if (far > near) low = shift
        else high = shift
    }
    return {distance: Math.max(...need(low)), shift: low}
}

const cellAt = (g: Ground, [x, y]: XY): [number, number] | null => {
    const col = Math.floor((x - g.origin[0]) / g.resolution)
    const row = g.height - 1 - Math.floor((y - g.origin[1]) / g.resolution)
    return row < 0 || row >= g.height || col < 0 || col >= g.width ? null : [row, col]
}

const wrap = (a: number) => Math.atan2(Math.sin(a), Math.cos(a))

interface Shown {
    layer: Layer | RobotLayer
    object: THREE.Object3D | null
    robot?: WheeledRobot
}

const FieldStage = (props: FieldProps) => {
    const t = useTr()
    const colors = useCanvasColors()
    const [above, setAbove] = useState(false)
    const latest = useRef({...props, colors, above})
    latest.current = {...props, colors, above}

    const {ground} = props
    const [sx, sy] = [ground.width * ground.resolution, ground.height * ground.resolution]
    const [low, high] = props.view ?? wholeOf(ground)
    const reach: XY = [(high[0] - low[0]) / 2, (high[1] - low[1]) / 2]
    const center: XY = [low[0] + reach[0], low[1] + reach[1]]
    const aspect = fieldAspect([low, high])
    const size = 2 * Math.max(...reach)
    const place = (slant: [number, number, number]) => {
        const {distance, shift} = fit(reach, slant, aspect)
        const from = new THREE.Vector3(...slant).setLength(distance)
        const target: [number, number, number] = [center[0], center[1] + shift, 0]
        return {from: [from.x, from.y, from.z] as [number, number, number], target}
    }

    const {box, error, move} = useStage({
        ...place(SLANT), shadow: 0.75 * size, fov: FOV,
    }, ({scene, camera, controls, canvas, load, aim}) => {
        // 바닥에 겹쳐 칠한 층 사이의 간격. 카메라의 near를 멀리 두어야 이만한 간격을 깊이로 구별한다.
        const lift = 0.00006 * size
        camera.near = 0.2 * size
        camera.far = 10 * size
        const floor = floorGrid(ground)
        const shade = new THREE.Mesh(new THREE.PlaneGeometry(sx, sy), new THREE.ShadowMaterial({opacity: 0.2}))
        shade.position.set(ground.origin[0] + sx / 2, ground.origin[1] + sy / 2, 40 * lift)
        shade.receiveShadow = true
        shade.renderOrder = 900
        scene.add(floor.group, shade)

        const shown = new Map<string, Shown>()
        const drop = (key: string, item: Shown) => {
            if (item.object) {
                scene.remove(item.object)
                item.object.traverse((o) => {
                    if (o instanceof THREE.InstancedMesh) o.dispose()
                    if (o instanceof THREE.Mesh) {
                        o.geometry.dispose()
                        for (const m of [o.material].flat()) m.dispose()
                    }
                })
            }
            shown.delete(key)
        }
        const addRobot = (key: string, layer: RobotLayer) => {
            const item: Shown = {layer, object: null}
            shown.set(key, item)
            load(WheeledRobot.load(), (robot) => {
                const now = shown.get(key)
                if (now !== item || now.layer.kind !== "robot") return
                robot.paint(now.layer.color, now.layer.ghost)
                robot.place(...now.layer.pose, now.layer.length)
                item.robot = robot
                item.object = robot.group
                scene.add(robot.group)
            })
        }
        const sync = () => {
            const {layers} = latest.current
            for (const [key, item] of [...shown]) if (!layers[key]) drop(key, item)
            Object.entries(layers).forEach(([key, layer], order) => {
                if (!layer) return
                const old = shown.get(key)
                if (old?.layer === layer) return
                if (layer.kind === "robot") {
                    if (old?.layer.kind === "robot") {
                        if (old.layer.color !== layer.color) old.robot?.paint(layer.color, layer.ghost)
                        old.layer = layer
                    } else addRobot(key, layer)
                    return
                }
                if (old) drop(key, old)
                const object = fieldObject(layer, ground)
                object.position.z = layer.z ?? (order + 1) * lift
                object.renderOrder = order + 1
                object.traverse((o) => { o.renderOrder = order + 1 })
                scene.add(object)
                shown.set(key, {layer, object})
            })
        }

        // 로봇은 새 자세로 순간이동하지 않고 짧게 따라간다. 처음으로 되감으면 바로 옮긴다.
        const drive = (elapsed: number, still: boolean) => {
            for (const {robot, layer} of shown.values()) {
                if (!robot || layer.kind !== "robot") continue
                const [x, y, yaw] = layer.pose
                const [dx, dy, turn] = [x - robot.x, y - robot.y, wrap(yaw - robot.yaw)]
                const share = still || Math.hypot(dx, dy) > 3 * layer.length ? 1 : 1 - Math.exp(-FOLLOW * elapsed)
                robot.place(robot.x + share * dx, robot.y + share * dy, robot.yaw + share * turn, layer.length)
            }
        }

        // --- 벽 그리기와 점 끌기 ---------------------------------------------------------
        const ray = new THREE.Raycaster()
        const pointer = new THREE.Vector2()
        const at = (e: PointerEvent, z: number): XY | null => {
            const r = canvas.getBoundingClientRect()
            pointer.set(2 * (e.clientX - r.left) / r.width - 1, 1 - 2 * (e.clientY - r.top) / r.height)
            ray.setFromCamera(pointer, camera)
            const {origin: o, direction: d} = ray.ray
            const k = (z - o.z) / d.z
            return k > 0 ? [o.x + k * d.x, o.y + k * d.y] : null
        }
        // 벽은 바닥보다 솟아 있으므로 윗면부터 내려오며 처음 닿는 벽 셀을 고른다.
        const pick = (e: PointerEvent): [number, number] | null => {
            const walls = latest.current.layers.walls
            const top = walls && walls.kind === "cells" && typeof walls.height === "number" ? walls.height : 0
            const occupied = latest.current.edit?.occupied
            for (let k = 0; occupied && top > 0 && k < 8; k++) {
                const p = at(e, top * (1 - k / 8))
                const c = p && cellAt(ground, p)
                if (c && occupied[c[0] * ground.width + c[1]]) return c
            }
            const p = at(e, 0)
            return p && cellAt(ground, p)
        }
        const grab = 0.75 * ground.resolution
        const near = (p: XY) => latest.current.edit?.handles
            ?.find((h) => Math.hypot(h.at[0] - p[0], h.at[1] - p[1]) <= grab)
        const cellCenter = ([row, col]: [number, number]): XY => [
            ground.origin[0] + (col + 0.5) * ground.resolution,
            ground.origin[1] + (ground.height - row - 0.5) * ground.resolution,
        ]
        const carried = new THREE.Mesh(new THREE.TorusGeometry(0.42 * ground.resolution, 0.06 * ground.resolution, 8, 32),
            new THREE.MeshBasicMaterial())
        carried.position.z = 0.1 * ground.resolution
        carried.visible = false
        scene.add(carried)

        let brush: boolean | null = null
        let moving: ((to: XY) => void) | null = null
        const paint = (e: PointerEvent) => {
            const c = pick(e)
            if (c && brush !== null && !near(cellCenter(c))) latest.current.edit?.onPaintCell?.(c[0], c[1], brush)
        }
        const press = (e: PointerEvent) => {
            const {edit} = latest.current
            if (!edit || e.button !== 0 || !e.isPrimary) return
            const p = at(e, 0)
            const handle = p && near(p)
            const c = pick(e)
            if (!handle && (!c || !edit.onPaintCell)) return      // 지도 밖을 끌면 시점을 돌린다
            controls.enabled = false
            canvas.setPointerCapture(e.pointerId)
            if (handle) moving = handle.onMove ?? null
            else if (c) {
                brush = !edit.occupied[c[0] * ground.width + c[1]]
                paint(e)
            }
        }
        const drag = (e: PointerEvent) => {
            const p = at(e, 0)
            if (moving && p) {
                carried.visible = true
                carried.position.set(p[0], p[1], carried.position.z)
            } else if (brush !== null) paint(e)
            else if (p && e.buttons === 0) {
                const {edit} = latest.current
                canvas.style.cursor = near(p)?.onMove ? "move" : edit?.onPaintCell && cellAt(ground, p) ? "crosshair" : "grab"
            }
        }
        const release = (e: PointerEvent) => {
            const p = at(e, 0)
            if (e.type === "pointerup" && moving && carried.visible && p) moving(p)
            moving = null
            brush = null
            carried.visible = false
            controls.enabled = true
        }
        // OrbitControls보다 먼저 받아야 하므로 부모에서 capture로 듣는다. canvas와 함께 사라진다.
        canvas.addEventListener("pointerdown", press, {capture: true})
        canvas.addEventListener("pointermove", drag)
        canvas.addEventListener("pointerup", release)
        canvas.addEventListener("pointercancel", release)

        let view = latest.current.above
        let inks: typeof colors | null = null
        return (elapsed, still) => {
            const now = latest.current
            if (inks !== now.colors) {
                inks = now.colors
                floor.paint(inks.bg, inks.border)
                paintable(carried).color.set(inks.accent)
            }
            // 그릴 수 있는 지도에서는 손가락이 페이지를 넘기지 않고 벽을 그린다.
            canvas.style.touchAction = now.edit ? "none" : "pan-y"
            // 왼쪽 버튼이 벽을 그리는 동안에는 오른쪽 버튼이 회전을 맡고, 이동은 Shift와 함께 끈다.
            controls.mouseButtons.RIGHT = now.edit ? THREE.MOUSE.ROTATE : THREE.MOUSE.PAN
            if (view !== now.above) {
                view = now.above
                const {from, target} = place(view ? ABOVE : SLANT)
                aim(from, target)
            }
            sync()
            drive(elapsed, still)
        }
    }, [ground.width, ground.height, ground.resolution, ground.origin[0], ground.origin[1], ...low, ...high])

    return (
        <>
            <StageBox box={box} error={error} label={props.label} move={move} shape="h-full"/>
            <button type="button" onClick={() => setAbove((v) => !v)} aria-pressed={above}
                    className="absolute left-1.5 top-1.5 px-1.5 py-0.5 rounded border border-border bg-surface text-[11px] text-muted hover:text-[var(--accent)]">
                {above ? t("3D view", "비스듬히 보기") : t("top view", "위에서 보기")}
            </button>
            <span className="absolute left-1.5 bottom-1.5 px-1 rounded bg-surface text-[10px] text-muted pointer-events-none hidden sm:block">
                {props.edit
                    ? t("right-drag: rotate, Shift + right-drag: move, Ctrl/⌘ + wheel: zoom", "오른쪽 버튼으로 끌기: 회전, Shift+오른쪽 버튼으로 끌기: 이동, Ctrl/⌘+휠: 확대, 축소")
                    : t("drag: rotate, right-drag: move, Ctrl/⌘ + wheel: zoom", "끌기: 회전, 오른쪽 버튼으로 끌기: 이동, Ctrl/⌘+휠: 확대, 축소")}
            </span>
        </>
    )
}

export default FieldStage
