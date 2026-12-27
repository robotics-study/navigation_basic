import {ReactNode, useEffect, useMemo, useRef, useState} from "react";
import Field, {arrow, circle, Edit, INSCRIBED, Layers, RowCol, strip, XY} from "../../3d/Field";
import {GridMap} from "../../../libs/grid";
import {groundOf, wallLayer} from "../../../libs/ground";
import {speedTints} from "../../../libs/speedTrail";
import {TraceEvent} from "../../../libs/trace/types";
import {PATH_COLOR, useCanvasColors} from "../../../libs/useTheme";
import {useTr} from "../../../libs/i18n";
import cn from "../../../libs/cn";

// local planner sandbox 3종(potential fields, VFH, pure pursuit)이 공유하는 재생기.
// TracePlayer(global)와 같은 골격(고정 배속 재생, 배속 버튼 없음, scrub, reset)이지만
// local 전용 오버레이(로봇 trail·heading, force 화살표, polar histogram, candidate,
// 참조 경로, 종료 status 배지)를 그린다. 알고리즘 상태는 전부 trace 이벤트에서만
// 읽는다 — 엔진 내부 상태 접근 금지(시각화에 필요한 정보는 trace 이벤트로 방출되어야
// 한다는 저장소 계약).
const BASE_DURATION_MS = 3000;
const TICK_MS = 30;
// heading ray 전용 색. 차체·lookahead가 쓰는 accent 계열과도, goal/충돌의 적색과도
// 구분되어야 세 요소(현재 방향·겨냥점·목표)가 한눈에 분리된다. 양 테마에서 대비 확보.
const HEADING_COLOR = "#f59e0b";

type Pose = [number, number, number];

interface RobotTick { step: number; pose: Pose; v?: number }
interface ForceTick { step: number; pos: [number, number]; att: [number, number]; rep: [number, number] }
interface HistogramTick { step: number; pos: [number, number]; bins: number[]; threshold?: number }
// Elastic Bands/TEB의 band_updated 원본을 그대로 나른다 — 항목 길이 3 = [x, y, radius]
// (bubble), 길이 4 = [x, y, theta, dt] (pose + 직전 세그먼트 ΔT)로 렌더 시점에 판별한다.
interface BandTick { step: number; band: number[][] }
interface CandidateTick {
    step: number;
    pos: [number, number];
    selected: boolean;
    // rollout 채점 계열(DWA)의 예측 trajectory polyline·admissible 플래그. 방출하지 않는
    // 엔진(PF/VFH/추종 계열)에서는 rollout이 없어 기존 렌더가 그대로 유지된다.
    admissible: boolean;
    rollout?: [number, number][];
}

interface LocalTimeline {
    steps: number;
    robot: RobotTick[];
    forces: ForceTick[];
    histograms: HistogramTick[];
    bands: BandTick[];
    candidates: CandidateTick[];
    path: Pose[] | null;
    success?: boolean;
    metrics?: Record<string, number>;
}

const numField = (data: Record<string, unknown> | undefined, key: string): number => {
    const v = data?.[key]
    return typeof v === "number" ? v : 0
}

// trace 이벤트 열을 재생 가능한 타임라인으로 접는다 — global의 buildGridTimeline과 같은
// "step = 이벤트 index" 관례. local 전용 이벤트(force_computed/histogram_updated/
// candidate_evaluated/robot_moved)만 다룬다.
function buildLocalTimeline(events: TraceEvent[]): LocalTimeline {
    const timeline: LocalTimeline = {
        steps: events.length, robot: [], forces: [], histograms: [], bands: [], candidates: [], path: null,
    }
    events.forEach((ev, step) => {
        switch (ev.event) {
            case "robot_moved": {
                const s = ev.state
                if (s && s.length >= 3) {
                    const v = ev.data?.v
                    timeline.robot.push({
                        step, pose: [s[0], s[1], s[2]],
                        v: typeof v === "number" ? Math.abs(v) : undefined,
                    })
                }
                break
            }
            case "force_computed": {
                const s = ev.state
                if (s && s.length >= 2) {
                    timeline.forces.push({
                        step, pos: [s[0], s[1]],
                        att: [numField(ev.data, "fx_att"), numField(ev.data, "fy_att")],
                        rep: [numField(ev.data, "fx_rep"), numField(ev.data, "fy_rep")],
                    })
                }
                break
            }
            case "histogram_updated": {
                const s = ev.state
                if (s && s.length >= 2 && ev.bins) {
                    const threshold = ev.data?.threshold
                    timeline.histograms.push({
                        step, pos: [s[0], s[1]], bins: ev.bins,
                        threshold: typeof threshold === "number" ? threshold : undefined,
                    })
                }
                break
            }
            case "band_updated": {
                if (ev.band && ev.band.length > 0) {
                    timeline.bands.push({step, band: ev.band})
                }
                break
            }
            case "candidate_evaluated": {
                const s = ev.state
                if (s && s.length >= 2) {
                    timeline.candidates.push({
                        step, pos: [s[0], s[1]],
                        selected: ev.data?.selected === 1,
                        // 플래그가 없는 엔진(PP의 단일 lookahead 점 등)은 admissible로
                        // 간주해 마커가 기존 불투명도를 유지한다.
                        admissible: ev.data?.admissible !== 0,
                        rollout: ev.rollout
                            ?.filter((p) => p.length >= 2)
                            .map((p): [number, number] => [p[0], p[1]]),
                    })
                }
                break
            }
            case "path_found":
                if (ev.path) timeline.path = ev.path.map((p) => [p[0], p[1], p[2] ?? 0])
                break
            case "planning_finished":
                timeline.success = ev.success
                timeline.metrics = ev.metrics
                break
            default:
                break
        }
    })
    return timeline
}

type SimStatus = "reached" | "collision" | "stalled" | "timeout";

// bench의 status 라벨 복원과 같은 규칙(metrics는 숫자 플래그만 나른다) — success/collided/
// stalled에서 4종 종료 상태를 되살린다.
function deriveStatus(timeline: LocalTimeline): SimStatus | undefined {
    if (!timeline.metrics) return undefined
    if (timeline.success) return "reached"
    if (timeline.metrics.collided) return "collision"
    if (timeline.metrics.stalled) return "stalled"
    return "timeout"
}

// 참조 경로에서 점 p에 가장 가까운 점 — 각 선분에 사영해 최소 거리 점을 고른다.
const nearestOnPath = (path: XY[], p: XY): XY | null => {
    let best: XY | null = null
    let distance = Infinity
    for (let i = 1; i < path.length; i++) {
        const [a, b] = [path[i - 1], path[i]]
        const [dx, dy] = [b[0] - a[0], b[1] - a[1]]
        const squared = dx * dx + dy * dy
        const s = squared > 0 ? Math.max(0, Math.min(1, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / squared)) : 0
        const q: XY = [a[0] + s * dx, a[1] + s * dy]
        const d = Math.hypot(p[0] - q[0], p[1] - q[1])
        if (d < distance) [best, distance] = [q, d]
    }
    return best
}

const Btn = ({onClick, label, children}: {onClick: () => void; label: string; children: ReactNode}) => (
    <button type="button" onClick={onClick} aria-label={label}
            className="px-1.5 py-1 rounded border border-border hover:bg-surface leading-none">
        {children}
    </button>
)

export interface LocalTracePlayerProps {
    map: GridMap;
    events: TraceEvent[];
    // 시작/목표는 trace에 없다(웹 엔진은 sandbox가 직접 준다) — 표시·드래그 모두 여기서 받는다.
    startPose: Pose;
    goal: [number, number];
    // Pure Pursuit 등 추종 계열의 참조 경로(회색 파선 underlay). 없으면 그리지 않는다.
    referencePath?: [number, number][];
    // 로봇 충돌 원 반경(world 단위) — 차량 몸체 + footprint 원을 이 크기로 그린다.
    // local planner 는 모두 모바일 로봇용이므로 sandbox 는 항상 넘겨야 한다.
    footprintRadius?: number;
    // 추종 계열: 로봇 중심 lookahead 원(반경 = 로봇→이번 tick 후보점 거리)을 그린다.
    showLookahead?: boolean;
    // 추종 계열: 차량 위에 현재 heading ray를 덧그린다. 차체 회전만으로는 향한 방향이
    // 흐릿해서, lookahead 겨냥선과의 사이 각(α)을 눈으로 보이게 하는 용도다.
    showHeadingRay?: boolean;
    // 전체 재생 시간(ms). 기하 관계(heading vs 겨냥선 등)를 눈으로 따라가야 하는 데모는
    // 기본 3초 압축이 너무 빨라 길게 준다.
    durationMs?: number;
    // 셀 스칼라 장(row-major, 0..1, null = 미표시)을 RViz costmap풍 히트맵으로 벽 아래에
    // 깐다. Potential Fields처럼 로봇이 "맵의 내리막"을 굴러가는 알고리즘에서, 그 맵
    // 자체를 보여 주기 위한 것이다. 값의 의미는 넘겨주는 sandbox가 정한다.
    cellHeat?: (number | null)[];
    // Stanley: crosstrack 선분(측정점→참조 경로 최근접점)을 그린다. Stanley는 오차를
    // 로봇 중심이 아니라 전륜축에서 재므로, crosstrackWheelbase가 주어지면 측정점을
    // pose에서 heading 방향으로 그만큼 앞선 전륜축으로 옮긴다.
    showCrosstrack?: boolean;
    // Stanley 전륜축 offset(가상 축간거리 L). 주면 crosstrack 측정점이 전륜축이 된다.
    crosstrackWheelbase?: number;
    // 로봇 중심에 항상 그리는 보조 반경(world 단위, 예: RPP 의 근접 감속 반경 d_prox).
    auxCircleRadius?: number;
    // Elastic Bands/TEB: 최신 tick의 band_updated(bubble/pose 열)를 그린다. band_updated를
    // 방출하지 않는 엔진에서는 latestBand가 없어 자연히 미표시되므로, 페이지가 명시적으로
    // 끌 때만 false로 둔다.
    showBand?: boolean;
    panel?: number;
    autoPlay?: boolean;
    onPaintCell?: (row: number, col: number, occupied: boolean) => void;
    onMoveStart?: (xy: [number, number]) => void;
    onMoveGoal?: (xy: [number, number]) => void;
    onReset?: () => void;
    footer?: ReactNode;
}

const LocalTracePlayer = ({
                              map, events, startPose, goal, referencePath, footprintRadius,
                              showLookahead, showHeadingRay, showCrosstrack, crosstrackWheelbase, showBand = true,
                              auxCircleRadius, panel = 640, durationMs, cellHeat,
                              autoPlay = true, onPaintCell, onMoveStart, onMoveGoal, onReset, footer,
                          }: LocalTracePlayerProps) => {
    const t = useTr()
    const colors = useCanvasColors()
    const timeline = useMemo(() => buildLocalTimeline(events), [events])
    const status = useMemo(() => deriveStatus(timeline), [timeline])

    const [step, setStep] = useState(autoPlay ? 0 : timeline.steps)
    const [playing, setPlaying] = useState(autoPlay)
    const timer = useRef<number>()

    useEffect(() => {
        setStep(0)
        setPlaying(autoPlay)
    }, [timeline, autoPlay])

    useEffect(() => {
        if (!playing) return
        const perTick = Math.max(1, Math.round(timeline.steps / ((durationMs ?? BASE_DURATION_MS) / TICK_MS)))
        timer.current = window.setInterval(() => {
            setStep((s) => {
                if (s >= timeline.steps) {
                    setPlaying(false)
                    return s
                }
                return Math.min(timeline.steps, s + perTick)
            })
        }, TICK_MS)
        return () => window.clearInterval(timer.current)
    }, [playing, timeline, durationMs])

    const finished = step >= timeline.steps
    const replay = () => {
        setStep(0)
        setPlaying(true)
    }

    // 드롭 지점이 맵 안이고 footprint 원이 벽과 겹치지 않아야 이동을 허용한다 —
    // 충돌 지점에 놓으면 시뮬레이션이 0 tick 충돌로 끝나 조작이 고장 나 보인다.
    const droppedFree = (p: [number, number]): boolean => {
        const fr = footprintRadius ?? 0
        if (p[0] < map.originX + fr || p[1] < map.originY + fr
            || p[0] > map.originX + map.width * map.resolution - fr
            || p[1] > map.originY + map.height * map.resolution - fr) return false
        const r0 = Math.max(0, Math.floor((map.height - (p[1] - map.originY + fr) / map.resolution)))
        const r1 = Math.min(map.height - 1, Math.floor((map.height - (p[1] - map.originY - fr) / map.resolution)))
        const c0 = Math.max(0, Math.floor((p[0] - map.originX - fr) / map.resolution))
        const c1 = Math.min(map.width - 1, Math.floor((p[0] - map.originX + fr) / map.resolution))
        for (let r = r0; r <= r1; r++) {
            for (let c = c0; c <= c1; c++) {
                if (!map.occupied[r * map.width + c]) continue
                // 셀 사각형과 원의 최소 거리 검사
                const cx0 = map.originX + c * map.resolution
                const cy0 = map.originY + (map.height - 1 - r) * map.resolution
                const dx = Math.max(cx0 - p[0], 0, p[0] - (cx0 + map.resolution))
                const dy = Math.max(cy0 - p[1], 0, p[1] - (cy0 + map.resolution))
                if (Math.hypot(dx, dy) < fr) return false
            }
        }
        return true
    }
    // --- 재생 시점(step) 이하의 최신/누적 이벤트 -----------------------------------
    const robotTrail = useMemo(
        () => timeline.robot.filter((r) => r.step <= step),
        [timeline, step],
    )
    const currentPose: Pose = robotTrail.length > 0 ? robotTrail[robotTrail.length - 1].pose : startPose
    const latestForce = useMemo(() => {
        let latest: ForceTick | undefined
        for (const f of timeline.forces) { if (f.step <= step) latest = f; else break }
        return latest
    }, [timeline, step])
    const latestHistogram = useMemo(() => {
        let latest: HistogramTick | undefined
        for (const h of timeline.histograms) { if (h.step <= step) latest = h; else break }
        return latest
    }, [timeline, step])
    const latestBand = useMemo(() => {
        let latest: BandTick | undefined
        for (const b of timeline.bands) { if (b.step <= step) latest = b; else break }
        return latest
    }, [timeline, step])
    const currentCandidates = useMemo(() => {
        // 가장 최근 tick 한 번 분량만 — 누적하면 trajectory 전체가 후보로 뒤덮여 "이번 tick이
        // 무엇을 평가했는지"라는 교육 목적을 잃는다. 한 tick은 [candidate_evaluated* →
        // robot_moved] 순으로 방출되므로, 직전 robot_moved(있다면)와 현재 step 사이가
        // "완결됐거나 진행 중인 최신 tick"의 경계다.
        const robotSteps = timeline.robot.filter((r) => r.step <= step).map((r) => r.step)
        const lastRobotStep = robotSteps.length > 0 ? robotSteps[robotSteps.length - 1] : -1
        const prevRobotStep = robotSteps.length > 1 ? robotSteps[robotSteps.length - 2] : -1
        const boundary = step > lastRobotStep ? lastRobotStep : prevRobotStep
        return timeline.candidates.filter((c) => c.step <= step && c.step > boundary)
    }, [timeline, step])

    // --- 장면의 층. 바뀌지 않은 층은 다시 만들지 않도록 따로 기억해 둔다 ------------------
    const vmax = useMemo(
        () => timeline.robot.reduce((m, r) => Math.max(m, r.v ?? 0), 0),
        [timeline],
    )
    const size = map.resolution
    const radius = footprintRadius ?? 0.4 * size
    const ground = useMemo(() => groundOf(map), [map])

    // 셀 히트맵 (costmap풍): 파랑(낮음) → 빨강(높음) hue 스윕.
    const base = useMemo<Layers>(() => {
        const shown = (cellHeat ?? []).flatMap((v, i) => v === null || map.occupied[i] ? [] : [{v, i}])
        return {
            heat: cellHeat && {
                kind: "cells", cells: shown.map(({i}): RowCol => [Math.floor(i / map.width), i % map.width]),
                tints: shown.map(({v}) => `hsl(${Math.round(220 * (1 - Math.min(1, Math.max(0, v))))}, 85%, 55%)`),
                color: colors.accent, opacity: 0.35,
            },
            walls: wallLayer(map, map.occupied, colors.muted),
            reference: referencePath && {
                kind: "line", points: referencePath, width: 0.1 * size, dash: [0.4 * size, 0.3 * size], color: colors.muted,
            },
        }
    }, [map, cellHeat, referencePath, size, colors])

    const trail = useMemo<Layers>(() => {
        const color = finished && timeline.path ? PATH_COLOR : colors.accent2
        return {trail: {
            kind: "line", points: robotTrail.map((r): XY => [r.pose[0], r.pose[1]]), width: 0.14 * size,
            tints: speedTints(robotTrail, color, colors.muted, vmax), color,
        }}
    }, [robotTrail, finished, timeline, vmax, size, colors])

    // tick 오버레이는 재생/스크럽 중에만 — 종료 화면은 trajectory + 로봇만 남겨 마지막 tick의
    // histogram/후보가 goal 위에 박제되는 것을 막는다.
    const overlay = useMemo<Layers>(() => {
        if (finished) return {}
        const out: Layers = {}
        const center: XY = [currentPose[0], currentPose[1]]
        const thin = 0.045 * size
        const dash: [number, number] = [0.16 * size, 0.12 * size]

        // threshold 이상(막힘)은 경고색, 미만(열린 valley 후보)은 accent — 로즈에서 valley가
        // "색이 끊긴 틈"으로 바로 읽히게 한다.
        if (latestHistogram) {
            const {bins, threshold = Infinity, pos} = latestHistogram
            const peak = Math.max(...bins, 1e-9)
            const wedge = (value: number, k: number): XY[] => {
                const r = 2.4 * size * Math.min(1, value / peak)
                const a = 2 * Math.PI * k / bins.length
                const b = 2 * Math.PI * (k + 1) / bins.length
                return [pos, [pos[0] + r * Math.cos(a), pos[1] + r * Math.sin(a)], [pos[0] + r * Math.cos(b), pos[1] + r * Math.sin(b)]]
            }
            const wedges = (blocked: boolean) => bins.flatMap((v, k) => v > 0 && v >= threshold === blocked ? [wedge(v, k)] : [])
            out.open = {kind: "areas", polygons: wedges(false), color: colors.accent, opacity: 0.4}
            out.blocked = {kind: "areas", polygons: wedges(true), color: PATH_COLOR, opacity: 0.45}
        }

        // 이번 tick의 후보와 예측 trajectory. 기각 후보는 더 옅게, 선택한 후보는 굵게 맨 위에 그린다.
        const groups = [
            ["rejected", currentCandidates.filter((c) => !c.selected && !c.admissible), colors.muted, 0.25],
            ["admissible", currentCandidates.filter((c) => !c.selected && c.admissible), colors.muted, 0.6],
            ["selected", currentCandidates.filter((c) => c.selected), colors.accent2, 1],
        ] as const
        for (const [name, group, color, opacity] of groups) {
            const pairs = group.flatMap(({rollout = []}) => rollout.slice(1).map((p, i): [XY, XY] => [rollout[i], p]))
            out[`${name}Rollouts`] = {kind: "segments", pairs, width: name === "selected" ? 0.14 * size : thin, color, opacity}
            out[name] = {kind: "dots", points: group.map((c) => c.pos), radius: 0.09 * size, color, opacity}
        }

        if (latestForce) {
            const push = ([fx, fy]: [number, number]): XY[][] => {
                const mag = Math.hypot(fx, fy)
                const k = mag < 1e-6 ? 0 : Math.min(2.2, 0.6 * mag) * size / mag
                return arrow(latestForce.pos, [latestForce.pos[0] + k * fx, latestForce.pos[1] + k * fy], 0.12 * size)
            }
            out.attraction = {kind: "areas", polygons: push(latestForce.att), color: "#2563eb"}
            out.repulsion = {kind: "areas", polygons: push(latestForce.rep), color: "#dc2626"}
        }

        // band (Elastic Bands bubble 열 / TEB pose 열) — 항목 길이로 자동 판별. 길이 3은
        // [x, y, radius], 길이 4는 [x, y, theta, dt]이고 굵기로 ΔT(시간 간격)를 나타낸다.
        const band = showBand ? latestBand?.band : undefined
        if (band && band.length > 0) {
            const points = band.map(([x, y]): XY => [x, y])
            if (band[0].length >= 4) {
                const longest = Math.max(...band.map((p) => p[3]), 1e-9)
                // entry 0의 dt=0은 placeholder(이전 세그먼트 없음)이므로 세그먼트의 굵기는 종점의 dt다.
                out.band = {
                    kind: "areas", color: colors.accent,
                    polygons: points.slice(1).map((p, i) => strip(points[i], p, thin * (1 + 3 * band[i + 1][3] / longest))),
                }
                out.poses = {kind: "dots", points, radius: 0.08 * size, color: colors.accent}
            } else {
                const bubbles = band.map(([x, y, r]) => circle([x, y], r))
                out.bubbles = {kind: "areas", polygons: bubbles, color: colors.accent, opacity: 0.16}
                out.rims = {
                    kind: "segments", width: 0.6 * thin, color: colors.accent,
                    pairs: bubbles.flatMap((rim) => rim.slice(1).map((p, i): [XY, XY] => [rim[i], p])),
                }
                out.band = {kind: "line", points, width: 1.5 * thin, color: colors.accent}
            }
        }

        const aim = showLookahead ? currentCandidates[currentCandidates.length - 1] : undefined
        if (aim) {
            const reach = Math.hypot(aim.pos[0] - center[0], aim.pos[1] - center[1])
            out.reach = {kind: "line", points: circle(center, reach), width: thin, dash, color: colors.accent, opacity: 0.7}
            out.aim = {kind: "line", points: [center, aim.pos], width: 1.4 * thin, dash, color: colors.accent}
            out.lookahead = {kind: "dots", points: [aim.pos], radius: 0.15 * size, color: colors.accent}
        }
        // Stanley는 오차를 로봇 중심이 아니라 전륜축(pose에서 heading 방향으로 L 앞선 점)에서 재므로,
        // 선분을 전륜축에서 시작한다.
        if (showCrosstrack) {
            const L = crosstrackWheelbase ?? 0
            const front: XY = [center[0] + L * Math.cos(currentPose[2]), center[1] + L * Math.sin(currentPose[2])]
            const nearest = nearestOnPath(referencePath ?? [], front)
            if (nearest) {
                out.crosstrack = {kind: "segments", pairs: [[front, nearest]], width: 2 * thin, color: PATH_COLOR}
                out.nearest = {kind: "dots", points: [nearest], radius: 0.12 * size, color: PATH_COLOR}
            }
        }
        if (auxCircleRadius !== undefined) {
            out.aux = {kind: "line", points: circle(center, auxCircleRadius), width: thin, dash, color: colors.muted, opacity: 0.8}
        }
        return out
    }, [
        finished, latestHistogram, currentCandidates, latestForce, latestBand, showBand, showLookahead, showCrosstrack,
        crosstrackWheelbase, referencePath, auxCircleRadius, currentPose, size, colors,
    ])

    const body = useMemo<Layers>(() => {
        const [x, y, yaw] = currentPose
        const ray = Math.max(2.2 * size, 3 * radius)
        return {
            // collision checking에 쓰는 원. 로봇은 네 모서리가 이 원 안에 들어가는 크기로 그린다.
            footprint: {
                kind: "line", points: circle([x, y], radius), width: 0.09 * radius, dash: [0.3 * radius, 0.2 * radius],
                color: colors.accent2,
            },
            heading: showHeadingRay && {
                kind: "areas", color: HEADING_COLOR, z: 0.02 * size,
                polygons: arrow([x, y], [x + ray * Math.cos(yaw), y + ray * Math.sin(yaw)], 0.1 * size),
            },
            robot: {kind: "robot", pose: currentPose, length: INSCRIBED * radius},
        }
    }, [currentPose, radius, showHeadingRay, size, colors])

    const ends = useMemo<Layers>(() => ({
        start: {kind: "areas", polygons: [circle([startPose[0], startPose[1]], 0.22 * size)], color: colors.accent},
        goal: {kind: "flag", at: goal, size: 0.9 * size, color: PATH_COLOR},
        // eslint-disable-next-line react-hooks/exhaustive-deps
    }), [startPose[0], startPose[1], goal[0], goal[1], size, colors])

    const drop = (move?: (xy: XY) => void) => move && ((to: XY) => {
        if (droppedFree(to)) move(to)
    })
    const edit: Edit | undefined = onPaintCell || onMoveStart || onMoveGoal ? {
        occupied: map.occupied,
        onPaintCell,
        handles: [
            {at: goal, onMove: drop(onMoveGoal)},
            {at: [startPose[0], startPose[1]], onMove: drop(onMoveStart)},
        ],
    } : undefined

    const statusLabel = (s: SimStatus): string => ({
        reached: t("reached", "도달"),
        collision: t("collision", "충돌"),
        stalled: t("stalled", "stall"),
        timeout: t("timeout", "시간 초과"),
    })[s]
    const statusColor = (s: SimStatus): string => ({
        reached: colors.accent2, collision: PATH_COLOR, stalled: colors.accent, timeout: colors.muted,
    })[s]

    return (
        <div className="flex flex-col gap-2 items-center">
            <Field ground={ground} width={panel} edit={edit}
                   label={t("the robot on the map", "지도 위의 로봇")}
                   layers={{...base, ...trail, ...overlay, ...ends, ...body}}/>

            <div className="flex items-center gap-1.5 text-xs text-muted w-full" style={{maxWidth: panel}}>
                {playing
                    ? <Btn onClick={() => setPlaying(false)} label={t("pause", "일시정지")}>
                        <svg width="14" height="14" viewBox="0 0 24 24" fill="currentColor" aria-hidden="true">
                            <path d="M7 5h4v14H7zM13 5h4v14h-4z"/>
                        </svg>
                    </Btn>
                    : <Btn onClick={() => finished ? replay() : setPlaying(true)} label={t("play", "재생")}>
                        <svg width="14" height="14" viewBox="0 0 24 24" fill="currentColor" aria-hidden="true">
                            <path d="M8 5v14l11-7z"/>
                        </svg>
                    </Btn>}
                <input type="range" min={0} max={timeline.steps} value={Math.min(step, timeline.steps)}
                       onChange={(e) => {
                           setPlaying(false)
                           setStep(parseInt(e.target.value))
                       }}
                       className="flex-1 accent-[var(--accent)]"
                       aria-label={t("playback progress", "재생 진행")}/>
                {onReset && (
                    <Btn onClick={onReset} label={t("reset the sandbox", "sandbox 초기화")}>
                        <svg width="14" height="14" viewBox="0 0 24 24" fill="none"
                             stroke="currentColor" strokeWidth="2.4" strokeLinecap="round"
                             strokeLinejoin="round" aria-hidden="true">
                            <path d="M3 12a9 9 0 1 0 3-6.7"/>
                            <path d="M3 4v5h5"/>
                        </svg>
                    </Btn>
                )}
            </div>

            <div className={cn("text-xs text-center tabular-nums",
                finished && status ? "font-semibold" : "text-muted")}
                 style={finished && status ? {color: statusColor(status)} : undefined}>
                {finished && status
                    ? `${statusLabel(status)} · ${timeline.robot.length} ticks`
                    : `${t("step", "step")} ${step}/${timeline.steps}`}
                {vmax > 0 && (
                    <span className="text-muted font-normal">
                        {" · "}{t("faded trail = braking", "색이 옅은 구간 = 감속")}
                    </span>
                )}
            </div>

            {footer}
        </div>
    )
}

export default LocalTracePlayer
