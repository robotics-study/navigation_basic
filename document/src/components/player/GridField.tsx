import {useMemo} from "react";
import Field, {circle, Edit, Layers, RowCol, XY} from "../3d/Field";
import {cellCenterWorld, GridMap, worldToCellIndex} from "../../libs/grid";
import {Cell, GridTimeline} from "../../libs/trace/timeline";
import {PATH_COLOR, useCanvasColors} from "../../libs/useTheme";
import {groundOf, wallLayer} from "../../libs/ground";

interface GridFieldProps {
    map: GridMap;
    panel: number;
    label: string;
    timeline: GridTimeline;
    // 이 step 이하의 이벤트만 그린다 (재생/스크럽).
    step: number;
    start?: Cell;
    goal?: Cell;
    showTree?: boolean;
    // 비교용 보조 경로 (점선, muted) — any-angle vs grid 경로 대조 등에 쓴다.
    overlayPath?: Cell[];
    // 최종 경로의 참 기하 (연속 (row, col) 꼭짓점). 있으면 셀 스냅된 timeline 경로
    // 대신 이것을 그린다 — Anya처럼 turning point가 셀 중심이 아닌 경우용.
    truePath?: Cell[];
    // 비교용 배경 셀 집합 (muted 반투명) — 다른 알고리즘의 확장 영역 대조 등에 쓴다.
    shadowCells?: Cell[];
    // world 좌표의 자세. goalPose는 목표에서 요구하는 자세를 비쳐 보이는 로봇으로 그린다.
    robotPose?: [number, number, number];
    goalPose?: [number, number, number];
    onPaintCell?: (row: number, col: number, occupied: boolean) => void;
    // 페인팅 붓이 읽는 점유 배열 (기본: map.occupied). lifelong replanner(LPA*)
    // sandbox에서는 배경(ground truth)과 무관하게 반전까지 반영된 모델 상태를 넘긴다 —
    // 그려진 벽은 배경과 다를 수 있으므로 붓 기준도 모델이어야 한다.
    paintOccupied?: boolean[];
    onMoveStart?: (cell: Cell) => void;
    onMoveGoal?: (cell: Cell) => void;
}

const clamp = (v: number, high: number) => Math.max(0, Math.min(high, v))

const GridField = ({
                       map, panel, label, timeline, step, start, goal, showTree = false, overlayPath, truePath,
                       shadowCells, robotPose, goalPose, onPaintCell, paintOccupied, onMoveStart, onMoveGoal,
                   }: GridFieldProps) => {
    const colors = useCanvasColors()
    const ground = useMemo(() => groundOf(map), [map])
    const size = map.resolution
    const continuous = timeline.continuous
    // 연속 상태 planner(Hybrid A* 등)의 cell 필드는 이미 [x, y] world 좌표다.
    const at = useMemo(() => (c: Cell): XY => continuous ? c : cellCenterWorld(map, c), [continuous, map])

    // 셀별 최초 candidate/expanded step — frontier(발견되었지만 아직 확장 전) 표시에 쓴다.
    const firstSeen = useMemo(() => {
        const found = new Map<number, number>()
        const closed = new Map<number, number>()
        if (!continuous) {
            for (const [into, ticks] of [[found, timeline.candidates], [closed, timeline.expanded]] as const) {
                for (const {cell, step: s} of ticks) {
                    const key = cell[0] * map.width + cell[1]
                    if (!into.has(key)) into.set(key, s)
                }
            }
        }
        return {found, closed}
    }, [timeline, continuous, map.width])

    // 실행형 planner(D* Lite 등): 로봇이 주행하며 장애물을 발견한다. 이때 실제 맵은
    // 로봇이 모르는 정보이므로 벽을 흐리게(ghost) 깔고, 발견된 벽만 진하게 그린다.
    const executed = timeline.robot.length > 0
    // lifelong replanner(LPA*): obstacle_changed가 그 이벤트 시점부터 셀을 뒤집는다.
    const walls = useMemo<Layers>(() => {
        const occupied = [...map.occupied]
        for (const {cell, blocked, step: s} of timeline.changes) {
            if (s <= step) occupied[cell[0] * map.width + cell[1]] = blocked
        }
        const known = timeline.revealed.filter((r) => r.step <= step).map((r) => r.cell)
        const layer = wallLayer(map, occupied, colors.muted)
        return executed
            ? {walls: {...layer, opacity: 0.18}, known: {...layer, cells: known}}
            : {walls: layer}
    }, [map, timeline, step, executed, colors])

    const search = useMemo<Layers>(() => {
        const expanded = timeline.expanded.filter((e) => e.step <= step).map((e) => e.cell)
        const frontier: RowCol[] = []
        firstSeen.found.forEach((s, key) => {
            if (s <= step && step < (firstSeen.closed.get(key) ?? Infinity)) {
                frontier.push([Math.floor(key / map.width), key % map.width])
            }
        })
        const samples = timeline.samples.filter((s) => s.step <= step).map((s) => at(s.cell))
        const {accent, muted} = colors
        return {
            frontier: {kind: "cells", cells: frontier, color: accent, opacity: 0.13},
            expanded: continuous
                ? {kind: "dots", points: expanded, radius: 0.08 * size, color: accent, opacity: 0.6}
                : {kind: "cells", cells: expanded, color: accent, opacity: 0.32},
            samples: {kind: "dots", points: samples, radius: 0.05 * size, color: muted, opacity: 0.6},
        }
    }, [timeline, step, firstSeen, continuous, at, map.width, size, colors])

    const tree = useMemo<Layers>(() => {
        if (!showTree) return {}
        // rewire는 같은 자식의 새 edge를 덧붙이므로, 자식별로 마지막 edge만 남겨
        // 현재 트리를 그린다 (낡은 부모 edge가 화면에 남지 않게).
        const latest = new Map<string, [XY, XY]>()
        for (const e of timeline.edges) {
            if (e.step > step) break
            latest.set(`${e.to[0]},${e.to[1]}`, [at(e.from), at(e.to)])
        }
        return {tree: {kind: "segments", pairs: [...latest.values()], width: 0.045 * size, color: colors.accent, opacity: 0.6}}
    }, [showTree, timeline, step, at, size, colors])

    // anytime planner는 개선된 경로를 여러 번 발표한다 — 현재 step 까지의 최신 경로를 그린다.
    const published = useMemo(() => {
        const paths = timeline.paths.filter((p) => p.step <= step)
        return paths.length > 0 ? paths[paths.length - 1].path : null
    }, [timeline, step])
    const lines = useMemo<Layers>(() => {
        const trail = timeline.robot.filter((r) => r.step <= step).map((r) => at(r.cell))
        return {
            shadow: shadowCells && {kind: "cells", cells: shadowCells, color: colors.muted, opacity: 0.22},
            overlay: overlayPath && {
                kind: "line", points: overlayPath.map(at), width: 0.12 * size, dash: [0.5 * size, 0.35 * size],
                color: colors.muted,
            },
            path: published && {kind: "line", points: (truePath ?? published).map(at), width: 0.2 * size, color: PATH_COLOR},
            trail: {kind: "line", points: trail, width: 0.16 * size, color: colors.accent2},
        }
        // eslint-disable-next-line react-hooks/exhaustive-deps
    }, [published, truePath, overlayPath, shadowCells, executed ? step : 0, timeline, at, size, colors])

    const ends = useMemo<Layers>(() => ({
        start: start && {kind: "areas", polygons: [circle(at(start), 0.34 * size)], color: colors.accent},
        goal: goal && {kind: "flag", at: at(goal), size, color: PATH_COLOR},
        // heading까지 계획하는 planner는 footprint가 셀보다 조금 크다.
        wanted: goalPose && {kind: "robot", pose: goalPose, length: 1.2 * size, color: PATH_COLOR, ghost: true},
    }), [start?.[0], start?.[1], goal?.[0], goal?.[1], goalPose, at, size, colors])

    const robot = useMemo<Layers>(() => ({
        robot: robotPose && {kind: "robot", pose: robotPose, length: (goalPose ? 1.2 : 0.95) * size},
    }), [robotPose, goalPose, size])

    const toCell = (move?: (cell: Cell) => void) => move && (([x, y]: XY) => {
        const [row, col] = worldToCellIndex(map, x, y)
        move([clamp(row, map.height - 1), clamp(col, map.width - 1)])
    })
    const edit: Edit | undefined = onPaintCell || onMoveStart || onMoveGoal ? {
        occupied: paintOccupied ?? map.occupied,
        onPaintCell,
        handles: [
            ...(start ? [{at: at(start), onMove: toCell(onMoveStart)}] : []),
            ...(goal ? [{at: at(goal), onMove: toCell(onMoveGoal)}] : []),
        ],
    } : undefined

    return <Field ground={ground} width={panel} label={label} edit={edit}
                  layers={{...search, ...tree, ...lines, ...walls, ...ends, ...robot}}/>
}

export default GridField
