import {ReactNode, useEffect, useMemo, useRef, useState} from "react";
import {cellCenterWorld, GridMap} from "../../libs/grid";
import {Cell, GridTimeline, pathSampler} from "../../libs/trace/timeline";
import GridField from "./GridField";
import {PATH_COLOR} from "../../libs/useTheme";
import {useTr} from "../../libs/i18n";
import cn from "../../libs/cn";

// 타임라인 전체를 도는 목표 시간. 이벤트 수와 무관하게 체감 속도를 맞춘다 (고정 배속).
const BASE_DURATION_MS = 3000;
const TICK_MS = 30;
// 탐색이 끝나면 로봇이 찾은 경로를 주행해 보인다.
const DRIVE_MS = 2600;

interface TracePlayerProps {
    map: GridMap;
    timeline: GridTimeline;
    start?: Cell;
    goal?: Cell;
    // 연속 상태 planner 용 시작/목표 pose (θ 포함). 없으면 경로 양끝에서 유도한다.
    startPose?: [number, number, number];
    goalPose?: [number, number, number];
    // heading까지 계획하는 planner. 목표 자세를 비쳐 보이는 로봇으로 함께 그린다.
    vehicle?: boolean;
    panel?: number;
    showTree?: boolean;
    overlayPath?: Cell[];
    truePath?: Cell[];
    shadowCells?: Cell[];
    autoPlay?: boolean;
    // sandbox 상호작용 passthrough — 입력이 바뀌면 부모가 timeline을 새로 만든다.
    onPaintCell?: (row: number, col: number, occupied: boolean) => void;
    // 페인팅 붓의 점유 기준 (lifelong replanner sandbox용, GridField 참조).
    paintOccupied?: boolean[];
    onMoveStart?: (cell: Cell) => void;
    onMoveGoal?: (cell: Cell) => void;
    // 맵/시작/목표를 preset 초기값으로 되돌린다. 있으면 리셋 버튼이 붙는다.
    onReset?: () => void;
    // 플레이어 아래 추가 컨트롤 (heuristic 버튼 등).
    footer?: ReactNode;
}

const Btn = ({onClick, label, children, active}: {
    onClick: () => void; label: string; children: ReactNode; active?: boolean
}) => (
    <button type="button" onClick={onClick} aria-label={label}
            className={cn(
                "px-1.5 py-1 rounded border border-border hover:bg-surface leading-none",
                active && "border-[var(--accent)] text-[var(--accent)]",
            )}>
        {children}
    </button>
)

const TracePlayer = ({
                         map, timeline, start, goal, startPose, goalPose, vehicle = false,
                         panel = 640, showTree, overlayPath, truePath,
                         shadowCells, autoPlay = true,
                         onPaintCell, paintOccupied, onMoveStart, onMoveGoal, onReset, footer,
                     }: TracePlayerProps) => {
    const t = useTr()
    const [step, setStep] = useState(autoPlay ? 0 : timeline.steps)
    const [playing, setPlaying] = useState(autoPlay)
    const timer = useRef<number>()

    // 타임라인이 바뀌면(입력 변경/트레이스 교체) 처음부터 다시 재생한다.
    useEffect(() => {
        setStep(0)
        setPlaying(autoPlay)
    }, [timeline, autoPlay])

    useEffect(() => {
        if (!playing) return
        const perTick = Math.max(1, Math.round(timeline.steps / (BASE_DURATION_MS / TICK_MS)))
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
    }, [playing, timeline])

    const expandedCount = useMemo(
        () => timeline.expanded.filter((e) => e.step <= step).length,
        [timeline, step],
    )
    const sampleCount = useMemo(
        () => timeline.samples.filter((s) => s.step <= step).length,
        [timeline, step],
    )
    // 트리 노드 수 = 서로 다른 자식 vertex 수 + root (rewire 중복 edge는 세지 않는다).
    const treeCount = useMemo(() => {
        const children = new Set<string>()
        for (const e of timeline.edges) {
            if (e.step > step) break
            children.add(`${e.to[0]},${e.to[1]}`)
        }
        return children.size + 1
    }, [timeline, step])
    const finished = step >= timeline.steps
    // anytime planner 대응: 현재 step까지 발표된 최신 경로의 비용을 보여 준다.
    const visiblePath = useMemo(() => {
        let latest: GridTimeline["paths"][number] | null = null
        for (const p of timeline.paths) {
            if (p.step <= step) latest = p
        }
        return latest
    }, [timeline, step])
    const pathShown = visiblePath !== null

    // 탐색 재생이 끝나면 로봇이 찾은 경로를 주행한다. 주행하며 계획하는 planner(D* Lite 등)는 trace에 든
    // 로봇의 움직임을 그대로 따른다.
    const executed = timeline.robot.length > 0
    const sampler = useMemo(() => {
        if (executed) return null
        const states = timeline.continuous
            ? timeline.pathStates
            : (truePath ?? timeline.path).map((c) => cellCenterWorld(map, c))
        return states.length > 1 ? pathSampler(states) : null
    }, [timeline, executed, truePath, map])
    const [drive, setDrive] = useState(0)
    useEffect(() => {
        setDrive(0)
        if (!sampler || !finished) return
        let raf = 0
        if (window.matchMedia("(prefers-reduced-motion: reduce)").matches) {
            setDrive(1)
            return
        }
        const t0 = performance.now()
        const tick = (now: number) => {
            const p = Math.min(1, (now - t0) / DRIVE_MS)
            setDrive(p)
            if (p < 1) raf = requestAnimationFrame(tick)
        }
        raf = requestAnimationFrame(tick)
        return () => cancelAnimationFrame(raf)
    }, [sampler, finished])

    const robotPose = useMemo<[number, number, number] | undefined>(() => {
        const world = (c: Cell) => timeline.continuous ? c : cellCenterWorld(map, c)
        if (executed) {
            const trail = timeline.robot.filter((r) => r.step <= step).slice(-2).map((r) => world(r.cell))
            const at = trail[trail.length - 1] ?? (start && world(start))
            const ahead = trail.length > 1 ? Math.atan2(at[1] - trail[0][1], at[0] - trail[0][0]) : 0
            return at && [at[0], at[1], ahead]
        }
        if (sampler) return finished || !startPose ? sampler.at(finished ? drive * sampler.length : 0) : startPose
        if (startPose || !start) return startPose
        const [x, y] = world(start)
        return [x, y, 0]
    }, [timeline, map, executed, sampler, finished, drive, step, start, startPose])
    const wantedPose = useMemo(
        () => vehicle ? goalPose ?? sampler?.at(sampler.length) : undefined,
        [vehicle, goalPose, sampler],
    )

    const replay = () => {
        setStep(0)
        setPlaying(true)
    }

    return (
        <div className="flex flex-col gap-2 items-center">
            <GridField map={map} panel={panel} timeline={timeline} step={step}
                       label={t("the robot on the map", "지도 위의 로봇")}
                       start={start} goal={goal} showTree={showTree} overlayPath={overlayPath}
                       truePath={truePath} shadowCells={shadowCells}
                       robotPose={robotPose} goalPose={wantedPose}
                       onPaintCell={onPaintCell} paintOccupied={paintOccupied}
                       onMoveStart={onMoveStart} onMoveGoal={onMoveGoal}/>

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
                       aria-label={t("search progress", "탐색 진행")}/>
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

            <div className="text-xs text-muted text-center tabular-nums">
                {/* RRT 계열은 node_expanded 없이 자라므로 sample·트리 수를 대신 보여 준다 */}
                {timeline.expanded.length === 0 && timeline.samples.length > 0
                    ? <>
                        {t("samples", "sample")}{" "}
                        <span className="font-semibold" style={{color: "var(--accent)"}}>{sampleCount}</span>
                        {" · "}{t("tree", "트리")}{" "}
                        <span className="font-semibold">{treeCount}</span>
                    </>
                    : <>
                        {t("expanded", "확장한 노드")}{" "}
                        <span className="font-semibold" style={{color: "var(--accent)"}}>{expandedCount}</span>
                    </>}
                {pathShown && <>
                    {" · "}{t("path cost", "경로 비용")}{" "}
                    <span className="font-semibold" style={{color: PATH_COLOR}}>
                        {visiblePath!.cost.toFixed(2)}
                    </span>
                    {timeline.paths.length > 1 && <>
                        {" · "}{t("solution", "해")}{" "}
                        <span className="tabular-nums">
                            {timeline.paths.filter((p) => p.step <= step).length}/{timeline.paths.length}
                        </span>
                    </>}
                </>}
                {finished && !pathShown && <>
                    {" · "}<span className="font-semibold">{t("no path", "경로 없음")}</span>
                </>}
            </div>

            {footer}
        </div>
    )
}

export default TracePlayer
