import {useMemo, useState} from "react";
import CanvasFigure, {modalCanvasSize} from "../../../CanvasFigure";
import TracePlayer from "../../../player/TracePlayer";
import ParamSlider from "../../../player/ParamSlider";
import {runInformedRRTStar} from "../../../../libs/algorithms/informed_rrt_star";
import {runRRTStar} from "../../../../libs/algorithms/rrt_star";
import {Point} from "../../../../libs/algorithms/sampling_space";
import {buildGridTimeline, Cell} from "../../../../libs/trace/timeline";
import {GridMap} from "../../../../libs/grid";
import {useTr} from "../../../../libs/i18n";
import {PATH_COLOR} from "../../../../libs/useTheme";
import cn from "../../../../libs/cn";
import {OPEN_GOAL, OPEN_START, openEllipseMap} from "./presets";


const cellToWorld = (map: GridMap, c: Cell): Point =>
    [map.originX + (c[1] + 0.5) * map.resolution,
     map.originY + (map.height - 1 - c[0] + 0.5) * map.resolution]

const InformedRrtStarScene = ({panel = 640}: {panel?: number}) => {
    const t = useTr()
    const [map, setMap] = useState<GridMap>(openEllipseMap)
    const [start, setStart] = useState<Point>(OPEN_START)
    const [goal, setGoal] = useState<Point>(OPEN_GOAL)
    const [budget, setBudget] = useState(1000)
    const [seed, setSeed] = useState(3)
    const [showRrtStar, setShowRrtStar] = useState(true)

    const timeline = useMemo(
        () => buildGridTimeline(runInformedRRTStar({
            map, start, goal, maxIterations: budget, stepSize: 0.5,
            goalBias: 0.05, goalTolerance: 0.3, neighborRadius: 1.5,
            radiusMode: "fixed", rggGamma: 2, seed,
        })),
        [map, start, goal, budget, seed],
    )
    // 같은 seed·예산의 RRT* — 균일 sample이라 첫 해 이후에도 맵 전체를 뒤진다.
    const rrtStar = useMemo(() => {
        const tl = buildGridTimeline(runRRTStar({
            map, start, goal, maxIterations: budget, stepSize: 0.5,
            goalBias: 0.05, goalTolerance: 0.3, neighborRadius: 1.5,
            radiusMode: "fixed", rggGamma: 2, seed,
        }))
        return {path: tl.path, cost: tl.metrics?.path_cost,
                success: tl.success !== false && tl.paths.length > 0}
    }, [map, start, goal, budget, seed])
    const cost = timeline.metrics?.path_cost
    const success = timeline.success !== false && timeline.paths.length > 0

    const paintCell = (row: number, col: number, occupied: boolean) => {
        setMap((prev) => {
            const next = {...prev, occupied: [...prev.occupied]}
            next.occupied[row * prev.width + col] = occupied
            return next
        })
    }
    const moveEndpoint = (setter: (p: Point) => void) => (c: Cell) => {
        if (map.occupied[c[0] * map.width + c[1]]) return
        setter(cellToWorld(map, c))
    }

    return (
        <TracePlayer
            map={map} timeline={timeline} panel={panel}
            start={[start[0], start[1]]} goal={[goal[0], goal[1]]}
            showTree
            overlayPath={showRrtStar && rrtStar.success ? rrtStar.path : undefined}
            onPaintCell={paintCell}
            onMoveStart={moveEndpoint(setStart)}
            onMoveGoal={moveEndpoint(setGoal)}
            onReset={() => {
                setMap(openEllipseMap())
                setStart(OPEN_START)
                setGoal(OPEN_GOAL)
            }}
            footer={
                <div className="flex flex-col items-center gap-1.5">
                    <div className="flex items-center justify-center gap-1.5 text-xs text-muted flex-wrap tabular-nums">
                        <ParamSlider label={t("iters", "반복")} value={budget} min={300} max={3000} step={100} onCommit={setBudget}/>
                        <button type="button" onClick={() => setShowRrtStar((v) => !v)}
                                className={cn(
                                    "px-2 py-0.5 rounded border",
                                    showRrtStar
                                        ? "border-[var(--accent)] text-[var(--accent)] font-semibold"
                                        : "border-border hover:bg-surface",
                                )}>
                            {t("RRT* overlay", "RRT* overlay")}
                        </button>
                        <button type="button" onClick={() => setSeed((s) => s + 1)}
                                className="px-2 py-0.5 rounded border border-border hover:bg-surface">
                            {t("regrow", "다시 키우기")}
                        </button>
                    </div>
                    <div className="text-xs text-muted text-center tabular-nums">
                        {success
                            ? <>
                                Informed{" "}
                                <span className="font-semibold" style={{color: PATH_COLOR}}>
                                    {cost?.toFixed(2)}
                                </span>
                            </>
                            : <span className="font-semibold">{t("no path", "경로 없음")}</span>}
                        {" vs RRT* "}
                        <span className="font-semibold">
                            {rrtStar.success ? rrtStar.cost?.toFixed(2) : t("fail", "실패")}
                        </span>
                        {" · "}
                        {t("straight-line bound", "직선 하한")}{" "}
                        <span className="font-semibold">
                            {Math.hypot(goal[0] - start[0], goal[1] - start[1]).toFixed(2)}
                        </span>
                    </div>
                </div>
            }
        />
    )
}

const InformedRrtStarSandbox = () => {
    const t = useTr()
    return <CanvasFigure
        label={t(
            "Informed RRT*. After the first solution, samples come only from the start–goal ellipse, so the red path ends at a lower cost than the dashed RRT* path at the same seed and budget",
            "Informed RRT*. 첫 해가 나온 뒤에는 start–goal 타원 안에서만 sample을 뽑는다. 그래서 같은 seed·예산의 점선 RRT* 경로보다 빨간 경로의 비용이 낮다",
        )}
        tight bodyClassName="w-fit" className="w-full"
        modal={<InformedRrtStarScene panel={Math.min(modalCanvasSize(1).width, 960)}/>}
    >
        <InformedRrtStarScene panel={640}/>
    </CanvasFigure>
}

export default InformedRrtStarSandbox
