import {useMemo, useState} from "react";
import CanvasFigure, {modalCanvasSize} from "../../../CanvasFigure";
import TracePlayer from "../../../player/TracePlayer";
import ParamSlider from "../../../player/ParamSlider";
import {runABITStar} from "../../../../libs/algorithms/abit_star";
import {Point} from "../../../../libs/algorithms/sampling_space";
import {buildGridTimeline, Cell} from "../../../../libs/trace/timeline";
import {GridMap} from "../../../../libs/grid";
import {useTr} from "../../../../libs/i18n";
import {PATH_COLOR} from "../../../../libs/useTheme";
import {
    ABIT_BATCH_SIZE, ABIT_GAMMA, ABIT_GOAL, ABIT_INFLATION,
    ABIT_INFLATION_FINAL, ABIT_START, ABIT_TRUNCATION, wedgeMap,
} from "./presets";

// live ABIT* sandbox. 같은 sample 위에서 un-inflated 기준선(inflation 1, truncation 1,
// 곧 BIT*)을 함께 돌려, 세운 edge 수(= 통과한 collision checking)와 최종 비용을 나란히 보여준다.
// ABIT*는 팽창된 heuristic으로 goal 쪽을 먼저 훑고 truncation으로 마지막 비싼 검사를
// 건너뛰므로, 거의 같은 비용을 훨씬 적은 edge로 얻는다.
const cellToWorld = (map: GridMap, c: Cell): Point =>
    [map.originX + (c[1] + 0.5) * map.resolution,
     map.originY + (map.height - 1 - c[0] + 0.5) * map.resolution]

const AbitStarScene = ({panel = 640}: {panel?: number}) => {
    const t = useTr()
    const [map, setMap] = useState<GridMap>(wedgeMap)
    const [start, setStart] = useState<Point>(ABIT_START)
    const [goal, setGoal] = useState<Point>(ABIT_GOAL)
    const [maxBatches, setMaxBatches] = useState(6)
    const [seed, setSeed] = useState(2)

    const common = {
        map, start, goal, batchSize: ABIT_BATCH_SIZE, maxBatches, gamma: ABIT_GAMMA, seed,
    }
    const timeline = useMemo(
        () => buildGridTimeline(runABITStar({
            ...common, inflationFactor: ABIT_INFLATION,
            inflationFinal: ABIT_INFLATION_FINAL, truncationFactor: ABIT_TRUNCATION,
        })),
        [map, start, goal, maxBatches, seed],
    )
    // 같은 sample·예산의 un-inflated 기준선: inflation·truncation을 모두 1 로 두면 batch마다
    // ABIT*가 정확히 BIT*로 환원된다.
    const bit = useMemo(() => {
        const tl = buildGridTimeline(runABITStar({
            ...common, inflationFactor: 1, inflationFinal: 1, truncationFactor: 1,
        }))
        return {edges: tl.edges.length, cost: tl.metrics?.path_cost,
                success: tl.success !== false && tl.paths.length > 0}
    }, [map, start, goal, maxBatches, seed])
    const cost = timeline.metrics?.path_cost
    const success = timeline.success !== false && timeline.paths.length > 0
    const abitEdges = timeline.edges.length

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
            onPaintCell={paintCell}
            onMoveStart={moveEndpoint(setStart)}
            onMoveGoal={moveEndpoint(setGoal)}
            onReset={() => {
                setMap(wedgeMap())
                setStart(ABIT_START)
                setGoal(ABIT_GOAL)
            }}
            footer={
                <div className="flex flex-col items-center gap-1.5">
                    <div className="flex items-center justify-center gap-1.5 text-xs text-muted flex-wrap tabular-nums">
                        <ParamSlider label={t("batches", "batch")} value={maxBatches} min={1} max={10} step={1} onCommit={setMaxBatches}/>
                        <button type="button" onClick={() => setSeed((s) => s + 1)}
                                className="px-2 py-0.5 rounded border border-border hover:bg-surface">
                            {t("resample", "다시 뽑기")}
                        </button>
                    </div>
                    <div className="text-xs text-muted text-center tabular-nums">
                        <InfoRow success={success} cost={cost} abitEdges={abitEdges} bit={bit}
                                 start={start} goal={goal} t={t}/>
                    </div>
                </div>
            }
        />
    )
}

const InfoRow = ({success, cost, abitEdges, bit, start, goal, t}: {
    success: boolean; cost?: number; abitEdges: number;
    bit: {edges: number; cost?: number; success: boolean};
    start: Point; goal: Point;
    t: (en: string, ko: string) => string;
}) => (
    <>
        {success
            ? <>
                ABIT*{" "}
                <span className="font-semibold">{abitEdges}</span>
                {" " + t("edges", "edge") + " · "}
                <span className="font-semibold" style={{color: PATH_COLOR}}>
                    {cost?.toFixed(2)}
                </span>
            </>
            : <span className="font-semibold">{t("no path", "경로 없음")}</span>}
        {" vs BIT* "}
        <span className="font-semibold">{bit.edges}</span>
        {" " + t("edges", "edge") + " · "}
        <span className="font-semibold">
            {bit.success ? bit.cost?.toFixed(2) : t("no path", "경로 없음")}
        </span>
        {" · "}
        {t("straight-line bound", "직선 하한")}{" "}
        <span className="font-semibold">
            {Math.hypot(goal[0] - start[0], goal[1] - start[1]).toFixed(2)}
        </span>
    </>
)

const AbitStarSandbox = () => {
    const t = useTr()
    return <CanvasFigure
        label={t(
            "ABIT* vs an un-inflated BIT* baseline with the same seed. The inflated heuristic searches toward the goal first, and truncation skips edges that would barely improve the path. ABIT* reaches nearly the same cost with fewer edges, and the gap widens with more batches",
            "같은 seed로 돌린 ABIT* vs inflation이 없는 BIT*. inflated heuristic은 goal 쪽을 먼저 탐색하고, truncation은 거의 개선되지 않는 edge를 건너뛴다. 그래서 ABIT*는 거의 같은 비용을 더 적은 edge로 얻는다. batch가 늘수록 격차가 벌어진다",
        )}
        tight bodyClassName="w-fit" className="w-full"
        modal={<AbitStarScene panel={Math.min(modalCanvasSize(1).width, 960)}/>}
    >
        <AbitStarScene panel={640}/>
    </CanvasFigure>
}

export default AbitStarSandbox
