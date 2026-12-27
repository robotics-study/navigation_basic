import {useMemo, useState} from "react";
import CanvasFigure, {modalCanvasSize} from "../../../CanvasFigure";
import TracePlayer from "../../../player/TracePlayer";
import {runVisibilityAStar} from "../../../../libs/algorithms/visibility_astar";
import {runThetaStar} from "../../../../libs/algorithms/theta_star";
import {buildGridTimeline, Cell} from "../../../../libs/trace/timeline";
import {GridMap} from "../../../../libs/grid";
import {useTr} from "../../../../libs/i18n";
import {PATH_COLOR} from "../../../../libs/useTheme";
import cn from "../../../../libs/cn";
import {SLAB_GOAL, SLAB_START, slabsMap} from "./presets";

// live Visibility A* sandbox. 같은 문제의 Theta* 경로(점선)를 겹쳐, 부모 chain에
// 갇힌 any-angle 근사와 visibility graph 최적의 차이를 비용 숫자로 비교한다.
const VisibilityScene = ({panel = 640}: {panel?: number}) => {
    const t = useTr()
    const [map, setMap] = useState<GridMap>(slabsMap)
    const [start, setStart] = useState<Cell>(SLAB_START)
    const [goal, setGoal] = useState<Cell>(SLAB_GOAL)
    const [showTheta, setShowTheta] = useState(true)

    const timeline = useMemo(
        () => buildGridTimeline(runVisibilityAStar({map, start, goal, heuristicWeight: 1})),
        [map, start, goal],
    )
    const theta = useMemo(() => {
        const tl = buildGridTimeline(runThetaStar({map, start, goal, heuristicWeight: 1}))
        return {path: tl.path, cost: tl.metrics?.path_cost ?? 0}
    }, [map, start, goal])
    const visCost = timeline.metrics?.path_cost ?? 0
    const losChecks = timeline.metrics?.los_checks ?? 0

    const paintCell = (row: number, col: number, occupied: boolean) => {
        setMap((prev) => {
            const next = {...prev, occupied: [...prev.occupied]}
            next.occupied[row * prev.width + col] = occupied
            return next
        })
    }
    const moveEndpoint = (setter: (c: Cell) => void) => (c: Cell) => {
        if (map.occupied[c[0] * map.width + c[1]]) return
        setter(c)
    }

    return (
        <TracePlayer
            map={map} timeline={timeline} start={start} goal={goal} panel={panel}
            overlayPath={showTheta ? theta.path : undefined}
            onPaintCell={paintCell}
            onReset={() => { setMap(slabsMap()); setStart(SLAB_START); setGoal(SLAB_GOAL) }}
            onMoveStart={moveEndpoint(setStart)}
            onMoveGoal={moveEndpoint(setGoal)}
            footer={
                <div className="flex flex-col items-center gap-1.5">
                    <div className="flex items-center justify-center gap-1.5 text-xs text-muted flex-wrap tabular-nums">
                        <button type="button" onClick={() => setShowTheta((v) => !v)}
                                className={cn(
                                    "px-2 py-0.5 rounded border",
                                    showTheta
                                        ? "border-[var(--accent)] text-[var(--accent)] font-semibold"
                                        : "border-border hover:bg-surface",
                                )}>
                            {t("Theta* path overlay", "Theta* 경로 overlay")}
                        </button>
                        <span>
                            Visibility A*{" "}
                            <span className="font-semibold" style={{color: PATH_COLOR}}>
                                {visCost.toFixed(2)}
                            </span>
                            {" vs "}Theta*{" "}
                            <span className="font-semibold">{theta.cost.toFixed(2)}</span>
                        </span>
                    </div>
                    <div className="text-xs text-muted text-center tabular-nums">
                        {t("LOS checks", "LOS 검사")}{" "}
                        <span className="font-semibold">{losChecks}</span>
                        {" · "}
                        {t("drag cells to draw walls · drag the endpoints",
                            "셀을 드래그해 벽을 그리고, 끝점을 끌 수 있다")}
                    </div>
                </div>
            }
        />
    )
}

const VisibilitySandbox = () => {
    const t = useTr()
    return <CanvasFigure
        label={t(
            "Live Visibility A* on staggered slabs. It needs few expansions, and its path is shorter than the dashed Theta* path, which turns at a worse cell",
            "엇갈린 슬래브에서 실행하는 live Visibility A*. 확장 수가 적고, 점선으로 겹친 Theta*보다 짧은 경로를 찾는다. Theta*는 덜 좋은 셀에서 꺾는다",
        )}
        tight bodyClassName="w-fit" className="w-full"
        modal={<VisibilityScene panel={Math.min(modalCanvasSize(1).width, 960)}/>}
    >
        <VisibilityScene panel={640}/>
    </CanvasFigure>
}

export default VisibilitySandbox
