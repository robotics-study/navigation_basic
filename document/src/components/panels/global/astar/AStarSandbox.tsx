import {useMemo, useState} from "react";
import CanvasFigure, {modalCanvasSize} from "../../../CanvasFigure";
import TracePlayer from "../../../player/TracePlayer";
import ParamSlider from "../../../player/ParamSlider";
import {runAStar} from "../../../../libs/algorithms/astar";
import {buildGridTimeline, Cell} from "../../../../libs/trace/timeline";
import {GridMap} from "../../../../libs/grid";
import {useTr} from "../../../../libs/i18n";
import cn from "../../../../libs/cn";
import {pocketMap, SANDBOX_GOAL, SANDBOX_START} from "./presets";


export const SandboxScene = ({panel = 640}: {panel?: number}) => {
    const t = useTr()
    const [map, setMap] = useState<GridMap>(pocketMap)
    const [start, setStart] = useState<Cell>(SANDBOX_START)
    const [goal, setGoal] = useState<Cell>(SANDBOX_GOAL)
    const [weight, setWeight] = useState(1)
    const [connectivity, setConnectivity] = useState<4 | 8>(8)

    const timeline = useMemo(
        () => buildGridTimeline(runAStar({map, start, goal, heuristicWeight: weight, connectivity})),
        [map, start, goal, weight, connectivity],
    )

    const paintCell = (row: number, col: number, occupied: boolean) => {
        setMap((prev) => {
            const next = {...prev, occupied: [...prev.occupied]}
            next.occupied[row * prev.width + col] = occupied
            return next
        })
    }
    const moveEndpoint = (setter: (c: Cell) => void) => (c: Cell) => {
        // 벽 위로는 옮길 수 없다.
        if (map.occupied[c[0] * map.width + c[1]]) return
        setter(c)
    }

    return (
        <TracePlayer
            map={map} timeline={timeline} start={start} goal={goal} panel={panel}
            onPaintCell={paintCell}
            onReset={() => { setMap(pocketMap()); setStart(SANDBOX_START); setGoal(SANDBOX_GOAL) }}
            onMoveStart={moveEndpoint(setStart)}
            onMoveGoal={moveEndpoint(setGoal)}
            footer={
                <div className="flex flex-col items-center gap-1.5">
                    <div className="flex items-center justify-center gap-1.5 text-xs text-muted flex-wrap">
                        <ParamSlider label="w" value={weight} min={0} max={3} step={0.25} onCommit={setWeight}/>
                        <span className="font-semibold">
                            {weight === 0 ? "Dijkstra" : weight === 1 ? "A*"
                                : weight < 1 ? t("under-weighted", "가중치 1 미만")
                                : t("weighted (greedier)", "weighted (더 greedy)")}
                        </span>
                        <span className="mx-1" aria-hidden="true">·</span>
                        {([4, 8] as const).map((c) => (
                            <button key={c} type="button" onClick={() => setConnectivity(c)}
                                    className={cn(
                                        "px-2 py-0.5 rounded border tabular-nums",
                                        connectivity === c
                                            ? "border-[var(--accent)] text-[var(--accent)] font-semibold"
                                            : "border-border hover:bg-surface",
                                    )}>
                                {c}-conn
                            </button>
                        ))}
                    </div>
                    <div className="text-xs text-muted text-center">
                        {t("drag cells to draw walls · drag the endpoints to move start/goal",
                            "셀을 드래그해 벽을 그리고, 원을 끌어 시작/목표를 옮길 수 있다")}
                    </div>
                </div>
            }
        />
    )
}

const AStarSandbox = () => {
    const t = useTr()
    return <CanvasFigure
        label={t(
            "Live A* sandbox with f = g + w·h. Compare how many cells Dijkstra (w = 0), A* (w = 1), and weighted A* (w > 1) expand on the same problem",
            "live A* sandbox (f = g + w·h). 같은 문제에서 Dijkstra (w = 0), A* (w = 1), weighted A* (w > 1)가 각각 몇 칸을 확장하는지 비교할 수 있다",
        )}
        tight
        bodyClassName="w-fit"
        className="w-full"
        modal={<SandboxScene panel={Math.min(modalCanvasSize(1).width, 960)}/>}
    >
        <SandboxScene panel={640}/>
    </CanvasFigure>
}

export default AStarSandbox
