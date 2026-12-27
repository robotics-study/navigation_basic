import {useMemo, useState} from "react";
import CanvasFigure, {modalCanvasSize} from "../../../CanvasFigure";
import TracePlayer from "../../../player/TracePlayer";
import {runBFS} from "../../../../libs/algorithms/bfs";
import {buildGridTimeline, Cell} from "../../../../libs/trace/timeline";
import {GridMap} from "../../../../libs/grid";
import {useTr} from "../../../../libs/i18n";
import cn from "../../../../libs/cn";
import {roomsMap, ROOMS_GOAL, ROOMS_START} from "./presets";

// live BFS sandbox — FIFO frontier가 hop 동심원으로 번지는 것을 본다.
// 벽을 그리고 시작/목표를 끌면 즉시 재탐색한다.
const BfsScene = ({panel = 640}: {panel?: number}) => {
    const t = useTr()
    const [map, setMap] = useState<GridMap>(roomsMap)
    const [start, setStart] = useState<Cell>(ROOMS_START)
    const [goal, setGoal] = useState<Cell>(ROOMS_GOAL)
    const [connectivity, setConnectivity] = useState<4 | 8>(8)

    const timeline = useMemo(
        () => buildGridTimeline(runBFS({map, start, goal, connectivity})),
        [map, start, goal, connectivity],
    )
    const hops = timeline.path.length > 0 ? timeline.path.length - 1 : null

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
            onPaintCell={paintCell}
            onReset={() => { setMap(roomsMap()); setStart(ROOMS_START); setGoal(ROOMS_GOAL) }}
            onMoveStart={moveEndpoint(setStart)}
            onMoveGoal={moveEndpoint(setGoal)}
            footer={
                <div className="flex flex-col items-center gap-1.5">
                    <div className="flex items-center justify-center gap-1.5 text-xs text-muted flex-wrap">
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
                        {hops !== null && (
                            <span className="tabular-nums">
                                {t("hops", "hop 수")}{" "}
                                <span className="font-semibold" style={{color: "var(--accent)"}}>{hops}</span>
                            </span>
                        )}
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

const BfsSandbox = () => {
    const t = useTr()
    return <CanvasFigure
        label={t(
            "Live BFS. The frontier expands in concentric hop rings, with no preferred direction. The returned path has the fewest edges, which is not always the lowest cost",
            "live BFS. frontier가 방향 구분 없이 hop 동심원으로 퍼진다. 반환한 경로는 edge 수가 최소지만 비용까지 최소라는 보장은 없다",
        )}
        tight bodyClassName="w-fit" className="w-full"
        modal={<BfsScene panel={Math.min(modalCanvasSize(1).width, 960)}/>}
    >
        <BfsScene panel={640}/>
    </CanvasFigure>
}

export default BfsSandbox
