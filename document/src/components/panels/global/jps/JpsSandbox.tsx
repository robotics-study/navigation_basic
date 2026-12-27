import {useMemo, useState} from "react";
import CanvasFigure, {modalCanvasSize} from "../../../CanvasFigure";
import TracePlayer from "../../../player/TracePlayer";
import {runJPS} from "../../../../libs/algorithms/jps";
import {runAStar} from "../../../../libs/algorithms/astar";
import {buildGridTimeline, Cell} from "../../../../libs/trace/timeline";
import {emptyGrid, GridMap} from "../../../../libs/grid";
import {useTr} from "../../../../libs/i18n";
import cn from "../../../../libs/cn";

// JPS 전용: 넓은 홀에 짧은 벽 토막 몇 개. 대칭 경로가 지천으로 깔린 맵이라
// A*는 수백 칸을 확장하고 JPS는 jump point 몇 개만 짚는다.
export const HALL_N = 24;
export const HALL_START: Cell = [21, 2];
export const HALL_GOAL: Cell = [2, 21];

export function hallMap(): GridMap {
    const map = emptyGrid("jps_hall", HALL_N, HALL_N)
    const set = (r: number, c: number) => { map.occupied[r * HALL_N + c] = true }
    for (let c = 6; c <= 10; c++) set(15, c)
    for (let r = 6; r <= 10; r++) set(r, 13)
    for (let c = 16; c <= 19; c++) set(9, c)
    return map
}

const JpsScene = ({panel = 640}: {panel?: number}) => {
    const t = useTr()
    const [map, setMap] = useState<GridMap>(hallMap)
    const [start, setStart] = useState<Cell>(HALL_START)
    const [goal, setGoal] = useState<Cell>(HALL_GOAL)
    const [showAstar, setShowAstar] = useState(true)

    const timeline = useMemo(
        () => buildGridTimeline(runJPS({map, start, goal})),
        [map, start, goal],
    )
    const astar = useMemo(() => {
        const tl = buildGridTimeline(
            runAStar({map, start, goal, heuristicWeight: 1, connectivity: 8}))
        return {expanded: tl.metrics?.expanded_nodes ?? 0, cells: tl.expanded.map((e) => e.cell)}
    }, [map, start, goal])
    const jpsExpanded = timeline.metrics?.expanded_nodes ?? 0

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
            showTree
            shadowCells={showAstar ? astar.cells : undefined}
            onPaintCell={paintCell}
            onReset={() => { setMap(hallMap()); setStart(HALL_START); setGoal(HALL_GOAL) }}
            onMoveStart={moveEndpoint(setStart)}
            onMoveGoal={moveEndpoint(setGoal)}
            footer={
                <div className="flex flex-col items-center gap-1.5">
                    <div className="flex items-center justify-center gap-1.5 text-xs text-muted flex-wrap tabular-nums">
                        <button type="button" onClick={() => setShowAstar((v) => !v)}
                                className={cn(
                                    "px-2 py-0.5 rounded border",
                                    showAstar
                                        ? "border-[var(--accent)] text-[var(--accent)] font-semibold"
                                        : "border-border hover:bg-surface",
                                )}>
                            {t("A* expansions shadow", "A* 확장 영역 overlay")}
                        </button>
                        <span>
                            {t("expanded", "확장")}: JPS{" "}
                            <span className="font-semibold" style={{color: "var(--accent)"}}>
                                {jpsExpanded}
                            </span>
                            {" vs "}A*{" "}
                            <span className="font-semibold">{astar.expanded}</span>
                        </span>
                    </div>
                    <div className="text-xs text-muted text-center">
                        {t("straight tree edges are jumps · drag walls and endpoints",
                            "트리의 직선이 jump다. 벽과 끝점을 끌 수 있다")}
                    </div>
                </div>
            }
        />
    )
}

const JpsSandbox = () => {
    const t = useTr()
    return <CanvasFigure
        label={t(
            "Live JPS in an open hall. The gray shadow shows the cells A* expands. JPS expands only the few jump points its scans return",
            "넓은 홀에서 실행하는 live JPS. 회색 그림자는 A*가 확장하는 셀이다. JPS는 스캔에서 찾은 몇 개의 jump point만 확장한다",
        )}
        tight bodyClassName="w-fit" className="w-full"
        modal={<JpsScene panel={Math.min(modalCanvasSize(1).width, 960)}/>}
    >
        <JpsScene panel={640}/>
    </CanvasFigure>
}

export default JpsSandbox
