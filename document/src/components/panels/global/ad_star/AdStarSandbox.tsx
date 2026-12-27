import {useMemo, useState} from "react";
import CanvasFigure, {modalCanvasSize} from "../../../CanvasFigure";
import TracePlayer from "../../../player/TracePlayer";
import ParamSlider from "../../../player/ParamSlider";
import {runADStar} from "../../../../libs/algorithms/ad_star";
import {runDStarLite} from "../../../../libs/algorithms/dstar_lite";
import {buildGridTimeline, Cell} from "../../../../libs/trace/timeline";
import {GridMap} from "../../../../libs/grid";
import {useTr} from "../../../../libs/i18n";
import cn from "../../../../libs/cn";
import {
    scatterMap, SCATTER_GOAL, SCATTER_START,
    trapMap, TRAP_GOAL, TRAP_START,
} from "../dstar_lite/presets";

type Preset = "scattered" | "trap";
const PRESETS: Record<Preset, {map: () => GridMap; start: Cell; goal: Cell}> = {
    scattered: {map: scatterMap, start: SCATTER_START, goal: SCATTER_GOAL},
    trap: {map: trapMap, start: TRAP_START, goal: TRAP_GOAL},
};

// 주행 전체의 확장 수. D* Lite는 path_found를 도착 후 한 번만 내보내고, 첫 계획은
// 벽을 모르는 상태라 두 알고리즘이 같으므로 전체끼리 비교한다.
const totalExpansions = (events: ReturnType<typeof runADStar>): number =>
    events.filter(ev => ev.event === "node_expanded").length

const AdScene = ({panel = 640}: {panel?: number}) => {
    const t = useTr()
    const [preset, setPreset] = useState<Preset>("trap")
    const [map, setMap] = useState<GridMap>(trapMap)
    const [start, setStart] = useState<Cell>(TRAP_START)
    const [goal, setGoal] = useState<Cell>(TRAP_GOAL)
    const [epsStart, setEpsStart] = useState(2.5)

    const applyPreset = (p: Preset) => {
        setPreset(p)
        setMap(PRESETS[p].map())
        setStart(PRESETS[p].start)
        setGoal(PRESETS[p].goal)
    }

    const events = useMemo(
        () => runADStar({map, start, goal, epsStart, epsFinal: 1, epsStep: 0.5, sensorRadius: 3}),
        [map, start, goal, epsStart],
    )
    const timeline = useMemo(() => buildGridTimeline(events), [events])
    const adTotal = useMemo(() => totalExpansions(events), [events])
    const dliteTotal = useMemo(
        () => totalExpansions(runDStarLite({map, start, goal, sensorRadius: 3}).events),
        [map, start, goal],
    )

    const publications = timeline.paths.length
    const replans = timeline.metrics?.replan_count ?? 0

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
            onReset={() => applyPreset(preset)}
            onMoveStart={moveEndpoint(setStart)}
            onMoveGoal={moveEndpoint(setGoal)}
            footer={
                <div className="flex flex-col items-center gap-1.5">
                    <div className="flex items-center justify-center gap-1.5 text-xs text-muted flex-wrap">
                        {(Object.keys(PRESETS) as Preset[]).map((p) => (
                            <button key={p} type="button" onClick={() => applyPreset(p)}
                                    className={cn(
                                        "px-2 py-0.5 rounded border",
                                        preset === p
                                            ? "border-[var(--accent)] text-[var(--accent)] font-semibold"
                                            : "border-border hover:bg-surface",
                                    )}>
                                {p}
                            </button>
                        ))}
                        <span className="mx-1" aria-hidden="true">·</span>
                        <ParamSlider label="ε₀" value={epsStart} min={1} max={5} step={0.25} onCommit={setEpsStart}/>
                    </div>
                    <div className="text-xs text-muted text-center tabular-nums">
                        {t("expansions over the whole drive: AD*", "주행 전체 확장 수: AD*")}{" "}
                        <span className="font-semibold" style={{color: "var(--accent)"}}>{adTotal}</span>
                        {" vs "}D* Lite{" "}
                        <span className="font-semibold">{dliteTotal}</span>
                        {" · "}{t("publications", "publish")}{" "}
                        <span className="font-semibold" style={{color: "var(--accent)"}}>{publications}</span>
                        {" · "}replan{" "}
                        <span className="font-semibold" style={{color: "var(--accent)"}}>{replans}</span>
                    </div>
                </div>
            }
        />
    )
}

const AdStarSandbox = () => {
    const t = useTr()
    return <CanvasFigure
        label={t(
            "Live AD* on the same unknown maps as D* Lite. Each time a wall is found, ε goes back up for a quick provisional plan and is then lowered again",
            "live AD*. D* Lite와 같은 모르는 지도를 주행한다. 벽을 발견할 때마다 ε을 다시 올려 임시 계획을 빨리 얻고, 이어서 ε을 줄여 간다",
        )}
        tight bodyClassName="w-fit" className="w-full"
        modal={<AdScene panel={Math.min(modalCanvasSize(1).width, 960)}/>}
    >
        <AdScene panel={640}/>
    </CanvasFigure>
}

export default AdStarSandbox
