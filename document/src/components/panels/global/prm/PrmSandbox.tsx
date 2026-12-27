import {useMemo, useState} from "react";
import CanvasFigure, {modalCanvasSize} from "../../../CanvasFigure";
import TracePlayer from "../../../player/TracePlayer";
import ParamSlider from "../../../player/ParamSlider";
import {runPRM} from "../../../../libs/algorithms/prm";
import {Point} from "../../../../libs/algorithms/sampling_space";
import {buildGridTimeline, Cell} from "../../../../libs/trace/timeline";
import {GridMap} from "../../../../libs/grid";
import {useTr} from "../../../../libs/i18n";
import {PATH_COLOR} from "../../../../libs/useTheme";
import {GATE_GOAL, GATE_START, gateMap} from "./presets";


const cellToWorld = (map: GridMap, c: Cell): Point =>
    [map.originX + (c[1] + 0.5) * map.resolution,
     map.originY + (map.height - 1 - c[0] + 0.5) * map.resolution]

const PrmScene = ({panel = 640}: {panel?: number}) => {
    const t = useTr()
    const [map, setMap] = useState<GridMap>(gateMap)
    const [start, setStart] = useState<Point>(GATE_START)
    const [goal, setGoal] = useState<Point>(GATE_GOAL)
    const [numSamples, setNumSamples] = useState(150)
    const [radius, setRadius] = useState(2.5)
    const [seed, setSeed] = useState(2)

    const timeline = useMemo(
        () => buildGridTimeline(runPRM({
            map, start, goal, numSamples, connectionRadius: radius, seed,
        })),
        [map, start, goal, numSamples, radius, seed],
    )
    const cost = timeline.metrics?.path_cost
    const success = timeline.success !== false && timeline.paths.length > 0
    const edgeCount = timeline.edges.length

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
                setMap(gateMap())
                setStart(GATE_START)
                setGoal(GATE_GOAL)
            }}
            footer={
                <div className="flex flex-col items-center gap-1.5">
                    <div className="flex items-center justify-center gap-1.5 text-xs text-muted flex-wrap tabular-nums">
                        <ParamSlider label={t("samples", "sample")} value={numSamples} min={30} max={400} step={10} onCommit={setNumSamples}/>
                        <ParamSlider label="r" value={radius} min={1.2} max={3.5} step={0.1} onCommit={setRadius}/>
                        <button type="button" onClick={() => setSeed((s) => s + 1)}
                                className="px-2 py-0.5 rounded border border-border hover:bg-surface">
                            {t("resample", "다시 뽑기")}
                        </button>
                    </div>
                    <div className="text-xs text-muted text-center tabular-nums">
                        {success
                            ? <>
                                {t("cost", "비용")}{" "}
                                <span className="font-semibold" style={{color: PATH_COLOR}}>
                                    {cost?.toFixed(2)}
                                </span>
                            </>
                            : <span className="font-semibold">
                                {t("roadmap disconnected. Add samples or resample",
                                    "roadmap이 끊겼다. sample을 늘리거나 다시 뽑을 수 있다")}
                            </span>}
                        {" · "}{t("edges", "edge")} <span className="font-semibold">{edgeCount}</span>
                        {" · seed "}{seed}
                    </div>
                </div>
            }
        />
    )
}

const PrmSandbox = () => {
    const t = useTr()
    return <CanvasFigure
        label={t(
            "PRM at a narrow gate. With few samples the two rooms rarely connect through the door. Raise the sample count or resample to connect the roadmap",
            "좁은 문 앞의 PRM. sample이 적으면 두 방이 문을 통해 이어지는 일이 드물다. sample 수를 늘리거나 sample을 다시 뽑으면 roadmap이 이어진다",
        )}
        tight bodyClassName="w-fit" className="w-full"
        modal={<PrmScene panel={Math.min(modalCanvasSize(1).width, 960)}/>}
    >
        <PrmScene panel={640}/>
    </CanvasFigure>
}

export default PrmSandbox
