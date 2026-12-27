import {useMemo, useState} from "react";
import CanvasFigure, {modalCanvasSize} from "../../../CanvasFigure";
import TracePlayer from "../../../player/TracePlayer";
import ParamSlider from "../../../player/ParamSlider";
import {aitStarReadout, runAITStar} from "../../../../libs/algorithms/ait_star";
import {Point} from "../../../../libs/algorithms/sampling_space";
import {buildGridTimeline, Cell} from "../../../../libs/trace/timeline";
import {GridMap} from "../../../../libs/grid";
import {useTr} from "../../../../libs/i18n";
import {PATH_COLOR} from "../../../../libs/useTheme";
import {GATE_GOAL, GATE_START, gateMap} from "./presets";

const BATCH_SIZE = 120;
const GAMMA = 30;

const cellToWorld = (map: GridMap, c: Cell): Point =>
    [map.originX + (c[1] + 0.5) * map.resolution,
     map.originY + (map.height - 1 - c[0] + 0.5) * map.resolution]

const AitStarScene = ({panel = 640}: {panel?: number}) => {
    const t = useTr()
    const [map, setMap] = useState<GridMap>(gateMap)
    const [start, setStart] = useState<Point>(GATE_START)
    const [goal, setGoal] = useState<Point>(GATE_GOAL)
    const [maxBatches, setMaxBatches] = useState(4)
    const [seed, setSeed] = useState(1)

    const timeline = useMemo(
        () => buildGridTimeline(runAITStar(
            {map, start, goal, batchSize: BATCH_SIZE, maxBatches, gamma: GAMMA, seed})),
        [map, start, goal, maxBatches, seed],
    )
    const readout = useMemo(
        () => aitStarReadout(
            {map, start, goal, batchSize: BATCH_SIZE, maxBatches, gamma: GAMMA, seed}),
        [map, start, goal, maxBatches, seed],
    )
    const success = readout.success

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
                        <ParamSlider label={t("batches", "batch")} value={maxBatches} min={1} max={8} step={1} onCommit={setMaxBatches}/>
                        <button type="button" onClick={() => setSeed((s) => s + 1)}
                                className="px-2 py-0.5 rounded border border-border hover:bg-surface">
                            {t("resample", "다시 뽑기")}
                        </button>
                    </div>
                    <div className="text-xs text-muted text-center tabular-nums">
                        <InfoRow success={success} straightH={readout.straightH}
                                 reverseH={readout.reverseH} optimal={readout.optimal} t={t}/>
                    </div>
                </div>
            }
        />
    )
}

const InfoRow = ({success, straightH, reverseH, optimal, t}: {
    success: boolean; straightH: number; reverseH: number; optimal: number;
    t: (en: string, ko: string) => string;
}) => (
    <>
        {t("straight-line h", "직선거리 h")}{" "}
        <span className="font-semibold">{straightH.toFixed(2)}</span>
        {" vs "}
        {t("AIT* reverse h", "AIT* reverse h")}{" "}
        <span className="font-semibold" style={{color: PATH_COLOR}}>{reverseH.toFixed(2)}</span>
        {" · "}
        {success
            ? <>{t("optimal", "최적")}{" "}<span className="font-semibold">{optimal.toFixed(2)}</span></>
            : <span className="font-semibold">{t("no path", "경로 없음")}</span>}
    </>
)

const AitStarSandbox = () => {
    const t = useTr()
    return <CanvasFigure
        label={t(
            "AIT* on a wall with a gate. The straight-line heuristic passes through the wall and underestimates the cost. AIT*'s reverse-graph heuristic goes through the gate and stays close to the path cost. Erase the wall and the two estimates become nearly equal",
            "문이 난 벽 맵에서 돌리는 AIT*. 직선거리 heuristic은 벽을 관통해 비용을 낮게 잡고, AIT*의 reverse 그래프 heuristic은 문을 지나는 비용이라 실제 경로 비용에 가깝다. 벽을 지우면 두 추정이 거의 같아진다",
        )}
        tight bodyClassName="w-fit" className="w-full"
        modal={<AitStarScene panel={Math.min(modalCanvasSize(1).width, 960)}/>}
    >
        <AitStarScene panel={640}/>
    </CanvasFigure>
}

export default AitStarSandbox
