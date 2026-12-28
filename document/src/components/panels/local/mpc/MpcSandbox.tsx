import {useMemo, useState} from "react";
import CanvasFigure, {modalCanvasSize} from "../../../CanvasFigure";
import LocalTracePlayer from "../LocalTracePlayer";
import ParamSlider from "../../../player/ParamSlider";
import {runMpc} from "../../../../libs/algorithms/mpc";
import {Pose} from "../../../../libs/algorithms/local_sim";
import {GridMap, parseGridMap} from "../../../../libs/grid";
import {useTr} from "../../../../libs/i18n";

// 저장소 maps/grid/open01.yaml을 그대로 인라인한 preset -- open01_s4(start (1.5,1.5), goal
// (8,8))는 벽 penalty zone 밖 내부 goal이라 goal-seeking MPC가 closed loop로 안정 도달하는
// reach 시나리오다(parity fixture와 같은 맵/시작/목표).
const OPEN01_ROWS = [
    "####################", "#..................#", "#..................#", "#..................#",
    "#....####..........#", "#....####..........#", "#....####....###...#", "#....####....###...#",
    "#....####....###...#", "#............###...#", "#..................#", "#..........#####...#",
    "#..........#####...#", "#..........#####...#", "#..........#####...#", "#..........#####...#",
    "#..................#", "#..................#", "#..................#", "####################",
]
const buildOpen01 = (): GridMap => parseGridMap({
    name: "open01", width: 20, height: 20, resolution: 0.5, origin: [0, 0], rows: OPEN01_ROWS,
})
const START: Pose = [1.5, 1.5, Math.PI / 4]
const GOAL: [number, number] = [8.0, 8.0]

// configs/local_planning/mpc.yaml 기본값 -- 슬라이더가 없는 나머지 파라미터와 sim 6종은
// 이 값으로 고정한다. max_steps는 yaml 기본(1000)보다 낮춰 sandbox 재생 이벤트 수를 억제한다.
const STEP_ALPHA = 0.3
const GRAD_EPS = 0.02
const MAX_STEP_V = 0.2
const MAX_STEP_OMEGA = 0.4
const W_GOAL = 2.0
const W_CONTROL = 0.05
const MIN_OBSTACLE_DIST = 0.8
const V_MAX = 0.8
const OMEGA_MAX = 1.5
const A_MAX = 1.5
const FOOTPRINT_RADIUS = 0.2
const CONTROL_DT = 0.1
const MAX_STEPS = 400
const GOAL_TOLERANCE = 0.3
const STALL_WINDOW = 20
const STALL_DISTANCE = 0.05

const MpcScene = ({panel = 640}: {panel?: number}) => {
    const t = useTr()
    const [map, setMap] = useState<GridMap>(buildOpen01)
    const [start, setStart] = useState<Pose>(START)
    const [horizon, setHorizon] = useState(20)
    const [wObstacle, setWObstacle] = useState(25)
    const [iterations, setIterations] = useState(10)

    const events = useMemo(() => runMpc({
        map, startPose: start, goal: GOAL,
        horizon, iterations, stepAlpha: STEP_ALPHA, gradEps: GRAD_EPS,
        maxStepV: MAX_STEP_V, maxStepOmega: MAX_STEP_OMEGA,
        wGoal: W_GOAL, wObstacle, wControl: W_CONTROL, minObstacleDist: MIN_OBSTACLE_DIST,
        vMax: V_MAX, omegaMax: OMEGA_MAX, aMax: A_MAX,
        controlDt: CONTROL_DT, maxSteps: MAX_STEPS, goalTolerance: GOAL_TOLERANCE,
        footprintRadius: FOOTPRINT_RADIUS, stallWindow: STALL_WINDOW, stallDistance: STALL_DISTANCE,
    }), [map, start, horizon, wObstacle, iterations])

    const paintCell = (row: number, col: number, occupied: boolean) => {
        setMap((prev) => {
            const next = {...prev, occupied: [...prev.occupied]}
            next.occupied[row * prev.width + col] = occupied
            return next
        })
    }
    const reset = () => {
        setMap(buildOpen01())
        setStart(START)
    }

    return (
        <LocalTracePlayer footprintRadius={FOOTPRINT_RADIUS} durationMs={8000}
            map={map} events={events} startPose={start} goal={GOAL} panel={panel}
            onPaintCell={paintCell}
            onMoveStart={(xy) => setStart([xy[0], xy[1], start[2]])}
            onReset={reset}
            footer={
                <div className="flex flex-col items-center gap-1.5">
                    <div className="flex items-center justify-center gap-1.5 text-xs text-muted flex-wrap tabular-nums">
                        <ParamSlider label="horizon" value={horizon}
                                     min={5} max={40} step={1} onCommit={setHorizon}
                                     format={(v) => String(Math.round(v))}/>
                        <ParamSlider label="w_obstacle" value={wObstacle}
                                     min={0} max={80} step={5} onCommit={setWObstacle}/>
                        <ParamSlider label="iterations" value={iterations}
                                     min={2} max={20} step={1} onCommit={setIterations}
                                     format={(v) => String(Math.round(v))}/>
                    </div>
                    <div className="flex flex-col gap-0.5 text-[11px] text-muted text-left max-w-[20rem]">
                        <span>{t(
                            "horizon — number of steps H predicted each tick. A longer one looks further ahead but costs more per tick",
                            "horizon: 매 tick 예측하는 스텝 수 H. 길수록 멀리 내다보지만 tick당 계산이 늘어난다",
                        )}</span>
                        <span>{t(
                            "w_obstacle — weight of the obstacle term. Raise it and the predicted trajectory bends further from the blocks",
                            "w_obstacle: 장애물 항의 weight. 올리면 예측 trajectory가 블록에서 더 멀리 휜다",
                        )}</span>
                        <span>{t(
                            "iterations — number of gradient-descent steps per tick. More steps bring the sequence closer to a minimum of the cost",
                            "iterations: tick당 gradient descent 반복 수. 많을수록 해가 비용의 최소점에 가까워진다",
                        )}</span>
                    </div>
                    <div className="text-xs text-muted text-center max-w-[24rem]">
                        {t(
                            "blue line = predicted horizon, re-optimized every tick; only its first control is executed · gray trail = where the robot went",
                            "파란 선 = 매 tick 다시 최적화되는 예측 horizon, 첫 제어만 실행한다 · 회색 trail = 로봇이 지나간 자취",
                        )}
                    </div>
                </div>
            }
        />
    )
}

const MpcSandbox = () => {
    const t = useTr()
    return <CanvasFigure
        label={t(
            "Live MPC. The blue line is the H-step horizon optimized this tick by projected gradient descent. Only its first control is executed, and the sequence is optimized again on the next tick. Raising w_obstacle moves the trajectory away from the blocks",
            "live MPC. 파란 선은 이번 tick에 projected gradient descent로 최적화한 H-스텝 horizon이다. 첫 제어만 실행하고 다음 tick에 다시 최적화한다. w_obstacle을 올리면 예측 trajectory가 블록에서 멀어진다",
        )}
        tight bodyClassName="w-fit" className="w-full"
        modal={<MpcScene panel={Math.min(modalCanvasSize(1).width, 960)}/>}
    >
        <MpcScene panel={640}/>
    </CanvasFigure>
}

export default MpcSandbox
