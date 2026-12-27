import {useMemo, useState} from "react";
import CanvasFigure, {modalCanvasSize} from "../../../CanvasFigure";
import LocalTracePlayer from "../LocalTracePlayer";
import {runMpc} from "../../../../libs/algorithms/mpc";
import {Pose} from "../../../../libs/algorithms/local_sim";
import {GridMap, parseGridMap} from "../../../../libs/grid";
import {useTr} from "../../../../libs/i18n";

// goal 앞에서 멈추는 사례의 데모: 저장소 maps/grid/clutter01.yaml + clutter01_s1의 코너 goal
// (9.25,9.25). 이 goal은 경계 벽에 붙어 clearance(~0.5 − footprint 0.2 = 0.3)가
// min_obstacle_dist(0.8)보다 작아 장애물 penalty 등고선 안에 있다 -- goal까지 갈 수는
// 있지만, goal attractive force와 장애물 penalty를 더한 비용이 가장 낮은 지점이 goal보다 앞에 있어
// 로봇이 그 근처에서 멈춘다(약 181 tick 뒤 (8.98, 8.95) 부근에서 STALLED). 비용 자체의
// 문제라 MPPI처럼 sample을 뽑는 방식도 같은 곳에서 멈춘다.
const CLUTTER01_ROWS = [
    "####################", "#..................#", "#..................#", "#..............##..#",
    "#..............##..#", "#....##............#", "#....##......##....#", "#............##....#",
    "#..................#", "#.........##.......#", "#.........##.......#", "#..................#",
    "#......##..........#", "#......##..........#", "#..................#", "#...##....##.......#",
    "#...##....##.......#", "#..................#", "#..................#", "####################",
]
const buildClutter01 = (): GridMap => parseGridMap({
    name: "clutter01", width: 20, height: 20, resolution: 0.5, origin: [0, 0], rows: CLUTTER01_ROWS,
})
const START: Pose = [0.75, 0.75, Math.PI / 4]
const GOAL: [number, number] = [9.25, 9.25]

// configs/local_planning/mpc.yaml 기본값 그대로 -- 약점이 파라미터 조작이 아니라 비용판
// 자체에서 나옴을 보이려 슬라이더 없이 고정한다.
const HORIZON = 20
const ITERATIONS = 10
const STEP_ALPHA = 0.3
const GRAD_EPS = 0.02
const MAX_STEP_V = 0.2
const MAX_STEP_OMEGA = 0.4
const W_GOAL = 2.0
const W_OBSTACLE = 25.0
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

const NonconvexScene = ({panel = 640}: {panel?: number}) => {
    const t = useTr()
    const [map, setMap] = useState<GridMap>(buildClutter01)
    const [start, setStart] = useState<Pose>(START)

    const events = useMemo(() => runMpc({
        map, startPose: start, goal: GOAL,
        horizon: HORIZON, iterations: ITERATIONS, stepAlpha: STEP_ALPHA, gradEps: GRAD_EPS,
        maxStepV: MAX_STEP_V, maxStepOmega: MAX_STEP_OMEGA, wGoal: W_GOAL, wObstacle: W_OBSTACLE,
        wControl: W_CONTROL, minObstacleDist: MIN_OBSTACLE_DIST, vMax: V_MAX, omegaMax: OMEGA_MAX,
        aMax: A_MAX, controlDt: CONTROL_DT, maxSteps: MAX_STEPS, goalTolerance: GOAL_TOLERANCE,
        footprintRadius: FOOTPRINT_RADIUS, stallWindow: STALL_WINDOW, stallDistance: STALL_DISTANCE,
    }), [map, start])

    const paintCell = (row: number, col: number, occupied: boolean) => {
        setMap((prev) => {
            const next = {...prev, occupied: [...prev.occupied]}
            next.occupied[row * prev.width + col] = occupied
            return next
        })
    }
    const reset = () => {
        setMap(buildClutter01())
        setStart(START)
    }

    return (
        <LocalTracePlayer footprintRadius={FOOTPRINT_RADIUS} durationMs={8000}
            map={map} events={events} startPose={start} goal={GOAL} panel={panel}
            onPaintCell={paintCell}
            onMoveStart={(xy) => setStart([xy[0], xy[1], start[2]])}
            onReset={reset}
            footer={
                <div className="flex flex-col items-center gap-1.5 text-xs text-muted text-center">
                    <div className="max-w-[24rem]">
                        {t(
                            "The goal sits in the top-right corner, closer to the boundary walls than min_obstacle_dist. The obstacle penalty pushes away from the walls while the goal term pulls toward them, so the cost is lowest some distance before the goal. The robot stops near that point",
                            "goal은 우상단 코너에 있고, 경계 벽까지의 거리가 min_obstacle_dist보다 가깝다. 장애물 penalty는 벽에서 밀어내고 goal 항은 벽 쪽으로 당기므로, 비용의 최소점이 goal보다 앞쪽에 생긴다. 로봇은 그 근처에서 멈춘다",
                        )}
                    </div>
                    <div className="max-w-[24rem]">
                        {t(
                            "This is a limit of the soft-penalty cost itself. MPPI on the next page uses the same cost, so it is affected as well",
                            "soft penalty를 쓰는 비용 자체의 한계다. 다음 장의 MPPI도 같은 비용을 쓰므로 똑같이 영향을 받는다",
                        )}
                    </div>
                </div>
            }
        />
    )
}

const MpcNonconvexDemo = () => {
    const t = useTr()
    return <CanvasFigure
        label={t(
            "MPC with a corner goal inside the obstacle-penalty zone. The goal and obstacle gradients cancel before the goal, and the robot stalls there",
            "goal이 장애물 penalty 구역 안의 코너에 있을 때의 MPC. goal의 attractive force와 벽의 repulsive force가 goal에 닿기 전에 상쇄되어 로봇이 그 앞에서 멈춘다",
        )}
        tight bodyClassName="w-fit" className="w-full"
        modal={<NonconvexScene panel={Math.min(modalCanvasSize(1).width, 960)}/>}
    >
        <NonconvexScene panel={640}/>
    </CanvasFigure>
}

export default MpcNonconvexDemo
