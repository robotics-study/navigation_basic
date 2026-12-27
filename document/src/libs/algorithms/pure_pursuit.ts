import {GridMap} from "../grid";
import {TraceEvent} from "../trace/types";
import {Point} from "./sampling_space";
import {EmitFn, Pose, RobotState3, VelocityCommand, runClosedLoop, wrapToPi} from "./local_sim";
import {advanceProgressIndex, lookaheadPoint} from "./polyline";

// 브라우저 live Pure Pursuit (Coulter 1992, CMU-RI-TR-92-01). 저장소
// tracking/pure_pursuit.py를 그대로 미러한다: lookahead 원과 참조 경로의
// 교점을 매 tick 추종하며, 그 교점을 지나는 단일 상수-곡률 arc로 조향한다.
// closed loop 적분·종료 판정은 local_sim.ts의 runClosedLoop 한 곳이 맡는다(3개
// local 엔진 공유 — DRY).
export interface PurePursuitOptions {
    map: GridMap;
    startPose: Pose;
    goal: [number, number];
    referencePath: Point[];
    lookaheadDistance: number;
    maxSpeed: number;
    maxOmega: number;
    slowRadius: number;
    controlDt: number;
    maxSteps: number;
    goalTolerance: number;
    footprintRadius: number;
    stallWindow: number;
    stallDistance: number;
}

// 이 아래로 곡률이 작으면 clamp-재계산 단계(v = omega / kappa)가 0에 가까운 값으로
// 나누게 된다. |kappa|가 이만큼 작을 때는 kappa*v가 이미 어떤 현실적인 max_omega보다도
// 훨씬 작아 clamp 분기가 실전에서 실행되지 않는다 — 실제 동작을 튜닝하는 값이 아니라
// 나눗셈을 방어적으로 가드할 뿐이다 (python 미러).
const KAPPA_EPS = 1e-9;

export function runPurePursuit(opts: PurePursuitOptions): TraceEvent[] {
    const {map, startPose, goal, referencePath, lookaheadDistance, maxSpeed, maxOmega, slowRadius,
           controlDt, maxSteps, goalTolerance, footprintRadius, stallWindow, stallDistance} = opts

    const events: TraceEvent[] = []
    let seq = 0
    const emit = (ev: Omit<TraceEvent, "seq">) => events.push({seq: seq++, ...ev})
    emit({
        event: "planning_started",
        algorithm: "pure_pursuit",
        params: {
            lookahead_distance: lookaheadDistance, max_speed: maxSpeed, max_omega: maxOmega,
            slow_radius: slowRadius, control_dt: controlDt, max_steps: maxSteps,
            goal_tolerance: goalTolerance, footprint_radius: footprintRadius,
            stall_window: stallWindow, stall_distance: stallDistance,
        },
    })

    // planner 인스턴스의 self._progress_index와 같은 역할 — 이 엔진 실행 하나에 묶인
    // tick 간 상태(로봇마다 reset()되는 python과 동치, 매 runPurePursuit 호출이 새 인스턴스).
    let progressIndex = 0
    const tick = (state: RobotState3, _dt: number, tickEmit: EmitFn): VelocityCommand => {
        const [x, y, theta] = state.pose
        const robotXy: Point = [x, y]

        progressIndex = advanceProgressIndex(referencePath, robotXy, progressIndex)
        const target = lookaheadPoint(referencePath, progressIndex, robotXy, lookaheadDistance)

        const alpha = wrapToPi(Math.atan2(target[1] - y, target[0] - x) - theta)
        const kappa = 2 * Math.sin(alpha) / lookaheadDistance

        const remaining = Math.hypot(goal[0] - x, goal[1] - y)
        let v = maxSpeed * Math.min(1, remaining / slowRadius)

        const omegaRaw = kappa * v
        const omega = Math.max(-maxOmega, Math.min(maxOmega, omegaRaw))
        if (omega !== omegaRaw && Math.abs(kappa) > KAPPA_EPS) {
            // clamp가 angular velocity를 바꿨다 -- 실행되는 (v, omega)가 명령된 곡률 kappa를
            // 그대로 그리도록 v를 다시 계산한다. 그렇지 않으면 lookahead arc보다
            // 조용히 덜 도는(understeer) 결과가 된다.
            v = omega / kappa
        }

        tickEmit({event: "candidate_evaluated", state: [target[0], target[1]], cost: kappa, data: {alpha}})
        return {v, omega}
    }

    runClosedLoop({
        map, startPose, goal, controlDt, maxSteps, goalTolerance,
        footprintRadius, stallWindow, stallDistance,
    }, emit, tick)

    return events
}
