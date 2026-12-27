import {GridMap} from "../grid";
import {TraceEvent} from "../trace/types";
import {Point} from "./sampling_space";
import {EmitFn, Pose, RobotState3, VelocityCommand, runClosedLoop, wrapToPi} from "./local_sim";
import {advanceClosestIndex, closestPointOnSegment, sqDist} from "./polyline";

// 브라우저 live Stanley (Thrun et al. 2006, DARPA Grand Challenge, sec. 9.2 +
// Hoffmann et al. 2007의 k_soft 저속 softening). 저장소 tracking/stanley.py를
// 그대로 미러한다: heading 오차와 crosstrack 오차를 전륜축에서 동시에 재고,
// 가상 축간거리 L을 통해 unicycle 명령으로 변환한다. closed loop 적분·종료 판정은
// local_sim.ts의 runClosedLoop 한 곳이 맡는다(3개 local 엔진 공유 — DRY).
export interface StanleyOptions {
    map: GridMap;
    startPose: Pose;
    goal: [number, number];
    referencePath: Point[];
    kGain: number;
    kSoft: number;
    wheelbase: number;
    maxSteer: number;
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

// clamp 시 재계산 단계(v = omega*L/tan(delta))가 0에 가까운 값으로 나누는 것을 막는
// 방어적 가드. max_steer는 pi/2 미만으로 제한돼 tan(delta) 자체는 발산하지 않는다
// (python stanley.py의 _TAN_EPS 미러).
const TAN_EPS = 1e-9;

// 이보다 짧은(제곱) 세그먼트는 접선 방향이 정의되지 않는다 — closestPointOnSegment의
// 퇴화 가드와 같은 threshold를 써서 "길이 0 세그먼트" 판정을 일치시킨다 (python/cpp 미러).
const SEG_EPS_SQ = 1e-12;

export function runStanley(opts: StanleyOptions): TraceEvent[] {
    const {map, startPose, goal, referencePath, kGain, kSoft, wheelbase, maxSteer, maxSpeed,
           maxOmega, slowRadius, controlDt, maxSteps, goalTolerance, footprintRadius,
           stallWindow, stallDistance} = opts

    const events: TraceEvent[] = []
    let seq = 0
    const emit = (ev: Omit<TraceEvent, "seq">) => events.push({seq: seq++, ...ev})
    emit({
        event: "planning_started",
        algorithm: "stanley",
        params: {
            k_gain: kGain, k_soft: kSoft, wheelbase, max_steer: maxSteer, max_speed: maxSpeed,
            max_omega: maxOmega, slow_radius: slowRadius, control_dt: controlDt, max_steps: maxSteps,
            goal_tolerance: goalTolerance, footprint_radius: footprintRadius,
            stall_window: stallWindow, stall_distance: stallDistance,
        },
    })

    // planner 인스턴스의 self._closest_index와 같은 역할 — 이 엔진 실행 하나에 묶인
    // tick 간 상태(로봇마다 reset()되는 python과 동치, 매 runStanley 호출이 새 인스턴스).
    let closestIndex = 0
    const tick = (state: RobotState3, _dt: number, tickEmit: EmitFn): VelocityCommand => {
        const [x, y, theta] = state.pose

        // 속도 프로파일 먼저: 아래 조향 법칙이 (k_soft + v)로 나누므로 delta 계산 전에
        // v가 정해져 있어야 한다.
        const remaining = Math.hypot(goal[0] - x, goal[1] - y)
        let v = maxSpeed * Math.min(1, remaining / slowRadius)

        // 전륜축 지점: 원 논문이 전륜축 기준으로 두 오차를 정의한다(Thrun 2006 sec. 9.2),
        // 로봇의 후륜축/중심 pose가 아니다.
        const front: Point = [x + wheelbase * Math.cos(theta), y + wheelbase * Math.sin(theta)]

        closestIndex = advanceClosestIndex(referencePath, front, closestIndex)
        // 접선은 세그먼트 길이로 나눠 얻는다 — 중복 waypoint(길이 0 세그먼트)나 1점
        // 경로에서는 접선이 정의되지 않으므로, closest-segment index 이후 첫 비퇴화 세그먼트를
        // 쓰고, 없으면 경로 끝점을 향하는 방향으로 대신한다. NaN 명령이 조용히
        // 전파되는 대신 유한한 조향을 보장한다 (python/cpp 미러).
        let segmentIndex = -1
        for (let j = closestIndex; j < referencePath.length - 1; j++) {
            if (sqDist(referencePath[j], referencePath[j + 1]) >= SEG_EPS_SQ) {
                segmentIndex = j
                break
            }
        }
        let thetaPath: number
        let foot: Point
        let e: number
        if (segmentIndex >= 0) {
            const a = referencePath[segmentIndex], b = referencePath[segmentIndex + 1]
            const segLen = Math.hypot(b[0] - a[0], b[1] - a[1])
            const tx = (b[0] - a[0]) / segLen, ty = (b[1] - a[1]) / segLen
            thetaPath = Math.atan2(ty, tx)
            foot = closestPointOnSegment(front, a, b)
            // 접선과 (front - foot)의 외적: 전륜축이 경로 좌측에 있으면 양수. 논문의 e(우측
            // 양수) 부호 규약을 거울상으로 뒤집은 것뿐 — 같은 조향 법칙이고 아래 부호만
            // 다르게 접힌다.
            e = tx * (front[1] - foot[1]) - ty * (front[0] - foot[0])
        } else {
            const end = referencePath[referencePath.length - 1]
            const dx = end[0] - front[0], dy = end[1] - front[1]
            // 전륜축이 경로 끝점 바로 위면 맞출 방향조차 없다 — 현재 heading 유지.
            thetaPath = dx * dx + dy * dy >= SEG_EPS_SQ ? Math.atan2(dy, dx) : theta
            foot = end
            e = 0
        }
        const psi = wrapToPi(thetaPath - theta)

        const deltaRaw = psi - Math.atan(kGain * e / (kSoft + v))
        const delta = Math.max(-maxSteer, Math.min(maxSteer, deltaRaw))

        // 후륜축 기준 kinematics bicycle theta_dot = (v/L)*tan(delta)는 omega = (v/L)*tan(delta)로
        // 두면 unicycle 방정식과 정확히 같다 — 근사가 아니라 같은 운동의 다른 매개변수화다
        // (이 kinematics 모델을 넘어서는 타이어 슬립/차량 dynamics는 다루지 않는다).
        const omegaRaw = v * Math.tan(delta) / wheelbase
        const omega = Math.max(-maxOmega, Math.min(maxOmega, omegaRaw))
        if (omega !== omegaRaw && Math.abs(Math.tan(delta)) > TAN_EPS) {
            // clamp가 angular velocity를 바꿨다 -- 실행되는 (v, omega)가 delta로 명령한 곡률을
            // 그대로 그리도록 v를 다시 계산한다(PP의 clamp-recompute 패턴과 동일).
            v = omega * wheelbase / Math.tan(delta)
        }

        tickEmit({event: "candidate_evaluated", state: [foot[0], foot[1]], cost: delta, data: {e, psi, v}})
        return {v, omega}
    }

    runClosedLoop({
        map, startPose, goal, controlDt, maxSteps, goalTolerance,
        footprintRadius, stallWindow, stallDistance,
    }, emit, tick)

    return events
}
