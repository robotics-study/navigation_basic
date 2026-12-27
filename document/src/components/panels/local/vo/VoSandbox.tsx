import {useMemo, useState} from "react";
import CanvasFigure, {modalCanvasSize} from "../../../CanvasFigure";
import VelocityObstaclePlayer from "../VelocityObstaclePlayer";
import ParamSlider from "../../../player/ParamSlider";
import {runVo} from "../../../../libs/algorithms/vo";
import {crossingAgents, headOnAgents, openArenaMap} from "../velocity/scenarios";
import {useTr} from "../../../../libs/i18n";
import cn from "../../../../libs/cn";

// configs/local_planning/vo.yaml 기본값 -- sandbox 슬라이더가 없는 나머지 파라미터는
// 이 값으로 고정한다. max_steps는 sandbox 재생 성능을 위해 400으로 낮춘다(yaml은 800).
const MAX_OMEGA = 4.0
const HEADING_GAIN = 6.0
const AGENT_RADIUS = 0.3
const NEIGHBOR_DIST = 4.0
const OBSTACLE_RADIUS = 0.25
const SPEED_SAMPLES = 10
const ANGLE_SAMPLES = 16
const CONTROL_DT = 0.1
const MAX_STEPS = 400
const GOAL_TOLERANCE = 0.3
const FOOTPRINT_RADIUS = 0.3
const STALL_WINDOW = 60
const STALL_DISTANCE = 0.15

type PresetId = "crossing" | "head_on";

const PRESET_BUILDERS: Record<PresetId, (radius: number) => ReturnType<typeof crossingAgents>> = {
    crossing: crossingAgents,
    head_on: headOnAgents,
}

const VoScene = ({panel = 640}: {panel?: number}) => {
    const t = useTr()
    const [presetId, setPresetId] = useState<PresetId>("head_on")
    const [maxSpeed, setMaxSpeed] = useState(1.2)
    const [timeHorizon, setTimeHorizon] = useState(2.0)
    const map = useMemo(openArenaMap, [])
    const agents = useMemo(() => PRESET_BUILDERS[presetId](AGENT_RADIUS), [presetId])

    const events = useMemo(() => runVo({
        map, agents, maxSpeed, maxOmega: MAX_OMEGA, headingGain: HEADING_GAIN, agentRadius: AGENT_RADIUS,
        neighborDist: NEIGHBOR_DIST, timeHorizon, obstacleRadius: OBSTACLE_RADIUS,
        speedSamples: SPEED_SAMPLES, angleSamples: ANGLE_SAMPLES, controlDt: CONTROL_DT, maxSteps: MAX_STEPS,
        goalTolerance: GOAL_TOLERANCE, footprintRadius: FOOTPRINT_RADIUS, stallWindow: STALL_WINDOW,
        stallDistance: STALL_DISTANCE,
    }), [map, agents, maxSpeed, timeHorizon])

    const presetLabel = (id: PresetId): string => ({
        crossing: t("crossing", "교차"),
        head_on: t("head-on", "head-on encounter"),
    })[id]

    return (
        <VelocityObstaclePlayer
            map={map} events={events} panel={panel} maxSpeedScale={maxSpeed}
            agents={agents.map((a) => ({start: a.start.pose, goal: a.goal, radius: a.radius}))}
            footer={
                <div className="flex flex-col items-center gap-1.5">
                    <div className="flex items-center justify-center gap-1.5 text-xs">
                        {(["crossing", "head_on"] as const).map((id) => (
                            <button key={id} type="button" onClick={() => setPresetId(id)}
                                    className={cn(
                                        "px-2 py-0.5 rounded border",
                                        presetId === id
                                            ? "border-[var(--accent)] text-[var(--accent)] font-semibold"
                                            : "border-border text-muted hover:bg-surface",
                                    )}>
                                {presetLabel(id)}
                            </button>
                        ))}
                    </div>
                    <div className="flex items-center justify-center gap-1.5 text-xs text-muted flex-wrap tabular-nums">
                        <ParamSlider label={t("max speed", "max speed")} value={maxSpeed}
                                     min={0.4} max={1.8} step={0.05} onCommit={setMaxSpeed}/>
                        <ParamSlider label="τ" value={timeHorizon}
                                     min={0.3} max={4.0} step={0.1} onCommit={setTimeHorizon}/>
                    </div>
                    <div className="flex flex-col gap-0.5 text-[11px] text-muted text-left max-w-[20rem]">
                        <span>{t(
                            "τ: the time horizon at which the cone is truncated. A larger value reacts earlier but forbids more velocities",
                            "τ: cone을 자르는 time horizon. 크면 더 일찍 반응하지만 금지되는 속도가 늘어난다",
                        )}</span>
                    </div>
                    <div className="text-xs text-muted text-center tabular-nums">
                        {t(
                            "crossing: one robot and a mover that never yields. head-on: both agents repeatedly swerve to the same relative side and return",
                            "교차: 로봇 하나와 양보하지 않는 mover 하나. head-on encounter: 두 agent가 자기 기준으로 같은 쪽으로 피했다가 돌아오기를 반복한다",
                        )}
                    </div>
                </div>
            }
        />
    )
}

const VoSandbox = () => {
    const t = useTr()
    return <CanvasFigure
        label={t(
            "VO running live. The crossing preset has one robot and one moving obstacle, and head-on has two agents facing each other almost symmetrically. In head-on, the chosen velocity (solid) in the ego inset leaves the preferred one (dashed) whenever the cone blocks it",
            "VO 실시간 실행. crossing preset에는 로봇 하나와 움직이는 장애물 하나가, head-on preset에는 거의 대칭으로 마주 보는 두 agent가 있다. head-on에서 cone이 preferred velocity(파선)를 막을 때마다 ego inset의 선택 속도(실선)가 그 속도에서 벗어난다",
        )}
        tight bodyClassName="w-fit max-w-full" className="w-full"
        modal={<VoScene panel={Math.min(modalCanvasSize(1).width, 720)}/>}
    >
        <VoScene panel={480}/>
    </CanvasFigure>
}

export default VoSandbox
