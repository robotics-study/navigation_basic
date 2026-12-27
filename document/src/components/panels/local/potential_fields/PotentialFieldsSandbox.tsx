import {useMemo, useState} from "react";
import CanvasFigure, {modalCanvasSize} from "../../../CanvasFigure";
import LocalTracePlayer from "../LocalTracePlayer";
import ParamSlider from "../../../player/ParamSlider";
import {runPotentialFields} from "../../../../libs/algorithms/potential_fields";
import {occupiedWithin} from "../../../../libs/algorithms/obstacle_grid";
import {Pose} from "../../../../libs/algorithms/local_sim";
import {cellCenterWorld, GridMap, gridFromPgmRows} from "../../../../libs/grid";
import {useTr} from "../../../../libs/i18n";
import cn from "../../../../libs/cn";

// 저장소 실제 demo 맵을 그대로 재사용한다(좌표는 maps/grid/{pf_trap01,clutter01}.pgm +
// maps/scenarios/{pf_trap01_s1,clutter01_s1}.yaml 그대로) — 손으로 새 맵을 지어 균형을
// 잘못 잡을 위험 없이, 알고리즘의 알려진 trap과 성공 사례를 검증된 형태로 보여준다.
type Rows = string[];   // 각 행: 공백 구분 pixel 값(0=occupied, 255=free), pgm 그대로.


// ㄷ자 trap: 입구가 서쪽(start), 동쪽이 막힌 back wall — 직선 attractive force가 벽에서 stall된다.
const PF_TRAP_ROWS: Rows = [
    "255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 255",
    "255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 255",
    "255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 255",
    "255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 255",
    "255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 255",
    "255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 255",
    "255 255 255 255 255 255 255 255 0 0 0 0 0 0 0 0 255 255 255 255",
    "255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 0 255 255 255 255",
    "255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 0 255 255 255 255",
    "255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 0 255 255 255 255",
    "255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 0 255 255 255 255",
    "255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 0 255 255 255 255",
    "255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 0 255 255 255 255",
    "255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 0 255 255 255 255",
    "255 255 255 255 255 255 255 255 0 0 0 0 0 0 0 0 255 255 255 255",
    "255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 255",
    "255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 255",
    "255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 255",
    "255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 255",
    "255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 255 255",
]
const PF_TRAP_START: Pose = [1.25, 4.75, 0]
const PF_TRAP_GOAL: [number, number] = [8.75, 4.75]

// 산개 블록 맵: 벽을 완전히 두르지 않아, 벽이 미는 힘으로 회피해 목표에 닿는다. footprint
// 0.35에 통로 폭이 넉넉하도록 6개 블록(페이지 산문의 "six scattered blocks"와 일치)을
// 2x2(1m)로 성기게 흩는다. 저장소 clutter01.pgm은 yaml 기본 footprint 0.2용이라 0.35에서는
// 통로가 좁아 벽에 스치므로, 0.3+ 규칙에 맞춰 새로 구성했다. attractive force가 goal로 곧장 당기는
// 사이 벽 repulsive force가 로봇을 블록마다 우회시키는 모습을 보여준다.
const CLUTTER_BLOCKS: [number, number][] = [
    [6, 4], [4, 9], [11, 8], [14, 12], [8, 13], [15, 7],
]
const clutterMap = (): GridMap => {
    const width = 20, height = 20
    const occupied = new Array(width * height).fill(false)
    for (let r = 0; r < height; r++)
        for (let c = 0; c < width; c++)
            if (r === 0 || r === height - 1 || c === 0 || c === width - 1) occupied[r * width + c] = true
    for (const [c0, r0] of CLUTTER_BLOCKS)
        for (let r = r0; r < r0 + 2; r++) for (let c = c0; c < c0 + 2; c++) occupied[r * width + c] = true
    return {name: "clutter", width, height, occupied, resolution: 0.5, originX: 0, originY: 0}
}
const CLUTTER_START: Pose = [1.25, 1.25, 0]
const CLUTTER_GOAL: [number, number] = [8.75, 8.75]

type Preset = "trap" | "bypass";

const presetMap = (preset: Preset): GridMap => preset === "trap"
    ? gridFromPgmRows("pf_trap01", PF_TRAP_ROWS, 0.5)
    : clutterMap()
const presetStart = (preset: Preset): Pose => preset === "trap" ? PF_TRAP_START : CLUTTER_START
const presetGoal = (preset: Preset): [number, number] => preset === "trap" ? PF_TRAP_GOAL : CLUTTER_GOAL

// configs/local_planning/potential_fields.yaml 기본값 — sandbox 슬라이더가 없는 나머지
// 파라미터(k_v, k_omega, max_speed, max_omega)와 sim 6종은 이 값으로 고정한다.
const K_V = 1.0
const K_OMEGA = 4.0
const MAX_SPEED = 0.8
const MAX_OMEGA = 5.0
const FOOTPRINT_RADIUS = 0.35
const CONTROL_DT = 0.1
const MAX_STEPS = 1000
const GOAL_TOLERANCE = 0.3
const STALL_WINDOW = 20
const STALL_DISTANCE = 0.05

// costmap풍 배경: 각 자유 셀 중심에서 potential U = ½k_att·‖p−g‖² + Σ ½k_rep(1/d − 1/ρ₀)²
// 를 sample화해 0..1로 정규화한다. 힘 벡터가 아니라 U 자체를 칠해, 로봇이 "파란 저지대
// (goal)로 굴러 내려가고 빨간 벽 앞에서 밀리는" 맵이 그대로 보이게 한다. repulsive force항의
// 거리·clamp는 엔진과 같은 규약(셀 중심 합산, d_min = footprint)을 쓴다. 벽 바로 옆은
// U가 발산하므로 상위 5% 값에 clamp해 나머지 그라데이션이 뭉개지지 않게 한다.
const potentialHeat = (
    map: GridMap, goal: [number, number], kAtt: number, kRep: number, rho0: number,
): (number | null)[] => {
    const raw: (number | null)[] = new Array(map.width * map.height).fill(null)
    const finite: number[] = []
    for (let row = 0; row < map.height; row++) {
        for (let col = 0; col < map.width; col++) {
            const i = row * map.width + col
            if (map.occupied[i]) continue
            const [x, y] = cellCenterWorld(map, [row, col])
            const dg = Math.hypot(goal[0] - x, goal[1] - y)
            let u = 0.5 * kAtt * dg * dg
            for (const [ox, oy] of occupiedWithin(map, [x, y], rho0)) {
                const d = Math.max(Math.hypot(x - ox, y - oy), FOOTPRINT_RADIUS)
                if (d >= rho0) continue
                const inv = 1 / d - 1 / rho0
                u += 0.5 * kRep * inv * inv
            }
            raw[i] = u
            finite.push(u)
        }
    }
    if (finite.length === 0) return raw
    finite.sort((a, b) => a - b)
    const hi = finite[Math.floor(0.95 * (finite.length - 1))] || 1
    return raw.map((v) => v === null ? null : Math.min(1, v / hi))
}

const PotentialFieldsScene = ({panel = 640}: {panel?: number}) => {
    const t = useTr()
    const [preset, setPreset] = useState<Preset>("trap")
    const [map, setMap] = useState<GridMap>(() => presetMap("trap"))
    const [start, setStart] = useState<Pose>(PF_TRAP_START)
    const [goal, setGoal] = useState<[number, number]>(PF_TRAP_GOAL)
    const [kAtt, setKAtt] = useState(0.5)
    const [kRep, setKRep] = useState(3.0)
    // 영향 반경 밖 장애물은 repulsive force에 잡히지 않는다. 기본값을 키워 벽을 그렸을 때 힘이
    // 곧바로 반응하는 것이 보이게 하고, bypass preset이 산개 블록을 스치지 않고 돌게 한다.
    const [influenceRadius, setInfluenceRadius] = useState(1.0)

    const events = useMemo(() => runPotentialFields({
        map, start, goal,
        kAtt, kRep, influenceRadius,
        kV: K_V, kOmega: K_OMEGA, maxSpeed: MAX_SPEED, maxOmega: MAX_OMEGA,
        footprintRadius: FOOTPRINT_RADIUS,
        controlDt: CONTROL_DT, maxSteps: MAX_STEPS, goalTolerance: GOAL_TOLERANCE,
        stallWindow: STALL_WINDOW, stallDistance: STALL_DISTANCE,
    }), [map, start, goal, kAtt, kRep, influenceRadius])

    const heat = useMemo(
        () => potentialHeat(map, goal, kAtt, kRep, influenceRadius),
        [map, goal, kAtt, kRep, influenceRadius],
    )

    const applyPreset = (next: Preset) => {
        setPreset(next)
        setMap(presetMap(next))
        setStart(presetStart(next))
        setGoal(presetGoal(next))
    }

    const paintCell = (row: number, col: number, occupied: boolean) => {
        setMap((prev) => {
            const next = {...prev, occupied: [...prev.occupied]}
            next.occupied[row * prev.width + col] = occupied
            return next
        })
    }
    return (
        <LocalTracePlayer footprintRadius={FOOTPRINT_RADIUS}
            map={map} events={events} panel={panel}
            startPose={start} goal={goal}
            auxCircleRadius={influenceRadius} cellHeat={heat}
            onPaintCell={paintCell}
            onMoveStart={(xy) => setStart([xy[0], xy[1], 0])}
            onMoveGoal={setGoal}
            onReset={() => applyPreset(preset)}
            footer={
                <div className="flex flex-col items-center gap-1.5">
                    <div className="flex items-center justify-center gap-1.5 text-xs">
                        {(["trap", "bypass"] as const).map((p) => (
                            <button key={p} type="button" onClick={() => applyPreset(p)}
                                    className={cn(
                                        "px-2 py-0.5 rounded border",
                                        preset === p
                                            ? "border-[var(--accent)] text-[var(--accent)] font-semibold"
                                            : "border-border text-muted hover:bg-surface",
                                    )}>
                                {p === "trap"
                                    ? t("U-trap", "U-trap 갇힘")
                                    : t("bypass", "우회")}
                            </button>
                        ))}
                    </div>
                    <div className="flex items-center justify-center gap-1.5 text-xs text-muted flex-wrap tabular-nums">
                        <ParamSlider label="k_att" value={kAtt} min={0.05} max={2} step={0.05} onCommit={setKAtt}/>
                        <ParamSlider label="k_rep" value={kRep} min={0} max={10} step={0.1} onCommit={setKRep}/>
                        <ParamSlider label={t("ρ₀", "ρ₀")} value={influenceRadius} min={0.1} max={2}
                                     step={0.05} onCommit={setInfluenceRadius}/>
                    </div>
                    <div className="flex flex-col gap-0.5 text-[11px] text-muted text-left max-w-[20rem]">
                        <span>{t(
                            "k_att — gain of the attractive force. Raise it and the robot heads for the goal more directly, with smaller detours",
                            "k_att: goal로 당기는 attractive force의 gain. 올리면 goal로 더 곧장 향하고 덜 우회한다",
                        )}</span>
                        <span>{t(
                            "k_rep — gain of the repulsive force. Raise it and the robot swings wider; too high, and it can no longer enter narrow gaps",
                            "k_rep: 벽이 미는 repulsive force의 gain. 올리면 더 크게 돌고, 과하면 좁은 틈에 들어가지 못한다",
                        )}</span>
                        <span>{t(
                            "ρ₀ — radius of the dashed circle where repulsion acts. Walls outside it exert no force, so raising it makes the robot react sooner",
                            "ρ₀: repulsive force가 작용하는 점선 원의 반경. 원 밖의 장애물은 힘을 내지 않으므로, 올리면 더 일찍 반응한다",
                        )}</span>
                    </div>
                    <div className="text-xs text-muted text-center max-w-[24rem]">
                        {t(
                            "background heatmap = the potential U: blue = low (around the goal), red = high (near walls). The robot follows the negative gradient of U. In the U-trap it stalls because the region enclosed by red walls has a local minimum that is not the goal",
                            "배경 히트맵 = potential U. 파랑 = 낮음(goal 주변), 빨강 = 높음(벽 근처). 로봇은 U의 negative gradient 방향으로 움직인다. U-trap에서 멈추는 것은 빨간 벽에 둘러싸인 영역의 local minimum이 goal이 아니기 때문이다",
                        )}
                    </div>
                    <div className="text-xs text-muted text-center tabular-nums">
                        {t(
                            "drag start/goal or paint walls and the heatmap updates live. Compare the U-trap with the bypass preset",
                            "start/goal을 끌거나 벽을 그리면 히트맵이 실시간으로 다시 그려진다. U-trap과 우회 preset을 비교할 수 있다",
                        )}
                    </div>
                </div>
            }
        />
    )
}

const PotentialFieldsSandbox = () => {
    const t = useTr()
    return <CanvasFigure
        label={t(
            "Live Potential Fields. In the U-trap the resultant force drops to almost zero before the robot reaches the goal, so it stops there. Lower k_rep far enough and it runs into the wall instead",
            "live Potential Fields. U-trap에서는 목표에 닿기 전에 합력이 거의 0이 되어 로봇이 멈춘다. k_rep를 많이 낮추면 멈추지 못하고 벽에 부딪힌다",
        )}
        tight bodyClassName="w-fit" className="w-full"
        modal={<PotentialFieldsScene panel={Math.min(modalCanvasSize(1).width, 960)}/>}
    >
        <PotentialFieldsScene panel={640}/>
    </CanvasFigure>
}

export default PotentialFieldsSandbox
