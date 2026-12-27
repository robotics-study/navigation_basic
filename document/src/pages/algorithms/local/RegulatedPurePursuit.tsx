import {ReactNode} from "react";
import {T, useTr} from "../../../libs/i18n";
import Terms from "../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import RegulatedPurePursuitSandbox from "../../../components/panels/local/regulated_pure_pursuit/RegulatedPurePursuitSandbox";
import RegulationCurveFigure from "../../../components/panels/local/regulated_pure_pursuit/RegulationCurveFigure";
import CodeTabs from "../../../components/CodeTabs";
import Pseudocode from "../../../components/Pseudocode";
import regulatedPurePursuitPy from "../../../../../python/navigation/local_planning/tracking/regulated_pure_pursuit.py?raw";
import regulatedPurePursuitHpp from "../../../../../cpp/include/navigation/local_planning/tracking/regulated_pure_pursuit.hpp?raw";
import regulatedPurePursuitCpp from "../../../../../cpp/src/local_planning/tracking/regulated_pure_pursuit.cpp?raw";

const REPO = "https://github.com/robotics-study/navigation/blob/main"

// 접이식 유도 블록 — 본문 흐름은 직관 중심으로 유지하고, 형식적 전개는 원할 때만 편다.
const Proof = ({title, children}: {title: string; children: ReactNode}) => (
    <details className="border border-border rounded-xl px-4 py-3 my-4 bg-surface">
        <summary className="font-semibold cursor-pointer select-none">{title}</summary>
        <div className="pt-3">{children}</div>
    </details>
)

const RegulatedPurePursuit = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    Regulated Pure Pursuit keeps Pure Pursuit's geometry of one arc through one point
                    and adds rules for real environments. It looks farther ahead when moving faster. It
                    lowers its speed in tight corners and near obstacles. Before issuing a command, it
                    checks the arc it is about to drive for collisions. Macenski, Singh, Martin and
                    Gines described the method in a 2023 <em>Autonomous Robots</em> paper, and Nav2
                    includes it as one of its path-tracking controllers. In that role it takes the path
                    from a global planner and produces the velocity commands that move the robot.
                </p>}
                ko={<p>
                    Regulated Pure Pursuit은 점 하나를 지나는 arc 하나라는 Pure Pursuit의 기하를
                    유지하면서 실제 환경에 필요한 규칙을 더한다. 속도가 빠르면 더 멀리 내다보고,
                    급한 코너와 장애물 근처에서는 속도를 낮춘다. 명령을 내리기 전에는 그 명령이 그릴
                    arc의 충돌 여부를 검사한다. Macenski, Singh, Martin, Gines가 2023년{" "}
                    <em>Autonomous Robots</em> 논문에서 정리했고, Nav2가 경로 추종 controller 중
                    하나로 제공한다. global planner가 넘겨준 경로를 받아 로봇을 움직이는 속도 명령을
                    만드는 역할이다.
                </p>}
            />

            <h2>{t("Limits of Pure Pursuit in Practice", "실제 환경에서 Pure Pursuit의 한계")}</h2>
            <T
                en={<>
                    <p>
                        Plain Pure Pursuit has three weaknesses in practice. First, its lookahead distance
                        is fixed, and one value does not suit every speed. A value tuned for low speed is
                        too short when the robot drives fast, and a value tuned for high speed is too long
                        when it drives slowly. Second, it does not adjust speed to curvature, so it enters
                        a tight corner as fast as a gentle bend. Third, it never looks at the map, so it
                        drives a path that grazes a wall the same way it drives one down an open corridor.
                    </p>
                    <p>
                        The first weakness was addressed before Regulated Pure Pursuit. For the DARPA Urban
                        Challenge, Campbell (2007) scaled the lookahead distance with the vehicle's speed.
                        This variant is usually called Adaptive Pure Pursuit. Macenski, Singh, Martin and
                        Gines (2023) kept that idea and added two speed regulations, one based on the
                        commanded curvature and one based on obstacle proximity. They also added a
                        collision check on the commanded arc before the command is sent. The result is
                        Regulated Pure Pursuit. It is still geometric and cheap to compute, but it takes
                        speed, curvature and the map into account.
                    </p>
                </>}
                ko={<>
                    <p>
                        Pure Pursuit을 실제로 쓰면 세 가지 약점이 드러난다. 첫째, lookahead 거리가
                        고정이라 값 하나로 모든 속도에 맞출 수 없다. 느린 속도에 맞춘 값은 빠르게 달릴 때
                        너무 짧고, 빠른 속도에 맞춘 값은 천천히 갈 때 너무 길다. 둘째, 속도를 곡률에 맞춰
                        조절하지 않는다. 그래서 급한 코너에도 완만한 커브와 같은 속도로 들어간다. 셋째,
                        지도를 보지 않는다. 벽을 스치는 경로도 넓은 통로를 지나는 경로와 똑같이 달린다.
                    </p>
                    <p>
                        첫 번째 약점의 해법은 Regulated Pure Pursuit보다 먼저 나왔다. Campbell(2007)은
                        DARPA Urban Challenge에서 lookahead 거리를 차량 속도에 비례하게 했다. 이 변형을
                        보통 Adaptive Pure Pursuit이라 부른다. Macenski, Singh, Martin, Gines(2023)는 이를
                        받아들이고 속도 regulation 두 가지를 더했다. 하나는 명령 곡률에 따라, 다른 하나는 장애물과의
                        거리에 따라 속도를 낮춘다. 명령을 내보내기 전에 arc의 충돌을 검사하는 단계도
                        넣었다. 그 결과가 Regulated Pure Pursuit이다. 여전히 기하적이고 계산이 싸지만 속도와
                        곡률, 지도를 함께 고려한다.
                    </p>
                </>}
            />

            <h2>{t("Adaptive Lookahead and Regulation Heuristics", "adaptive lookahead와 regulation heuristic")}</h2>
            <T
                en={<>
                    <p>
                        First, the lookahead distance becomes a function of the current speed:
                    </p>
                    <BlockMath math="L_d = \operatorname{clamp}\big(t_l \cdot v,\; L_{\min},\; L_{\max}\big)"/>
                    <Terms items={[
                        ["L_d", "adaptive lookahead distance used this tick (meters)"],
                        ["t_l", "lookahead time constant: how many seconds ahead the robot aims at its current speed (seconds)"],
                        ["v", "robot's current forward speed (m/s)"],
                        ["L_{\\min},\\ L_{\\max}", "lower and upper limits on L_d. A stopped robot still has a point to aim at, and a fast one does not chase a point too far away (meters)"],
                    ]}/>
                    <p>
                        Second, the commanded turning radius caps the speed. The smaller the radius, the
                        lower the cap:
                    </p>
                    <BlockMath math="v_{\text{curv}} = \begin{cases} v_{\max} \cdot \dfrac{r}{r_{\min}} & r < r_{\min} \\[4pt] v_{\max} & r \ge r_{\min} \end{cases}"/>
                    <Terms items={[
                        ["v_{\\text{curv}}", "speed ceiling imposed by the curvature regulation (m/s)"],
                        ["r", "radius of the arc just commanded by the Pure Pursuit geometry, the reciprocal of its curvature (meters)"],
                        ["r_{\\min}", "radius below which the cap starts to drop (meters), the tuning parameter of this regulation"],
                        ["v_{\\max}", "the robot's top speed, and the ceiling's value once r \\ge r_{\\min} (m/s)"],
                    ]}/>
                    <p>
                        Third, the distance to the nearest obstacle caps the speed in the same way: the
                        closer the obstacle, the lower the cap. The proximity heuristic in the paper
                        (Eq. 6) scales the speed by the ratio of obstacle distance to a proximity
                        threshold, multiplied by a gain <InlineMath math="\alpha \le 1"/>. The Nav2 plugin
                        derives that distance from costmap cost. This implementation uses the same ratio
                        without the gain and measures clearance directly, as the distance to the nearest
                        occupied cell minus the footprint radius:
                    </p>
                    <BlockMath math="v_{\text{prox}} = \begin{cases} v_{\max} \cdot \dfrac{\max(d,\, 0)}{d_{\text{prox}}} & d < d_{\text{prox}} \\[4pt] v_{\max} & d \ge d_{\text{prox}} \end{cases}"/>
                    <Terms items={[
                        ["v_{\\text{prox}}", "speed ceiling imposed by the proximity regulation (m/s)"],
                        ["d", "clearance: distance from the robot's center to the nearest obstacle, minus the footprint radius (meters)"],
                        ["d_{\\text{prox}}", "clearance below which the ceiling starts tightening (meters)"],
                        ["v_{\\max}", "same top speed as above (m/s)"],
                    ]}/>
                    <p>
                        This implementation takes the lowest of three caps: the two above and the slowdown
                        near the goal that Pure Pursuit already had. In the paper, too, the two heuristics
                        are not multiplied together. Both are computed from the same speed, and the
                        stronger slowdown applies. The figure below draws the two regulations on one speed
                        axis. They have the same shape and different thresholds, and each
                        reaches <InlineMath math="v_{\max}"/> once the radius or the clearance exceeds its
                        own threshold.
                    </p>
                    <RegulationCurveFigure/>
                </>}
                ko={<>
                    <p>
                        첫째, lookahead 거리를 현재 속도의 함수로 정한다:
                    </p>
                    <BlockMath math="L_d = \operatorname{clamp}\big(t_l \cdot v,\; L_{\min},\; L_{\max}\big)"/>
                    <Terms items={[
                        ["L_d", "이번 tick에 쓰는 adaptive lookahead 거리 (meters)"],
                        ["t_l", "lookahead 시간 상수. 현재 속도로 몇 초 앞을 겨냥할지 (seconds)"],
                        ["v", "로봇의 현재 전진 속도 (m/s)"],
                        ["L_{\\min},\\ L_{\\max}", "L_d의 하한과 상한. 정지한 로봇도 겨냥할 점을 갖게 하고, 빠른 로봇이 너무 먼 점을 쫓지 않게 한다 (meters)"],
                    ]}/>
                    <p>
                        둘째, 명령된 회전 반경이 속도 상한을 정한다. 반경이 작은 급한 회전일수록 상한이
                        낮다:
                    </p>
                    <BlockMath math="v_{\text{curv}} = \begin{cases} v_{\max} \cdot \dfrac{r}{r_{\min}} & r < r_{\min} \\[4pt] v_{\max} & r \ge r_{\min} \end{cases}"/>
                    <Terms items={[
                        ["v_{\\text{curv}}", "curvature heuristic이 정하는 속도 상한 (m/s)"],
                        ["r", "Pure Pursuit 기하가 방금 명령한 arc의 반경. 곡률의 역수 (meters)"],
                        ["r_{\\min}", "반경이 이보다 작으면 상한이 낮아지기 시작한다 (meters). 이 heuristic의 튜닝 값"],
                        ["v_{\\max}", "로봇의 최고 속도이자, r \\ge r_{\\min}일 때 상한의 값 (m/s)"],
                    ]}/>
                    <p>
                        셋째, 가장 가까운 장애물까지의 거리도 같은 방식으로 속도 상한을 정한다. 장애물이
                        가까울수록 상한이 낮다. 논문의 proximity heuristic(Eq. 6)은 장애물까지의 거리와
                        proximity threshold의 비율에 gain <InlineMath math="\alpha \le 1"/>을 곱해 속도를 줄인다. Nav2
                        플러그인은 이 거리를 costmap 비용에서 계산한다. 이 구현은 같은 비율을 gain 없이
                        쓰고, clearance는 가장 가까운 occupied cell까지의 거리에서 footprint 반경을 빼서 직접
                        구한다:
                    </p>
                    <BlockMath math="v_{\text{prox}} = \begin{cases} v_{\max} \cdot \dfrac{\max(d,\, 0)}{d_{\text{prox}}} & d < d_{\text{prox}} \\[4pt] v_{\max} & d \ge d_{\text{prox}} \end{cases}"/>
                    <Terms items={[
                        ["v_{\\text{prox}}", "proximity heuristic이 정하는 속도 상한 (m/s)"],
                        ["d", "clearance. 로봇 중심에서 가장 가까운 장애물까지의 거리에서 footprint 반경을 뺀 값 (meters)"],
                        ["d_{\\text{prox}}", "여유가 이보다 작으면 상한이 낮아지기 시작한다 (meters)"],
                        ["v_{\\max}", "위와 같은 최고 속도 (m/s)"],
                    ]}/>
                    <p>
                        이 구현은 위의 두 상한과 Pure Pursuit에 원래 있던 goal 근접 감속까지, 세 상한 중
                        가장 낮은 값을 쓴다. 논문에서도 두 heuristic을 서로 곱하지 않는다. 둘을 같은 속도에
                        대해 따로 계산하고 더 크게 감속하는 쪽을 따른다. 아래 그림은 두 heuristic을 같은 속도
                        축에 겹쳐 그린 것이다. 모양은 같고 threshold만 다르다. 반경이나 clearance가 각자의 threshold를
                        넘으면 <InlineMath math="v_{\max}"/>에 도달한다.
                    </p>
                    <RegulationCurveFigure/>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<>
                    <ul>
                        <li><strong>Cost per tick is Pure Pursuit plus a short arc check.</strong>{" "}
                            The closest-segment search is the same forward-only scan of the remaining path
                            as in Pure Pursuit. The collision check then walks the commanded arc in fixed
                            steps out to the target. This adds a few{" "}
                            <InlineMath math="\text{is\_collision}"/> queries per tick. Their number is the
                            arc length, about <InlineMath math="L_d"/>, divided by the step size, and does
                            not depend on path length or map size.</li>
                        <li><strong>It adapts its speed.</strong> The robot slows down in corners and near
                            obstacles without a separate velocity planner.</li>
                        <li><strong>It is still reactive, not a planner.</strong> The collision check sees
                            only as far as the current arc reaches, roughly between{" "}
                            <InlineMath math="L_{\min}"/> and <InlineMath math="L_{\max}"/> (0.25 m to 1 m
                            here). It can stop the robot before an obstacle but cannot steer around it.
                            That remains the job of whatever produced the reference path.</li>
                        <li><strong>Stability is inherited from Pure Pursuit.</strong> Macenski et al.
                            (2023, §3) point to the analysis of Ollero and Heredia (1995), which covers
                            straight paths and paths of constant curvature, and argue that regulating the
                            speed does not change it. The speed regulations themselves are heuristics
                            validated by experiment. The derivation below explains only the shape of the
                            curvature regulation.</li>
                    </ul>
                </>}
                ko={<>
                    <ul>
                        <li><strong>tick당 비용은 Pure Pursuit에 짧은 arc 검사를 더한 만큼이다.</strong>{" "}
                            closest-segment index 탐색은 Pure Pursuit과 같이 남은 경로를 앞으로만 훑는다. 그다음
                            collision checking이 명령된 arc를 목표점까지 고정 간격으로 따라간다. tick마다{" "}
                            <InlineMath math="\text{is\_collision}"/> query가 몇 번 더해진다. 횟수는 arc
                            길이(대략 <InlineMath math="L_d"/>)를 스텝 크기로 나눈 값이고, 경로 길이나 맵
                            크기와는 무관하다.</li>
                        <li><strong>속도를 스스로 조절한다.</strong> 별도의 속도 planner가 없어도 코너와
                            장애물 근처에서 감속한다.</li>
                        <li><strong>여전히 planner가 아니라 reactive 추종기다.</strong> collision checking은 현재
                            arc가 닿는 곳까지만 본다. 대략 <InlineMath math="L_{\min}"/>에서{" "}
                            <InlineMath math="L_{\max}"/> 사이다(여기서는 0.25~1 m). 장애물 앞에서 멈출
                            수는 있어도 돌아가지는 못한다. 그것은 참조 경로를 만든 쪽의 몫이다.</li>
                        <li><strong>안정성은 Pure Pursuit에서 물려받는다.</strong> Macenski et al.(2023,
                            §3)은 직선 경로와 곡률이 일정한 경로를 다룬 Ollero와 Heredia(1995)의 안정성
                            분석을 인용하고, 속도 regulation이 이 결과를 바꾸지 않는다고 설명한다. 속도 regulation 자체는
                            실험으로 검증한 heuristic이다. 아래 유도는 곡률 상한식의 모양만 설명한다.</li>
                    </ul>
                </>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    Every tick finds the lookahead point as Pure Pursuit does, limits the speed with the
                    regulations above, and then checks the resulting arc for collisions.
                </p>}
                ko={<p>
                    매 tick Pure Pursuit과 같은 방식으로 lookahead 점을 찾고, 위의 regulation으로 속도를 제한한
                    다음, 그 arc의 충돌 여부를 검사한다.
                </p>}
            />
            <Pseudocode code={`L_d ← clamp(t_l * v, L_min, L_max)                              # 1
i ← advance_forward(path, i, robot_xy)                          # 2
target ← lookahead_point(path, i, robot_xy, L_d)
alpha ← wrap(atan2(target_y - y, target_x - x) - theta)         # 3
kappa ← 2 sin(alpha) / L_d
v_goal ← v_max * min(1, remaining_to_goal / slow_radius)        # 4
v_curv ← v_max * min(1, (1/|kappa|) / r_min)  if kappa != 0 else v_max
v_prox ← v_max * clamp(clearance / d_prox, 0, 1)
v ← max(min(v_goal, v_curv, v_prox), v_regulated_min)           # lowest cap, with a floor
arc_len ← L_d              if alpha near 0 or near +-pi         # 5
       ← L_d * alpha / sin(alpha)   otherwise
for s in step, 2*step, ... up to arc_len:
    if is_collision(pose_on_arc(kappa, s)):
        return (0, 0)                                            # stop outright
omega ← clamp(kappa * v, -omega_max, omega_max)                  # 6
if omega was clamped:
    v ← omega / kappa
return (v, omega)`}/>
            <T
                en={<ol>
                    <li>Compute the adaptive lookahead distance from the robot's current speed and clamp
                        it between the lower and upper limits.</li>
                    <li>Find the lookahead point with the same forward-only closest-segment search and
                        circle-path intersection as Pure Pursuit.</li>
                    <li>Compute the commanded curvature from the bearing to that point. The geometry is
                        the same, with the adaptive <InlineMath math="L_d"/> in place of a fixed one.</li>
                    <li>Take the lowest of the three caps (goal approach, curvature, proximity). A small
                        minimum speed keeps them from slowing the robot to a standstill. This floor does
                        not apply to the collision stop in the next step, which has to reach zero.</li>
                    <li>Walk along the commanded arc in fixed steps and check each pose for collision. If
                        any pose collides, return a stop command immediately and skip the rest of the
                        tick. The check goes as far as the lookahead point, while the paper limits it by
                        time to collision. If this step is skipped, or the minimum speed is applied to it,
                        the robot can be sent into an obstacle that is within its view.</li>
                    <li>If the arc is free, clamp the turn rate to what the robot can physically do. If
                        the clamp changed it, recompute <InlineMath math="v"/> from the clamped{" "}
                        <InlineMath math="\omega"/> and the original <InlineMath math="\kappa"/>. As in
                        Pure Pursuit, this preserves the commanded curvature.</li>
                </ol>}
                ko={<ol>
                    <li>로봇의 현재 속도로 adaptive lookahead 거리를 계산하고 하한과 상한 사이로
                        clamp한다.</li>
                    <li>Pure Pursuit과 같은 앞으로만 훑는 closest-segment 탐색과 원-경로 교차로 lookahead 점을
                        찾는다.</li>
                    <li>그 점의 방위로 명령 곡률을 계산한다. 기하는 같고, 고정된 값 대신 adaptive{" "}
                        <InlineMath math="L_d"/>를 쓴다.</li>
                    <li>세 상한(goal 접근, 곡률, proximity) 중 가장 낮은 값을 쓴다. regulation 때문에 로봇이 완전히
                        멈추지 않도록 작은 최소 속도를 둔다. 이 최소 속도는 다음 단계의 충돌 정지에는
                        적용하지 않는다. 충돌 정지는 속도가 0이 되어야 하기 때문이다.</li>
                    <li>명령된 arc를 고정 간격으로 따라가며 각 pose의 충돌 여부를 검사한다. 한 곳이라도
                        충돌하면 바로 정지 명령을 반환하고 tick의 나머지는 건너뛴다. 이 구현은 lookahead
                        점까지 검사하고, 논문은 충돌까지 걸리는 시간을 기준으로 검사 범위를 정한다. 이
                        단계를 빼거나 여기에 최소 속도를 적용하면, 볼 수 있는 범위의 장애물로 로봇을 보낼
                        수 있다.</li>
                    <li>arc가 막히지 않았으면 angular velocity를 로봇이 물리적으로 낼 수 있는 값으로 clamp한다.
                        clamp로 값이 바뀌었으면 clamp된 <InlineMath math="\omega"/>와 원래의{" "}
                        <InlineMath math="\kappa"/>로 <InlineMath math="v"/>를 다시 계산한다. Pure
                        Pursuit에서처럼 명령 곡률을 유지하기 위해서다.</li>
                </ol>}
            />

            <h2>{t("Derivation of the Curvature Bound", "곡률 상한식의 유도")}</h2>
            <T
                en={<p>
                    The curvature regulation makes speed proportional to radius. That form follows from
                    the limit on the turn rate.
                </p>}
                ko={<p>
                    curvature heuristic은 속도를 반경에 비례하게 줄인다. 이 형태는 angular velocity 한계에서 나온다.
                </p>}
            />
            <Proof title={t("Derivation (why speed is proportional to radius)", "유도 (속도를 반경에 비례하게 두는 이유)")}>
                <T
                    en={<>
                        <p>
                            <strong>Setup.</strong> The robot's angular velocity and forward speed are related
                            through the curvature it is driving:
                        </p>
                        <BlockMath math="\omega = \kappa \cdot v"/>
                        <Terms items={[
                            ["\\omega", "the robot's angular velocity, executing the commanded arc (rad/s)"],
                            ["\\kappa", "commanded curvature, the signed reciprocal of the arc's radius (1/m)"],
                            ["v", "commanded forward speed (m/s)"],
                        ]}/>
                        <p>
                            The robot cannot exceed its turn-rate limit at any speed:
                        </p>
                        <BlockMath math="|\omega| \le \omega_{\max}"/>
                        <Terms items={[
                            ["\\omega_{\\max}", "the robot's physical turn-rate limit (rad/s)"],
                        ]}/>
                        <p>
                            Substituting <InlineMath math="\omega = \kappa v"/> and writing the radius as{" "}
                            <InlineMath math="r = 1/|\kappa|"/> turns the turn-rate limit into a speed limit:
                        </p>
                        <BlockMath math="|\kappa|\, v \le \omega_{\max} \quad\Longrightarrow\quad v \le \omega_{\max} \cdot r"/>
                        <Terms items={[
                            ["r", "radius of the commanded arc, the reciprocal of |\\kappa| (meters)"],
                            ["v,\\ \\omega_{\\max}", "as above: commanded speed and the turn-rate limit"],
                        ]}/>
                        <p>
                            To keep <InlineMath math="\omega"/> within its limit, <InlineMath math="v"/>{" "}
                            must stay below a bound proportional to <InlineMath math="r"/>. The curvature
                            regulation does not wait until this bound is reached and then clip{" "}
                            <InlineMath math="\omega"/>. Clipping <InlineMath math="\omega"/> alone would
                            leave <InlineMath math="v"/> too high, and the robot would turn less than
                            intended. Instead, the regulation starts reducing <InlineMath math="v"/> in
                            proportion to <InlineMath math="r"/> at a
                            radius <InlineMath math="r_{\min}"/> chosen with some margin above the radius
                            at which the bound becomes active. The robot then slows smoothly into a tight
                            corner before it reaches the turn-rate limit.
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>가정.</strong> 로봇의 angular velocity와 전진 속도는 현재 따라가는 arc의 곡률로
                            이어진다:
                        </p>
                        <BlockMath math="\omega = \kappa \cdot v"/>
                        <Terms items={[
                            ["\\omega", "명령된 arc를 실행할 때의 로봇 angular velocity (rad/s)"],
                            ["\\kappa", "명령 곡률. arc 반경의 역수, 부호 있음 (1/m)"],
                            ["v", "명령 전진 속도 (m/s)"],
                        ]}/>
                        <p>
                            로봇은 어떤 속도로 달리든 자신의 angular velocity 한계를 넘을 수 없다:
                        </p>
                        <BlockMath math="|\omega| \le \omega_{\max}"/>
                        <Terms items={[
                            ["\\omega_{\\max}", "로봇의 물리적 angular velocity 한계 (rad/s)"],
                        ]}/>
                        <p>
                            <InlineMath math="\omega = \kappa v"/>를 대입하고 반경을{" "}
                            <InlineMath math="r = 1/|\kappa|"/>로 쓰면, angular velocity 한계가 속도 한계로 바뀐다:
                        </p>
                        <BlockMath math="|\kappa|\, v \le \omega_{\max} \quad\Longrightarrow\quad v \le \omega_{\max} \cdot r"/>
                        <Terms items={[
                            ["r", "명령된 arc의 반경. |\\kappa|의 역수 (meters)"],
                            ["v,\\ \\omega_{\\max}", "위와 동일: 명령 속도와 angular velocity 한계"],
                        ]}/>
                        <p>
                            <InlineMath math="\omega"/>를 한계 안에 두려면 <InlineMath math="v"/>가{" "}
                            <InlineMath math="r"/>에 비례하는 상한을 넘지 않아야 한다. curvature heuristic은 이 상한에
                            닿은 뒤에 <InlineMath math="\omega"/>를 자르는 방식이 아니다.{" "}
                            <InlineMath math="\omega"/>만 자르면 <InlineMath math="v"/>가 너무 높게 남아
                            로봇이 의도보다 덜 돈다. 대신 상한이 걸리기 시작하는 반경보다 여유 있게 큰{" "}
                            <InlineMath math="r_{\min}"/>부터 <InlineMath math="v"/>를{" "}
                            <InlineMath math="r"/>에 비례해 줄인다. 그래서 로봇은 angular velocity 한계에 부딪히기
                            전에 매끄럽게 감속하며 급코너로 들어간다.
                        </p>
                    </>}
                />
            </Proof>

            <h2>Demo</h2>
            <T
                en={<p>
                    The sandbox below runs Regulated Pure Pursuit live in your browser. Raise{" "}
                    <InlineMath math="r_{\min}"/> and the robot slows down more in the sharp corners.
                    Raise <InlineMath math="d_{\text{prox}}"/> and it starts braking farther from the
                    narrow gap. The plain pursuit preset lowers both thresholds until they no longer take
                    effect, which switches off the two speed regulations for comparison. The adaptive
                    lookahead and the collision check, which Pure Pursuit does not have, stay on.
                </p>}
                ko={<p>
                    아래 sandbox는 브라우저에서 Regulated Pure Pursuit을 실시간으로 실행한다.{" "}
                    <InlineMath math="r_{\min}"/>을 올리면 급코너에서 더 크게 감속하고,{" "}
                    <InlineMath math="d_{\text{prox}}"/>를 올리면 좁은 통로에서 더 멀리서부터 감속한다.
                    plain pursuit preset은 비교를 위해 두 threshold를 작동하지 않을 만큼 낮춰 두 속도 regulation을
                    끈다. Pure Pursuit에는 없는 adaptive lookahead와 collision checking은 그대로 켜져 있다.
                </p>}
            />
            <RegulatedPurePursuitSandbox/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The implementation below computes the regulations and the collision check in the order
                    given above, and ends with the same curvature-preserving clamp as Pure Pursuit.
                </p>}
                ko={<p>
                    아래 구현은 위에서 설명한 순서대로 regulation과 collision checking을 계산하고, Pure Pursuit과 같은
                    곡률 보존 clamp로 끝난다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [
                            {
                                name: "python/navigation/local_planning/tracking/regulated_pure_pursuit.py",
                                code: regulatedPurePursuitPy,
                                href: `${REPO}/python/navigation/local_planning/tracking/regulated_pure_pursuit.py`,
                            },
                        ],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [
                            {
                                name: "cpp/include/navigation/local_planning/tracking/regulated_pure_pursuit.hpp",
                                code: regulatedPurePursuitHpp,
                                href: `${REPO}/cpp/include/navigation/local_planning/tracking/regulated_pure_pursuit.hpp`,
                            },
                            {
                                name: "cpp/src/local_planning/tracking/regulated_pure_pursuit.cpp",
                                code: regulatedPurePursuitCpp,
                                href: `${REPO}/cpp/src/local_planning/tracking/regulated_pure_pursuit.cpp`,
                            },
                        ],
                    },
                ]}
                caption={t(
                    "The regulations, the collision check, and the curvature-preserving clamp, embedded from the repository sources",
                    "regulation, collision checking, 곡률 보존 clamp. 저장소 소스를 그대로 불러왔다",
                )}
            />

            <h2>References</h2>
            <ol>
                <li>
                    S. Macenski, S. Singh, F. Martin, J. Gines,{" "}
                    <a href="https://doi.org/10.1007/s10514-023-10097-6" target="_blank" rel="noopener noreferrer">
                        <em>Regulated Pure Pursuit for Robot Path Tracking</em>
                    </a>, Autonomous Robots, vol. 47, 2023.
                </li>
                <li>
                    R. C. Coulter,{" "}
                    <a href="https://www.ri.cmu.edu/pub_files/pub3/coulter_r_craig_1992_1/coulter_r_craig_1992_1.pdf"
                       target="_blank" rel="noopener noreferrer">
                        <em>Implementation of the Pure Pursuit Path Tracking Algorithm</em>
                    </a>,
                    Carnegie Mellon University Robotics Institute, Technical Report CMU-RI-TR-92-01, 1992.
                </li>
                <li>
                    S. F. Campbell,{" "}
                    <a href="https://hdl.handle.net/1721.1/42301" target="_blank" rel="noopener noreferrer">
                        <em>Steering Control of an Autonomous Ground Vehicle with Application to the DARPA
                            Urban Challenge</em>
                    </a>, Master's Thesis, Massachusetts Institute of Technology, 2007.
                </li>
                <li>
                    A. Ollero, G. Heredia,{" "}
                    <a href="https://doi.org/10.1109/IROS.1995.525925" target="_blank" rel="noopener noreferrer">
                        <em>Stability Analysis of Mobile Robot Path Tracking</em>
                    </a>, IEEE/RSJ International Conference on Intelligent Robots and Systems, 1995.
                </li>
            </ol>
        </>
    )
}

export default RegulatedPurePursuit
