import {ReactNode} from "react";
import {T, useTr} from "../../../libs/i18n";
import Terms from "../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../components/math/Tex";
import DwaSandbox from "../../../components/panels/local/dwa/DwaSandbox";
import LocalVelocityWindow from "../../../components/panels/intro/LocalVelocityWindow";
import CodeTabs from "../../../components/CodeTabs";
import Pseudocode from "../../../components/Pseudocode";
import dwaPy from "../../../../../python/navigation/local_planning/reactive/dwa.py?raw";
import dwaHpp from "../../../../../cpp/include/navigation/local_planning/reactive/dwa.hpp?raw";
import dwaCpp from "../../../../../cpp/src/local_planning/reactive/dwa.cpp?raw";

const REPO = "https://github.com/robotics-study/navigation/blob/main"

// 접이식 유도 블록 — 본문 흐름은 직관 중심으로 유지하고, 형식적 전개는 원할 때만 편다.
const Proof = ({title, children}: {title: string; children: ReactNode}) => (
    <details className="border border-border rounded-xl px-4 py-3 my-4 bg-surface">
        <summary className="font-semibold cursor-pointer select-none">{title}</summary>
        <div className="pt-3">{children}</div>
    </details>
)

const Dwa = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    A global planner searches for a path first and leaves the question of how to drive it for
                    later. The Dynamic Window Approach (DWA) does not compute a path. At every control step it
                    looks at the commands the robot's motors can actually deliver in the next cycle and picks the
                    one that best approaches the goal without hitting anything. Dieter Fox, Wolfram Burgard and
                    Sebastian Thrun introduced the method in 1997 for indoor mobile robots that had to react to
                    people and obstacles in real time. It is still used in ROS navigation stacks through
                    implementations such as <code>dwa_local_planner</code> and Nav2's DWB controller.
                </p>}
                ko={<p>
                    global planner는 먼저 경로를 찾고, 그 경로를 어떻게 주행할지는 나중 문제로 남긴다. Dynamic
                    Window Approach(DWA)는 경로를 계산하지 않는다. 매 제어 스텝마다 로봇의 모터가 다음 주기에
                    실제로 낼 수 있는 명령들을 놓고, 충돌 없이 goal에 가장 잘 다가가는 명령을 고른다. Dieter Fox,
                    Wolfram Burgard, Sebastian Thrun이 1997년에 발표했으며, 사람과 장애물에 실시간으로 반응해야
                    하는 실내 이동 로봇을 위한 방법이었다. <code>dwa_local_planner</code>나 Nav2의 DWB controller
                    같은 구현을 통해 지금도 ROS navigation 스택에서 쓰인다.
                </p>}
            />

            <h2>{t("Sampling the Velocity Space", "속도 공간의 sampling")}</h2>
            <T
                en={<>
                    <p>
                        DWA searches over robot <strong>commands</strong> instead of robot positions. A
                        differential-drive robot's command is a pair <InlineMath math="(v, \omega)"/> of forward
                        speed and turn rate, and at any instant only a small region of that plane needs to be
                        considered. R. Simmons' Curvature-Velocity Method (1996) follows the same idea, scoring
                        circular arcs in velocity space rather than in Cartesian space. What characterizes the
                        method of Fox, Burgard and Thrun is that it limits the search to the velocities the motors
                        can reach within one control cycle, which keeps the search small and every candidate
                        executable.
                    </p>
                    <p>
                        Two limits define that region. The robot's top speed and maximum turn rate define the{" "}
                        <strong>space of possible velocities</strong> <InlineMath math="V_s"/>. Its acceleration
                        limits define a smaller region. Starting from the current <InlineMath math="(v, \omega)"/>,
                        one control cycle of length <InlineMath math="\Delta t"/> can only reach velocities
                        within <InlineMath math="\dot v_b \Delta t"/> and <InlineMath math="\dot\omega_b
                        \Delta t"/> of the current ones. That reachable rectangle is the{" "}
                        <strong>dynamic window</strong>. It is centered on the current velocity and moves with it
                        every tick. DWA samples only from the intersection of the two regions. In this
                        implementation the lower speed bound is fixed at zero, so it samples forward motion only and
                        never reverses.
                    </p>
                </>}
                ko={<>
                    <p>
                        DWA는 로봇의 위치 대신 로봇의 <strong>명령</strong>을 탐색한다. differential drive 로봇의 명령은 전진
                        속도와 angular velocity의 쌍 <InlineMath math="(v, \omega)"/>이고, 어느 순간이든 이 평면에서 고려할
                        영역은 일부분이다. R. Simmons의 Curvature-Velocity Method(1996)도 데카르트 공간 대신 속도
                        공간에서 arc를 채점한다는 점에서 발상이 같다. Fox, Burgard, Thrun의 방법은 모터가 한 제어
                        주기 안에 도달할 수 있는 속도로 탐색 범위를 제한한다는 특징이 있다. 덕분에 탐색할 범위가
                        작아지고 모든 후보가 실제로 실행 가능한 명령이 된다.
                    </p>
                    <p>
                        이 범위는 두 종류의 한계로 정해진다. 로봇의 최고 속도와 최대 angular velocity는{" "}
                        <strong>가능한 속도 공간</strong> <InlineMath math="V_s"/>를 정한다. 가속 한계는 그보다 좁은
                        영역을 정한다. 현재 <InlineMath math="(v, \omega)"/>에서 시작해 길이가{" "}
                        <InlineMath math="\Delta t"/>인 제어 주기 한 번 동안에는 현재 속도에서{" "}
                        <InlineMath math="\dot v_b \Delta t"/>, <InlineMath math="\dot\omega_b \Delta t"/>{" "}
                        이내의 속도까지만 도달할 수 있다. 이 도달 가능한 사각형이 <strong>dynamic window</strong>다.
                        현재 속도를 중심으로 하며 tick마다 함께 움직인다. DWA는 두 영역의 교집합에서만 sample을 뽑는다.
                        이 구현은 속도의 하한을 0으로 고정해 전진만 sample로 뽑고 후진은 하지 않는다.
                    </p>
                </>}
            />
            <LocalVelocityWindow/>
            <T
                en={<p>
                    Each sampled command is rolled out over a short horizon and scored with one objective. The
                    objective combines three things with fixed weights: whether the command points the robot at the
                    goal, whether it keeps distance from obstacles, and whether it is fast:
                </p>}
                ko={<p>
                    뽑은 후보 명령은 각각 짧은 horizon만큼 rollout한 뒤 하나의 목적함수로 채점한다. 목적함수는 로봇을
                    goal 쪽으로 향하게 하는지, 장애물과 거리를 두는지, 빠른지를 고정된 가중치로 합친다:
                </p>}
            />
            <BlockMath math="G(v, \omega) = \alpha \cdot H(v, \omega) + \beta \cdot C(v, \omega) + \gamma \cdot V(v, \omega)"/>
            <T
                en={<Terms items={[
                    ["G", <>the total score of candidate <InlineMath math="(v, \omega)"/>. The admissible
                        candidate with the highest score becomes the command</>],
                    ["H", "goal-heading alignment. It approaches 1 as the rollout endpoint faces the goal"],
                    ["C", "normalized clearance: the smallest obstacle distance along the rollout, capped at a fixed limit"],
                    ["V", "normalized speed. Faster candidates score higher, which favors progress over standing still"],
                    ["\\alpha,\\ \\beta,\\ \\gamma", "the weights of the three terms"],
                ]}/>}
                ko={<Terms items={[
                    ["G", <>후보 <InlineMath math="(v, \omega)"/>의 총점. admissible 후보 중 총점이 가장 높은 것이
                        명령이 된다</>],
                    ["H", "goal 방향 정렬도. rollout 종점에서 heading이 goal을 향할수록 1에 가깝다"],
                    ["C", "정규화된 clearance. rollout 중 장애물에 가장 가까웠던 거리이며 고정된 상한이 있다"],
                    ["V", "정규화된 속도. 빠를수록 점수가 높아 제자리에 있기보다 전진하게 한다"],
                    ["\\alpha,\\ \\beta,\\ \\gamma", "세 항의 가중치"],
                ]}/>}
            />
            <T
                en={<p>
                    Each candidate is scored independently of the others. The original paper normalizes the terms
                    and smooths the objective across the candidates. This implementation uses fixed normalization
                    constants instead, so a candidate's score does not depend on what else was sampled in the same
                    tick.
                </p>}
                ko={<p>
                    각 후보는 다른 후보와 무관하게 채점한다. 원 논문은 항들을 정규화하고 후보들에 걸쳐 목적함수를
                    smoothing한다. 이 구현은 정규화 상수를 고정해, 같은 tick에 어떤 후보가 함께 뽑혔는지가 점수에 영향을
                    주지 않게 했다.
                </p>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<>
                    <ul>
                        <li><strong>Cost: <InlineMath math="O(n_v \cdot n_\omega \cdot n_k)"/> per
                            tick.</strong> Each of the <InlineMath math="n_v \cdot n_\omega"/> sampled commands is
                            rolled out at <InlineMath math="n_k"/> points along its arc and checked against the
                            obstacle map at each. With typical sample counts this is a few hundred pose evaluations
                            per control cycle, and all of it is recomputed every tick.</li>
                        <li><strong>Purely local.</strong> The rollout horizon is a few seconds at most, so DWA does
                            not know about an obstacle around the corner or a dead end beyond the horizon. In a real
                            stack it is the fast, reactive layer paired with a global planner.</li>
                        <li><strong>It gets stuck in local minima.</strong> In a U-shaped dead end, the candidates
                            that move forward hit the wall during the rollout and are rejected, and the candidates
                            that turn away score lower on heading. The remaining best choice is to barely move, so
                            the robot slows down and stops in front of the wall.</li>
                        <li><strong>No formal optimality.</strong> <InlineMath math="G"/> is maximized over a finite
                            sample, and the weights <InlineMath math="\alpha, \beta, \gamma"/> are tuned by hand. The
                            goal is a safe and reasonable command every tick, not global efficiency.</li>
                    </ul>
                </>}
                ko={<>
                    <ul>
                        <li><strong>비용: tick당 <InlineMath math="O(n_v \cdot n_\omega \cdot n_k)"/>.</strong>{" "}
                            sample로 뽑은 명령 <InlineMath math="n_v \cdot n_\omega"/>개를 각각 arc 위{" "}
                            <InlineMath math="n_k"/>개 지점으로 rollout하고, 지점마다 장애물 지도와 대조한다. 일반적인
                            sample 수라면 제어 주기당 pose를 수백 번 평가하며, 매 tick 전부 다시 계산한다.</li>
                        <li><strong>국소적이다.</strong> rollout horizon은 길어야 몇 초다. 그래서 모퉁이 너머의
                            장애물이나 horizon 밖의 막다른 길은 알지 못한다. 실제 스택에서는 global planner와 함께
                            쓰이며, 빠르게 반응하는 층을 맡는다.</li>
                        <li><strong>local minimum에 갇힌다.</strong> U자 막다른 길에서 앞으로 가는 후보는 rollout 중에
                            벽에 부딪혀 탈락하고, 방향을 트는 후보는 heading 점수가 낮다. 결국 거의 움직이지 않는
                            후보가 선택되어 로봇은 벽 앞에서 느려지다가 멈춘다.</li>
                        <li><strong>형식적인 최적성은 없다.</strong> <InlineMath math="G"/>는 유한한 sample에서만
                            최대화되고, 가중치 <InlineMath math="\alpha, \beta, \gamma"/>는 손으로 튜닝한다. 전역적인
                            효율보다 매 tick 안전하고 쓸 만한 명령을 내는 것이 목표다.</li>
                    </ul>
                </>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    The only thing carried between ticks is the velocity the robot is currently executing. The
                    dynamic window is centered on it and recomputed every tick. The candidate chosen in the last
                    tick has no other influence on this one.
                </p>}
                ko={<p>
                    tick 사이에 이어지는 것은 로봇이 지금 내고 있는 속도뿐이다. dynamic window는 매번 이 속도를
                    중심으로 다시 계산한다. 지난 tick에서 뽑힌 후보는 그 외에 이번 선택에 영향을 주지 않는다.
                </p>}
            />
            <Pseudocode code={`v_max_eff ← v_max * min(1, remaining_to_goal / slow_radius)      # 1
window_v ← [v_a - v_dot_b*dt, v_a + v_dot_b*dt] ∩ [v_min, v_max_eff]  # 2
window_omega ← [omega_a - omega_dot_b*dt, omega_a + omega_dot_b*dt] ∩ [-omega_max, omega_max]  # 3
best ← none
for v in uniform_grid(window_v, n_v):                              # 4
    for omega in uniform_grid(window_omega, n_omega):
        rollout ← arc(pose, v, omega, sim_time, n_k)                # 5
        if collides(rollout): continue                              # 6
        clearance ← min_k dist_to_nearest(rollout_k) - footprint_r  # 7
        if not admissible(v, omega, clearance): continue             # 8
        G ← alpha*heading(rollout) + beta*C(clearance) + gamma*(v/v_max)  # 9
        if best is none or G > best.G: best ← (v, omega, G)
if best is none:                                                    # 10
    return decelerate(v_a, omega_a)
return (best.v, best.omega)`}/>
            <T
                en={<ol>
                    <li>Lower the top of the speed range near the goal. Inside{" "}
                        <InlineMath math="\text{slow\_radius}"/> the effective maximum speed decreases linearly with
                        the remaining distance, so the robot does not arrive fast and brake hard at the goal.</li>
                    <li>Build the speed range of the window: the current forward speed plus or minus one tick of
                        acceleration, clipped to the absolute speed limits and the cap from step 1.</li>
                    <li>Build the turn-rate range the same way, clipped to the absolute turn-rate limit.</li>
                    <li>Scan the window on a fixed uniform grid, with <InlineMath math="v"/> in the outer loop
                        and <InlineMath math="\omega"/> in the inner loop. No random sampling is involved. The fixed
                        traversal order makes tie-breaking, and therefore the whole search, reproducible.</li>
                    <li>For each sampled command, predict where the robot goes if it holds that command for the
                        rollout horizon. The motion is an arc of constant curvature, evaluated in closed form at a
                        handful of points.</li>
                    <li>Discard the candidate if the robot's footprint touches an obstacle at any of those points. It
                        gets no score.</li>
                    <li>For the survivors, measure clearance: the smallest distance from a rollout point to the
                        nearest obstacle, minus the footprint radius.</li>
                    <li>Check admissibility: can the robot brake to a stop within that clearance at its acceleration
                        limits? A fast candidate with open space ahead passes. A fast candidate that comes too close
                        to a wall is rejected even if its rollout does not collide.</li>
                    <li>Score every candidate that passed both checks with <InlineMath math="G"/> and keep the
                        best.</li>
                    <li><strong>Pitfall:</strong> it is possible that no candidate in the window is admissible, when
                        every direction is blocked too close to stop in time. In that case, brake at the acceleration
                        limits and try again next tick, when the window is centered on a lower speed. Executing a
                        rejected candidate instead could cause a collision.</li>
                </ol>}
                ko={<ol>
                    <li>goal 근처에서는 먼저 속도의 상한을 낮춘다. <InlineMath math="\text{slow\_radius}"/> 안에서는
                        유효 최고 속도가 남은 거리에 비례해 줄어든다. 그래서 로봇이 빠르게 도착해 goal 앞에서
                        급제동하는 일이 없다.</li>
                    <li>window의 속도 범위를 만든다. 현재 전진 속도에서 한 tick 동안 가감속할 수 있는 만큼의 범위를
                        잡고, 절대 속도 한계와 1단계에서 낮춘 상한으로 자른다.</li>
                    <li>angular velocity 범위도 같은 방식으로 만들고 절대 angular velocity 한계로 자른다.</li>
                    <li>window를 고정된 균등 grid로 훑는다. 바깥 루프는 <InlineMath math="v"/>, 안쪽 루프는{" "}
                        <InlineMath math="\omega"/>이고 난수는 쓰지 않는다. 순회 순서가 고정돼 있어 동점 처리와 탐색
                        전체를 재현할 수 있다.</li>
                    <li>뽑은 명령마다 그 명령을 rollout horizon 동안 유지했을 때 로봇이 어디로 가는지 예측한다. trajectory는
                        곡률이 일정한 arc이고, 그 위의 몇 개 지점을 closed-form으로 계산한다.</li>
                    <li>그중 어느 지점에서든 로봇의 footprint가 장애물에 닿으면 후보를 버린다. 점수도 매기지
                        않는다.</li>
                    <li>남은 후보의 clearance를 잰다. rollout 지점에서 가장 가까운 장애물까지의 거리 중 최솟값에서
                        footprint 반경을 뺀 값이다.</li>
                    <li>admissibility를 확인한다. 가속 한계로 제동했을 때 그 clearance 안에서 멈출 수 있는지 보는
                        것이다. 앞이 트인 빠른 후보는 통과한다. 벽에 너무 가까이 가는 빠른 후보는 rollout이 충돌하지
                        않더라도 여기서 걸러진다.</li>
                    <li>두 검사를 통과한 후보를 <InlineMath math="G"/>로 채점하고 가장 좋은 것을 기억해 둔다.</li>
                    <li><strong>주의할 점.</strong> window 안에 admissible한 후보가 하나도 없을 수 있다. 모든 방향이 제때
                        멈출 수 없을 만큼 가까이 막혀 있는 경우다. 이때는 가속 한계로 감속하고, 더 낮은 속도를 중심으로
                        한 window로 다음 tick에 다시 시도한다. 탈락한 후보를 그냥 실행하면 충돌할 수 있다.</li>
                </ol>}
            />
            <T
                en={<p>
                    Step 5 uses a closed form for that arc. Holding <InlineMath math="(v, \omega)"/> fixed for the
                    whole rollout makes the path a circular arc, and every point on it has an exact expression. The
                    rollout evaluates that expression at a few sample times instead of integrating the motion in
                    small steps.
                </p>}
                ko={<p>
                    5단계는 이 arc의 closed-form을 쓴다. rollout 내내 <InlineMath math="(v, \omega)"/>를 고정하면
                    경로는 arc가 되고 그 위의 모든 점을 정확한 식으로 쓸 수 있다. 그래서 운동을 잘게 나눠 적분하지
                    않고 몇 개의 sample 시각에서 이 식을 바로 계산한다.
                </p>}
            />
            <Proof title={t("Derivation (constant-curvature arc rollout)", "유도 (일정 곡률 arc rollout)")}>
                <T
                    en={<>
                        <p>
                            <strong>Setup.</strong> A differential-drive robot at pose{" "}
                            <InlineMath math="(x, y, \theta)"/>, driven at a constant forward speed{" "}
                            <InlineMath math="v"/> and turn rate <InlineMath math="\omega"/>, follows the
                            unicycle kinematics:
                        </p>
                        <BlockMath math="\dot x = v\cos\theta, \qquad \dot y = v\sin\theta, \qquad \dot\theta = \omega"/>
                        <Terms items={[
                            ["\\dot x,\\ \\dot y", "time derivatives of the robot's world position"],
                            ["\\dot\\theta", "time derivative of heading, which is the turn rate"],
                            ["v", "commanded forward speed, held constant over the rollout"],
                            ["\\omega", "commanded turn rate, held constant over the rollout"],
                            ["\\theta", "robot heading, measured from the world x-axis"],
                        ]}/>
                        <p>
                            <strong>Heading.</strong> With <InlineMath math="\omega"/> constant, the third equation
                            can be integrated on its own. Heading changes linearly from its start
                            value <InlineMath math="\theta_0"/>.
                        </p>
                        <BlockMath math="\theta(t) = \theta_0 + \omega t"/>
                        <Terms items={[
                            ["\\theta(t)", "heading at time t into the rollout"],
                            ["\\theta_0", "heading at the start of the rollout"],
                            ["\\omega", "constant turn rate, as above"],
                            ["t", "elapsed time since the rollout began"],
                        ]}/>
                        <p>
                            <strong>Position (<InlineMath math="\omega \ne 0"/>).</strong> Substituting{" "}
                            <InlineMath math="\theta(t)"/> into <InlineMath math="\dot x"/> and{" "}
                            <InlineMath math="\dot y"/> and integrating from <InlineMath math="0"/> to{" "}
                            <InlineMath math="t"/> gives both coordinates in closed form:
                        </p>
                        <BlockMath math="x(t) = x_0 + \frac{v}{\omega}\big(\sin(\theta_0 + \omega t) - \sin\theta_0\big)"/>
                        <Terms items={[
                            ["x(t)", "world x-coordinate at time t"],
                            ["x_0", "world x-coordinate at the start of the rollout"],
                            ["v,\\ \\omega", "constant forward speed and turn rate, as above"],
                            ["\\theta_0", "starting heading, as above"],
                            ["t", "elapsed rollout time, as above"],
                        ]}/>
                        <BlockMath math="y(t) = y_0 - \frac{v}{\omega}\big(\cos(\theta_0 + \omega t) - \cos\theta_0\big)"/>
                        <Terms items={[
                            ["y(t)", "world y-coordinate at time t"],
                            ["y_0", "world y-coordinate at the start of the rollout"],
                            ["v,\\ \\omega,\\ \\theta_0,\\ t", "as above"],
                        ]}/>
                        <p>
                            These are the parametric equations of a circle. The robot follows an arc of fixed radius
                            determined by the ratio of the two commands.
                        </p>
                        <BlockMath math="R = \frac{v}{\omega}"/>
                        <Terms items={[
                            ["R", "signed radius of the circular arc the command traces"],
                            ["v", "constant forward speed, as above"],
                            ["\\omega", "constant turn rate, as above. Its sign fixes the turn direction"],
                        ]}/>
                        <p>
                            <strong>Straight-line limit (<InlineMath math="\omega \to 0"/>).</strong> As the turn
                            rate goes to zero, the radius goes to infinity and the arc straightens. Taking the
                            limit <InlineMath math="\omega \to 0"/> in the position equations leaves straight-line
                            motion along the starting heading:
                        </p>
                        <BlockMath math="\lim_{\omega \to 0} x(t) = x_0 + v t\cos\theta_0, \qquad \lim_{\omega \to 0} y(t) = y_0 + v t\sin\theta_0"/>
                        <Terms items={[
                            ["x(t),\\ y(t)", "world coordinates at time t in the zero-turn-rate limit"],
                            ["x_0,\\ y_0", "starting world position, as above"],
                            ["v", "constant forward speed, as above"],
                            ["\\theta_0", "starting heading, now the fixed direction of travel"],
                            ["t", "elapsed rollout time, as above"],
                        ]}/>
                        <p>
                            So a constant command produces either a circular arc
                            (<InlineMath math="\omega \ne 0"/>) or a straight line
                            (<InlineMath math="\omega = 0"/>). Step 5 evaluates these closed-form expressions at a few
                            values of <InlineMath math="t"/>. For a constant command this is both cheaper than
                            numerical integration and exact.
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>가정.</strong> pose <InlineMath math="(x, y, \theta)"/>에 있는 differential drive 로봇이
                            일정한 전진 속도 <InlineMath math="v"/>와 angular velocity <InlineMath math="\omega"/>로 움직이면
                            unicycle kinematics를 따른다:
                        </p>
                        <BlockMath math="\dot x = v\cos\theta, \qquad \dot y = v\sin\theta, \qquad \dot\theta = \omega"/>
                        <Terms items={[
                            ["\\dot x,\\ \\dot y", "로봇 world 위치의 시간 미분"],
                            ["\\dot\\theta", "heading의 시간 미분. angular velocity와 같다"],
                            ["v", "rollout 내내 고정된 명령 전진 속도"],
                            ["\\omega", "rollout 내내 고정된 명령 angular velocity"],
                            ["\\theta", "world x축에서 잰 로봇 heading"],
                        ]}/>
                        <p>
                            <strong>Heading.</strong> <InlineMath math="\omega"/>가 일정하면 세 번째 식은 단독으로
                            적분할 수 있다. heading은 시작값 <InlineMath math="\theta_0"/>에서 선형으로 변한다.
                        </p>
                        <BlockMath math="\theta(t) = \theta_0 + \omega t"/>
                        <Terms items={[
                            ["\\theta(t)", "rollout 시작 후 시간 t에서의 heading"],
                            ["\\theta_0", "rollout 시작 시점의 heading"],
                            ["\\omega", "일정한 angular velocity, 위와 동일"],
                            ["t", "rollout 시작 이후 경과 시간"],
                        ]}/>
                        <p>
                            <strong>위치 (<InlineMath math="\omega \ne 0"/>).</strong>{" "}
                            <InlineMath math="\theta(t)"/>를 <InlineMath math="\dot x"/>,{" "}
                            <InlineMath math="\dot y"/>에 대입하고 <InlineMath math="0"/>부터{" "}
                            <InlineMath math="t"/>까지 적분하면 두 좌표가 closed-form으로 나온다:
                        </p>
                        <BlockMath math="x(t) = x_0 + \frac{v}{\omega}\big(\sin(\theta_0 + \omega t) - \sin\theta_0\big)"/>
                        <Terms items={[
                            ["x(t)", "시간 t에서의 world x좌표"],
                            ["x_0", "rollout 시작 시점의 world x좌표"],
                            ["v,\\ \\omega", "일정한 전진 속도와 angular velocity, 위와 동일"],
                            ["\\theta_0", "시작 heading, 위와 동일"],
                            ["t", "경과 rollout 시간, 위와 동일"],
                        ]}/>
                        <BlockMath math="y(t) = y_0 - \frac{v}{\omega}\big(\cos(\theta_0 + \omega t) - \cos\theta_0\big)"/>
                        <Terms items={[
                            ["y(t)", "시간 t에서의 world y좌표"],
                            ["y_0", "rollout 시작 시점의 world y좌표"],
                            ["v,\\ \\omega,\\ \\theta_0,\\ t", "위와 동일"],
                        ]}/>
                        <p>
                            이 두 식은 원의 매개변수 방정식이다. 로봇은 반지름이 일정한 arc를 따라가고, 반지름은 두
                            명령의 비로 정해진다.
                        </p>
                        <BlockMath math="R = \frac{v}{\omega}"/>
                        <Terms items={[
                            ["R", "명령이 그리는 arc의 부호 있는 반지름"],
                            ["v", "일정한 전진 속도, 위와 동일"],
                            ["\\omega", "일정한 angular velocity, 위와 동일. 부호가 회전 방향을 정한다"],
                        ]}/>
                        <p>
                            <strong>직선 극한 (<InlineMath math="\omega \to 0"/>).</strong> angular velocity가 0에 가까워지면
                            반지름이 무한히 커지고 arc가 펴진다. 위치 식에{" "}
                            <InlineMath math="\omega \to 0"/>인 극한을 취하면 시작 heading 방향의 직선 운동이 남는다:
                        </p>
                        <BlockMath math="\lim_{\omega \to 0} x(t) = x_0 + v t\cos\theta_0, \qquad \lim_{\omega \to 0} y(t) = y_0 + v t\sin\theta_0"/>
                        <Terms items={[
                            ["x(t),\\ y(t)", "angular velocity가 0인 극한에서 시간 t의 world 좌표"],
                            ["x_0,\\ y_0", "시작 world 위치, 위와 동일"],
                            ["v", "일정한 전진 속도, 위와 동일"],
                            ["\\theta_0", "시작 heading. 이 경우 진행 방향이 된다"],
                            ["t", "경과 rollout 시간, 위와 동일"],
                        ]}/>
                        <p>
                            따라서 일정한 명령이 그리는 trajectory는 arc(<InlineMath math="\omega \ne 0"/>)이거나 직선(
                            <InlineMath math="\omega = 0"/>)이다. 5단계는 이 closed-form 식을 몇 개의{" "}
                            <InlineMath math="t"/> 값에서 계산한다. 명령이 일정하면 수치 적분보다 계산이 적고 결과도
                            정확하다.
                        </p>
                    </>}
                />
            </Proof>

            <h2>{t("The Admissible Velocity Bound", "Admissible 속도의 유도")}</h2>
            <T
                en={<p>
                    The admissibility check in step 8 is a stopping-distance condition, applied once to the forward
                    speed and once to the turn rate.
                </p>}
                ko={<p>
                    8단계의 admissibility 판정은 정지거리 조건이다. 전진 속도와 angular velocity에 각각 한 번씩 적용한다.
                </p>}
            />
            <Proof title={t("Derivation (stopping-distance bound)", "유도 (정지거리 부등식)")}>
                <T
                    en={<>
                        <p>
                            <strong>Setup.</strong> Suppose the robot moves at speed <InlineMath math="v"/> and
                            starts braking now at its maximum deceleration <InlineMath math="\dot v_b"/>. Under
                            constant deceleration, <InlineMath math="v^2 = v_0^2 - 2\dot v_b d"/> gives the distance
                            covered until the final speed is zero:
                        </p>
                        <BlockMath math="d_{\text{stop}} = \frac{v^2}{2\dot v_b}"/>
                        <Terms items={[
                            ["d_{\\text{stop}}", "distance covered before the robot comes to a stop under maximum braking"],
                            ["v", "forward speed at the moment braking begins"],
                            ["\\dot v_b", "magnitude of the linear acceleration limit, i.e. the maximum deceleration"],
                        ]}/>
                        <p>
                            <strong>Requirement.</strong> For the candidate to be safe, this stopping distance must
                            not exceed the clearance available, <InlineMath math="\text{dist}"/>:
                        </p>
                        <BlockMath math="\frac{v^2}{2\dot v_b} \le \text{dist}"/>
                        <Terms items={[
                            ["\\text{dist}", "minimum clearance sampled along the rollout"],
                            ["v,\\ \\dot v_b", "as above: speed and maximum deceleration"],
                        ]}/>
                        <p>
                            Multiply through by <InlineMath math="2\dot v_b"/> and take the positive square root,
                            since both sides are non-negative:
                        </p>
                        <BlockMath math="v \le \sqrt{2 \cdot \text{dist} \cdot \dot v_b}"/>
                        <Terms items={[
                            ["v", "forward speed a candidate must keep within this bound to be admissible"],
                            ["\\text{dist},\\ \\dot v_b", "as above"],
                        ]}/>
                        <p>
                            Applying the same condition to the turn rate, with the angular deceleration
                            limit <InlineMath math="\dot\omega_b"/> in place of <InlineMath math="\dot v_b"/>, gives
                            the second half of the check:
                        </p>
                        <BlockMath math="|\omega| \le \sqrt{2 \cdot \text{dist} \cdot \dot\omega_b}"/>
                        <Terms items={[
                            ["\\omega", "turn rate a candidate must keep within this bound (in magnitude) to be admissible"],
                            ["\\dot\\omega_b", "magnitude of the angular acceleration limit, i.e. the maximum angular deceleration"],
                            ["\\text{dist}", "as above. Both inequalities use the same clearance"],
                        ]}/>
                        <p>
                            A candidate is admissible only if both inequalities hold. In the original paper,{" "}
                            <InlineMath math="\text{dist}"/> is the distance to the nearest obstacle measured along
                            the candidate's arc. This implementation uses the minimum clearance sampled along a
                            finite rollout instead, as a conservative approximation.
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>가정.</strong> 속도 <InlineMath math="v"/>로 움직이던 로봇이 지금부터 최대
                            감속도 <InlineMath math="\dot v_b"/>로 제동한다고 하자. 등감속 운동의 식{" "}
                            <InlineMath math="v^2 = v_0^2 - 2\dot v_b d"/>에서 나중 속도를 0으로 두면 정지할 때까지
                            이동하는 거리가 나온다:
                        </p>
                        <BlockMath math="d_{\text{stop}} = \frac{v^2}{2\dot v_b}"/>
                        <Terms items={[
                            ["d_{\\text{stop}}", "최대 감속으로 정지할 때까지 이동하는 거리"],
                            ["v", "제동을 시작하는 순간의 전진 속도"],
                            ["\\dot v_b", "선가속 한계의 크기. 곧 최대 감속도"],
                        ]}/>
                        <p>
                            <strong>요구 조건.</strong> 후보가 안전하려면 이 정지거리가 남아 있는 clearance{" "}
                            <InlineMath math="\text{dist}"/>를 넘지 않아야 한다:
                        </p>
                        <BlockMath math="\frac{v^2}{2\dot v_b} \le \text{dist}"/>
                        <Terms items={[
                            ["\\text{dist}", "rollout을 따라 sample로 잰 최소 clearance"],
                            ["v,\\ \\dot v_b", "위와 동일. 속도와 최대 감속도"],
                        ]}/>
                        <p>
                            양변에 <InlineMath math="2\dot v_b"/>를 곱하고 양의 제곱근을 취한다. 양변 모두 음수가
                            아니므로 부등호는 그대로다:
                        </p>
                        <BlockMath math="v \le \sqrt{2 \cdot \text{dist} \cdot \dot v_b}"/>
                        <Terms items={[
                            ["v", "이 부등식을 만족해야 admissible한 전진 속도"],
                            ["\\text{dist},\\ \\dot v_b", "위와 동일"],
                        ]}/>
                        <p>
                            같은 조건을 angular velocity에도 적용한다. <InlineMath math="\dot v_b"/> 자리에 각가속 한계{" "}
                            <InlineMath math="\dot\omega_b"/>를 넣으면 판정의 나머지 절반이 나온다:
                        </p>
                        <BlockMath math="|\omega| \le \sqrt{2 \cdot \text{dist} \cdot \dot\omega_b}"/>
                        <Terms items={[
                            ["\\omega", "이 부등식을 만족해야 admissible한 angular velocity"],
                            ["\\dot\\omega_b", "각가속 한계의 크기. 곧 최대 각감속도"],
                            ["\\text{dist}", "위와 동일. 두 부등식이 같은 clearance를 쓴다"],
                        ]}/>
                        <p>
                            두 부등식을 모두 만족하는 후보만 admissible하다. 원 논문에서{" "}
                            <InlineMath math="\text{dist}"/>는 후보의 arc를 따라 잰, 가장 가까운 장애물까지의
                            거리다. 이 구현은 그 대신 유한한 rollout에서 sample로 잰 최소 clearance를 쓴다. 실제 거리를
                            보수적으로 근사한 값이다.
                        </p>
                    </>}
                />
            </Proof>

            <h2>Demo</h2>
            <T
                en={<p>
                    The sandbox below runs DWA live in your browser. Every arc sampled this tick is drawn as a thin
                    line fanning out from the robot, colored by whether it passed the collision and admissibility
                    checks. The chosen arc is drawn thick and bright. In the sudden wall preset, more arcs are
                    rejected as the robot approaches the wall. In the dead end, the robot slows down inside the trap
                    and stops.
                </p>}
                ko={<p>
                    아래 sandbox는 브라우저에서 DWA를 직접 실행한다. 이번 tick에 뽑은 모든 arc가 로봇에서 뻗어
                    나가는 가는 선으로 그려지고, 충돌·admissibility 검사를 통과했는지에 따라 색이 다르다. 선택된
                    arc는 굵고 밝게 그려진다. sudden wall preset에서는 로봇이 벽에 다가갈수록 탈락하는 arc가 늘어난다.
                    막다른 길에서는 로봇이 안쪽에서 점점 느려지다가 멈춘다.
                </p>}
            />
            <DwaSandbox/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The implementation below follows the algorithm above: the window intersection, the uniform grid
                    with v outside and omega inside, the closed-form arc rollout, and the objective with fixed
                    normalization. The code is the repository source itself.
                </p>}
                ko={<p>
                    아래 구현은 위 알고리즘을 그대로 따른다. window 교집합, v를 바깥 루프로 omega를 안쪽 루프로 도는
                    균등 grid, closed-form arc rollout, 고정 정규화를 쓰는 목적함수로 이루어진다. 코드는 저장소의 실제
                    소스다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [
                            {
                                name: "python/navigation/local_planning/reactive/dwa.py",
                                code: dwaPy,
                                href: `${REPO}/python/navigation/local_planning/reactive/dwa.py`,
                            },
                        ],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [
                            {
                                name: "cpp/include/navigation/local_planning/reactive/dwa.hpp",
                                code: dwaHpp,
                                href: `${REPO}/cpp/include/navigation/local_planning/reactive/dwa.hpp`,
                            },
                            {
                                name: "cpp/src/local_planning/reactive/dwa.cpp",
                                code: dwaCpp,
                                href: `${REPO}/cpp/src/local_planning/reactive/dwa.cpp`,
                            },
                        ],
                    },
                ]}
                caption={t(
                    "The window intersection, rollout, and fixed-normalization scoring, embedded from the repository sources",
                    "window 교집합, rollout, 고정 정규화 채점. 저장소 소스를 그대로 불러온 것이다",
                )}
            />

            <h2>References</h2>
            <ol>
                <li>
                    D. Fox, W. Burgard, S. Thrun,{" "}
                    <a href="https://doi.org/10.1109/100.580977" target="_blank" rel="noopener noreferrer">
                        <em>The Dynamic Window Approach to Collision Avoidance</em>
                    </a>, IEEE Robotics & Automation Magazine, vol. 4, no. 1, pp. 23–33, 1997.
                </li>
                <li>
                    R. Simmons,{" "}
                    <a href="https://doi.org/10.1109/ROBOT.1996.511023" target="_blank" rel="noopener noreferrer">
                        <em>The Curvature-Velocity Method for Local Obstacle Avoidance</em>
                    </a>, Proceedings of IEEE International Conference on Robotics and Automation (ICRA), 1996.
                </li>
            </ol>
        </>
    )
}

export default Dwa
