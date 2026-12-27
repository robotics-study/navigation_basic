import {ReactNode} from "react";
import {T, useTr} from "../../../../libs/i18n";
import Terms from "../../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../../components/math/Tex";
import Pseudocode from "../../../../components/Pseudocode";
import CodeTabs from "../../../../components/CodeTabs";
import TraceReplay from "../../../../components/panels/global/TraceReplay";
import LqrRrtStarSandbox from "../../../../components/panels/global/lqr_rrt_star/LqrRrtStarSandbox";
import lqrPy from "../../../../../../python/navigation/global_planning/sampling/lqr_rrt_star.py?raw";
import lqrCpp from "../../../../../../cpp/src/global_planning/sampling/lqr_rrt_star.cpp?raw";

const REPO = "https://github.com/robotics-study/navigation/blob/main"

// 접이식 논증 블록 — 본문은 직관 중심으로 유지하고, 형식 논증은 원할 때만 편다.
const Proof = ({title, children}: {title: string; children: ReactNode}) => (
    <details className="border border-border rounded-xl px-4 py-3 my-4 bg-surface">
        <summary className="font-semibold cursor-pointer select-none">{title}</summary>
        <div className="pt-3">{children}</div>
    </details>
)

const LqrRrtStar = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    SST grows its tree by propagating <em>random</em> controls and does not need a
                    steering function. The drawback is that it cannot connect a new state to a chosen
                    nearby node, which is what RRT* needs for choose-parent and rewire. RRT* relies on
                    a distance metric and a steering function. On a geometric map both are simple, but
                    for a system with dynamics they are hard to design by hand. LQR-RRT* (Perez,
                    Platt, Konidaris, Kaelbling &amp; Lozano-Pérez, 2012) derives them from a{" "}
                    <em>Linear-Quadratic Regulator</em>. It linearizes the dynamics and chooses a
                    quadratic cost. The LQR cost-to-go then serves as the metric, and the LQR feedback
                    policy, simulated forward, serves as the steering function. For the linear system
                    used here a single Riccati solve at construction is enough, and no two-point
                    boundary-value problem has to be solved.
                </p>}
                ko={<p>
                    SST는 <em>random</em> control을 propagation해 트리를 키우므로 steering function이 필요
                    없다. 대신 새 상태를 원하는 neighborhood 노드에 이을 수 없는데, RRT*의 choose-parent와 rewire는
                    이 연결을 필요로 한다. RRT*에는 거리 metric과 steering function이 있어야 한다. 기하
                    맵에서는 둘 다 간단하지만 dynamics가 있는 시스템에서는 직접 설계하기 어렵다.
                    LQR-RRT*(Perez, Platt, Konidaris, Kaelbling &amp; Lozano-Pérez, 2012)는 이 둘을{" "}
                    <em>Linear-Quadratic Regulator</em>에서 유도한다. dynamics를 선형화하고 quadratic cost를
                    정하면, LQR cost-to-go를 metric으로 쓰고 LQR feedback 정책을 앞으로 시뮬레이션해
                    steering으로 쓸 수 있다. 여기서 쓰는 선형 시스템에서는 planner를 만들 때 Riccati
                    방정식을 한 번만 풀면 되고, two-point boundary value problem은 풀지 않는다.
                </p>}
            />

            <h2>{t("Steering Derived from a Regulator", "LQR에서 유도한 steering")}</h2>
            <T
                en={<>
                    <p>
                        This repository runs LQR-RRT* on a 2D double integrator, the same system as on the
                        Kinodynamic RRT* page. A state is <InlineMath math="(x, y, v_x, v_y)"/> and the
                        control is acceleration. The two axes are independent and identical, so everything
                        below is a <InlineMath math="2\times 2"/> problem per axis with{" "}
                        <InlineMath math="\dot{x} = Ax + Bu"/>. The map only checks the{" "}
                        <InlineMath math="(x, y)"/> projection for collisions with a disc footprint. Given
                        a quadratic cost <InlineMath math="J = \int (x^\top Q x + u^\top R u)\, dt"/>, the
                        LQR solution provides both the metric and the steering:
                    </p>
                    <BlockMath math="\begin{gathered} \mathrm{dist}(a, b) = (a - b)^\top S\,(a - b), \\[6pt] u = -K\,(x - x_{\text{ref}}), \quad K = (R + B^\top P B)^{-1} B^\top P A \end{gathered}"/>
                    <Terms items={[
                        ["a, b", <>two full states <InlineMath math="(x, y, v_x, v_y)"/> whose distance is measured</>],
                        ["x", "the current state under the feedback law (per axis, a position and a velocity)"],
                        ["x_{\\text{ref}}", "the reference state the regulator steers to, here a waypoint at rest (zero velocity)"],
                        ["u", "the control (acceleration) given by the feedback law"],
                        ["A, B", <>the system matrices of the double integrator <InlineMath math="\dot{x}=Ax+Bu"/>, discretized in time</>],
                        ["Q, R", <>the state and control cost weights of <InlineMath math="J"/>, here <InlineMath math="Q=\mathrm{diag}(q_{\text{pos}}, q_{\text{vel}})"/> and <InlineMath math="R=r\,I"/></>],
                        ["P", <><strong>the new term</strong>: the solution of the Riccati equation below, the matrix of the quadratic value function</>],
                        ["S", <><strong>the new term</strong>: the steady-state cost-to-go matrix (the converged <InlineMath math="P"/>), used as the distance metric</>],
                        ["K", <><strong>the new term</strong>: the LQR feedback gain. Simulating <InlineMath math="u=-K(x-x_{\text{ref}})"/> forward is the steering function</>],
                    ]}/>
                    <p>
                        Both <InlineMath math="S"/> and <InlineMath math="K"/> come from the matrix{" "}
                        <InlineMath math="P"/> that solves the discrete algebraic Riccati equation. The
                        system is linear and time-invariant, so <InlineMath math="P"/> does not depend on
                        the state, and both axes share it. It is computed <em>once</em> at construction as
                        the fixed point of the recursion:
                    </p>
                    <BlockMath math="P \;\leftarrow\; Q + A^\top P A - A^\top P B\,(R + B^\top P B)^{-1} B^\top P A"/>
                    <Terms items={[
                        ["P", "the Riccati matrix being iterated, starting from Q until it converges"],
                        ["Q", <>the state cost weight (position and velocity penalty), <InlineMath math="Q \succ 0"/></>],
                        ["R", <>the control cost weight, <InlineMath math="R \succ 0"/></>],
                        ["A, B", "the discretized system matrices of the double integrator"],
                        ["A^\\top P B\\,(R + B^\\top P B)^{-1} B^\\top P A", <><strong>the new term</strong>: the reduction in cost obtained by using feedback. Without it the recursion would be the Lyapunov recursion of the uncontrolled system, which does not converge for a double integrator</>],
                    ]}/>
                    <p>
                        Unlike a Euclidean norm, <InlineMath math="(a-b)^\top S (a-b)"/> also takes the
                        velocity difference into account, so nearest-node selection uses an estimated
                        cost-to-go instead of the position gap alone. In this implementation the tree
                        nodes are at rest and only the samples carry a random velocity, so the velocity
                        terms come from the sample.
                    </p>
                    <p>
                        Each edge is a simulated trajectory. The feedback steers to a waypoint at rest, and
                        because the closed loop is stable the state converges to it. The convergence is
                        asymptotic, so the simulation stops when the position and velocity errors fall
                        below a small tolerance, and the last point is then set to the waypoint. A
                        simulation is discarded if it does not arrive within a fixed number of steps or if
                        it collides. The connection is therefore accurate only up to that tolerance, while
                        the two-point solve of Kinodynamic RRT* reaches the target state exactly.
                    </p>
                </>}
                ko={<>
                    <p>
                        이 저장소는 LQR-RRT*를 2D double integrator에서 돌린다. Kinodynamic RRT* 페이지와 같은
                        시스템이다. 상태는 <InlineMath math="(x, y, v_x, v_y)"/>, control은 가속도다. 두 축은
                        서로 독립이고 식이 같으므로 아래 내용은 모두 축별{" "}
                        <InlineMath math="2\times 2"/> 문제(<InlineMath math="\dot{x} = Ax + Bu"/>)다. 맵은{" "}
                        <InlineMath math="(x, y)"/> projection에 대해 원판 footprint의 충돌만 검사한다. quadratic cost{" "}
                        <InlineMath math="J = \int (x^\top Q x + u^\top R u)\, dt"/>를 정하면 LQR 해에서
                        metric과 steering을 모두 얻는다.
                    </p>
                    <BlockMath math="\begin{gathered} \mathrm{dist}(a, b) = (a - b)^\top S\,(a - b), \\[6pt] u = -K\,(x - x_{\text{ref}}), \quad K = (R + B^\top P B)^{-1} B^\top P A \end{gathered}"/>
                    <Terms items={[
                        ["a, b", <>거리를 재려는 두 상태 <InlineMath math="(x, y, v_x, v_y)"/></>],
                        ["x", "feedback 법칙을 적용받는 현재 상태 (축별로 위치와 속도)"],
                        ["x_{\\text{ref}}", "regulator가 향하는 기준 상태. 여기서는 정지한 waypoint(속도 0)"],
                        ["u", "feedback 법칙이 주는 control(가속도)"],
                        ["A, B", <>double integrator <InlineMath math="\dot{x}=Ax+Bu"/>의 시스템 행렬. 시간에 대해 이산화해 쓴다</>],
                        ["Q, R", <><InlineMath math="J"/>의 상태 비용과 제어 비용 가중치. 여기서는 <InlineMath math="Q=\mathrm{diag}(q_{\text{pos}}, q_{\text{vel}})"/>, <InlineMath math="R=r\,I"/></>],
                        ["P", <><strong>새로 추가된 항</strong>: 아래 Riccati 방정식의 해. quadratic value function의 행렬</>],
                        ["S", <><strong>새로 추가된 항</strong>: 정상 상태의 cost-to-go 행렬(수렴한 <InlineMath math="P"/>). 거리 metric으로 쓴다</>],
                        ["K", <><strong>새로 추가된 항</strong>: LQR feedback gain. <InlineMath math="u=-K(x-x_{\text{ref}})"/>를 앞으로 시뮬레이션한 것이 steering이다</>],
                    ]}/>
                    <p>
                        <InlineMath math="S"/>와 <InlineMath math="K"/>는 모두 discrete algebraic Riccati 방정식의 해{" "}
                        <InlineMath math="P"/>에서 나온다. 시스템이 linear time-invariant라{" "}
                        <InlineMath math="P"/>는 상태에 의존하지 않고 두 축이 함께 쓴다. 그래서 planner를 만들 때
                        아래 점화식을 수렴할 때까지 반복해 <em>한 번</em>만 구한다.
                    </p>
                    <BlockMath math="P \;\leftarrow\; Q + A^\top P A - A^\top P B\,(R + B^\top P B)^{-1} B^\top P A"/>
                    <Terms items={[
                        ["P", "반복해서 갱신하는 Riccati 행렬. Q에서 시작해 수렴할 때까지 돌린다"],
                        ["Q", <>상태 비용 가중치(위치와 속도 penalty), <InlineMath math="Q \succ 0"/></>],
                        ["R", <>제어 비용 가중치, <InlineMath math="R \succ 0"/></>],
                        ["A, B", "이산화한 double integrator의 시스템 행렬"],
                        ["A^\\top P B\\,(R + B^\\top P B)^{-1} B^\\top P A", <><strong>새로 추가된 항</strong>: feedback을 써서 줄어드는 비용. 이 항이 없으면 제어하지 않는 시스템의 Lyapunov 점화식이 되고, double integrator에서는 수렴하지 않는다</>],
                    ]}/>
                    <p>
                        <InlineMath math="(a-b)^\top S (a-b)"/>는 유클리드 norm과 달리 속도 차이도 반영한다.
                        그래서 nearest 노드를 고를 때 위치 차이만 보지 않고 cost-to-go 추정을 쓴다. 이 구현에서
                        트리 노드는 모두 정지 상태이고 sample만 random 속도를 가지므로, 속도 항은 sample의 속도에서
                        나온다.
                    </p>
                    <p>
                        edge는 시뮬레이션으로 얻은 trajectory다. feedback은 정지한 waypoint로 향하고, closed loop가 안정하므로
                        상태가 그 점으로 수렴한다. 수렴은 점근적이라, 위치와 속도 오차가 작은 tolerance 아래로
                        내려가면 시뮬레이션을 멈추고 마지막 점을 waypoint에 맞춘다. 정해진 스텝 안에 도착하지
                        못하거나 중간에 충돌하면 버린다. 따라서 연결은 이 tolerance만큼의 오차를 갖는다. Kinodynamic
                        RRT*의 two-point 풀이는 목표 상태에 정확히 도달한다는 점이 다르다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<ul>
                    <li><strong>Metric and steering from one Riccati solve</strong>: neither a distance
                        function nor a <InlineMath math="\text{steer}()"/> has to be designed by hand
                        for the dynamics.</li>
                    <li><strong>Metric that includes velocity</strong>:{" "}
                        <InlineMath math="(a-b)^\top S(a-b)"/> depends on the velocity difference as
                        well as the position difference, unlike a position-only Euclidean metric.</li>
                    <li><strong>Dynamically feasible edges</strong>: each edge follows the feedback to a
                        waypoint at rest and arrives there within the tolerance (the closed loop{" "}
                        <InlineMath math="A - BK"/> is stable). Choose-parent and rewire use the cost
                        measured along that trajectory.</li>
                    <li><strong>Asymptotic connection</strong>: the simulation approaches the target only
                        asymptotically and is limited to a fixed number of steps. Those that do not
                        arrive are rejected. The two-point solve of Kinodynamic RRT* has no such
                        limit.</li>
                    <li><strong>Cost per iteration</strong>: a Euclidean prefilter to the{" "}
                        <InlineMath math="k"/> nearest nodes, an LQR-metric comparison among them, and
                        one forward simulation per candidate edge in a neighborhood of bounded size.
                        The Riccati equation is solved once, not in every iteration.</li>
                </ul>}
                ko={<ul>
                    <li><strong>Riccati 풀이 한 번으로 metric과 steering을 얻음</strong>: dynamics에 맞는 거리
                        함수나 <InlineMath math="\text{steer}()"/>를 직접 설계할 필요가 없다.</li>
                    <li><strong>속도를 포함하는 metric</strong>:{" "}
                        <InlineMath math="(a-b)^\top S(a-b)"/>는 위치만 보는 유클리드 metric과 달리 위치 차이와
                        속도 차이를 함께 반영한다.</li>
                    <li><strong>dynamics적으로 실행 가능한 edge</strong>: edge는 feedback을 따라 정지한 waypoint로
                        가고 tolerance 안에서 도착한다(closed loop <InlineMath math="A - BK"/>가 안정하다).
                        choose-parent와 rewire는 이 trajectory를 따라 잰 비용을 쓴다.</li>
                    <li><strong>점근적인 연결</strong>: 시뮬레이션은 목표에 점근적으로만 다가가고 스텝 수에
                        제한이 있다. 도착하지 못하면 버린다. Kinodynamic RRT*의 two-point 풀이에는 이런 제한이
                        없다.</li>
                    <li><strong>반복당 비용</strong>: 유클리드 거리로 가까운 <InlineMath math="k"/>개를 추려
                        LQR metric으로 비교하고, 크기가 제한된 neighborhood에서 후보 edge마다 시뮬레이션을 한 번 한다.
                        Riccati 방정식은 반복마다 풀지 않고 처음에 한 번만 푼다.</li>
                </ul>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    The loop is RRT* with the metric and the steering replaced by the LQR versions. It
                    samples a full state, finds the nearest node under the cost-to-go metric, and
                    simulates the feedback toward a waypoint at rest. Choose-parent and rewire then
                    work as usual with these trajectories as edges:
                </p>}
                ko={<p>
                    루프는 RRT*에서 metric과 steering을 LQR에서 얻은 것으로 바꾼 것이다. 위치와 속도를 함께
                    sample로 뽑고, cost-to-go metric으로 nearest 노드를 찾고, 정지한 waypoint 쪽으로 feedback을
                    시뮬레이션한다. 그다음 이 trajectory를 edge로 써서 choose-parent와 rewire를 한다.
                </p>}
            />
            <Pseudocode code={`solve Riccati once → S (metric), K (feedback)      # 0
tree ← {start at rest};  best_goal ← ∞
repeat max_iterations times:
    q ← goal-rest with probability p, else free position + random velocity  # 1
    near ← argmin over k-Euclidean-nearest of (q−·)ᵀ S (q−·)                # 2
    x_new ← rest waypoint ≤ step_size from near toward q                    # 3
    edge ← roll u = −K(x − x_new) forward;  skip if it never arrives / hits # 4
    choose-parent: attach x_new to the min-cost neighbour whose roll reaches it  # 5
    rewire: for each neighbour, if routing through x_new is cheaper, re-roll and reparent  # 6
    if x_new within goal_tol: roll x_new → goal;  if cheaper, publish path  # 7`}/>
            <T
                en={<ol>
                    <li>The Riccati equation is solved once, before the loop. <InlineMath math="S"/>{" "}
                        and <InlineMath math="K"/> are reused for every metric comparison and every
                        simulation.</li>
                    <li>A sample is a <em>full</em> state: the goal at rest with probability{" "}
                        <InlineMath math="p"/>, otherwise a free position with a random velocity.</li>
                    <li>Nearest is found in two stages. A Euclidean prefilter keeps the{" "}
                        <InlineMath math="k"/> closest positions, and the LQR metric{" "}
                        <InlineMath math="(q-\cdot)^\top S (q-\cdot)"/> picks one of them.</li>
                    <li>The extension target is a waypoint at most{" "}
                        <InlineMath math="\text{step\_size}"/> from the near node toward the sample. Its
                        velocity is zero because the feedback can settle only at an equilibrium.</li>
                    <li>Integrate <InlineMath math="u=-K(x-x_{\text{new}})"/> with the control clamped,
                        collision-checking each chord. The edge is discarded if it collides or does not
                        reach the waypoint within the step limit.</li>
                    <li>Choose the parent as in RRT*. Among the neighbors whose trajectory reaches{" "}
                        <InlineMath math="x_{\text{new}}"/>, attach it to the one with the lowest total
                        cost. The near node, which has already been simulated, is the default.</li>
                    <li>Rewire by simulating from <InlineMath math="x_{\text{new}}"/> to each neighbor.
                        A neighbor that becomes cheaper gets a new parent, and the cost change is
                        propagated through its subtree.</li>
                    <li>When a new node lands within <InlineMath math="\text{goal\_tol}"/> of the goal,
                        one more trajectory to the goal at rest is tried, and the best path is replaced
                        only if it improves. The loop uses the full iteration budget.</li>
                </ol>}
                ko={<ol>
                    <li>루프에 들어가기 전에 Riccati 방정식을 한 번 푼다. 여기서 얻은{" "}
                        <InlineMath math="S"/>와 <InlineMath math="K"/>를 모든 metric 비교와 시뮬레이션에
                        쓴다.</li>
                    <li>sample은 위치와 속도를 모두 갖는 <em>전체</em> 상태다. 확률{" "}
                        <InlineMath math="p"/>로 정지한 goal을 뽑고, 아니면 빈 위치에 random 속도를
                        붙인다.</li>
                    <li>nearest는 두 단계로 찾는다. 유클리드 거리로 위치가 가까운{" "}
                        <InlineMath math="k"/>개를 추리고, 그 안에서 LQR metric{" "}
                        <InlineMath math="(q-\cdot)^\top S (q-\cdot)"/>이 가장 작은 노드를 고른다.</li>
                    <li>확장 목표는 near 노드에서 sample 쪽으로 최대{" "}
                        <InlineMath math="\text{step\_size}"/> 떨어진 waypoint다. feedback은 equilibrium point에서만 멈출
                        수 있으므로 속도를 0으로 둔다.</li>
                    <li>control을 clamp한 채 <InlineMath math="u=-K(x-x_{\text{new}})"/>를 적분하며
                        chord마다 collision checking을 한다. 충돌하거나 정해진 스텝 안에 waypoint에 닿지 못하면
                        버린다.</li>
                    <li>RRT*와 같은 방식으로 부모를 고른다. <InlineMath math="x_{\text{new}}"/>까지 trajectory가
                        닿는 neighborhood 노드 중 총비용이 가장 작은 곳에 붙인다. 이미 시뮬레이션한 near 노드가
                        기본값이다.</li>
                    <li><InlineMath math="x_{\text{new}}"/>에서 각 neighborhood 노드로 시뮬레이션해 비용이 줄어드는
                        노드의 부모를 바꾼다. 바뀐 비용은 그 아래 부분 트리 전체에 전달한다.</li>
                    <li>새 노드가 goal에서 <InlineMath math="\text{goal\_tol}"/> 이내에 들어오면 정지한
                        goal까지 trajectory를 한 번 더 시도하고, 비용이 줄어들 때만 최선 경로를 바꾼다. 루프는 정해진
                        반복을 모두 쓴다.</li>
                </ol>}
            />
            <Proof title={t("Why the feedback reaches the rest waypoint", "feedback이 rest waypoint에 도달하는 이유")}>
                <T
                    en={<>
                        <p>
                                <strong>Setup.</strong> Let <InlineMath math="S \succ 0"/> solve the
                                discrete Riccati equation, and let{" "}
                                <InlineMath math="e = x - x_{\text{ref}}"/> be the error from the waypoint
                                at rest. Without control clamping the feedback is{" "}
                                <InlineMath math="u = -Ke"/> and the closed loop is{" "}
                                <InlineMath math="e^{+} = (A - BK)\,e"/>. Take the candidate Lyapunov
                                function <InlineMath math="V(e) = e^\top S e"/>. The Riccati equation can
                                be written in closed-loop form:
                        </p>
                        <BlockMath math="S = Q + K^\top R K + (A - BK)^\top S\,(A - BK)"/>
                        <Terms items={[
                            ["S", "the Riccati solution, used both as the metric and as the Lyapunov matrix"],
                            ["e", <>the error state <InlineMath math="x - x_{\text{ref}}"/> from the rest waypoint</>],
                            ["A - BK", "the closed-loop system matrix under the LQR feedback"],
                            ["Q, R", <>the state and control weights, with <InlineMath math="Q \succ 0"/>, <InlineMath math="R \succ 0"/></>],
                            ["V(e) = e^\\top S e", <><strong>the new term</strong>: the candidate Lyapunov function, equal to the cost-to-go of the error</>],
                        ]}/>
                        <p>
                            Substituting the closed-loop update into the one-step change of{" "}
                            <InlineMath math="V"/> and using that identity:
                        </p>
                        <BlockMath math="V(e^{+}) - V(e) = e^\top\!\big[(A-BK)^\top S (A-BK) - S\big] e = -\,e^\top (Q + K^\top R K)\, e"/>
                        <Terms items={[
                            ["V(e^{+}) - V(e)", "the change in the Lyapunov value over one closed-loop step"],
                            ["Q + K^\\top R K", "the total per-step penalty on the error, combining state and control cost"],
                        ]}/>
                        <p>
                            Since <InlineMath math="Q \succ 0"/> and{" "}
                            <InlineMath math="K^\top R K \succeq 0"/>, the right-hand side is
                            strictly negative for every <InlineMath math="e \neq 0"/>:
                        </p>
                        <BlockMath math="V(e^{+}) - V(e) \;\le\; -\,e^\top Q\, e \;<\; 0 \quad (e \neq 0)"/>
                        <Terms items={[
                            ["e^\\top Q\\, e", <>the position/velocity penalty alone, positive whenever <InlineMath math="e \neq 0"/></>],
                        ]}/>
                        <p>
                                So <InlineMath math="V"/> decreases at every step by at least{" "}
                                <InlineMath math="e^\top Q\, e"/> and is bounded below by 0, which forces{" "}
                                <InlineMath math="e \to 0"/>. The feedback drives the state to the
                                waypoint, so the simulation gets within the reach tolerance after finitely
                                many steps. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                                <strong>가정.</strong> <InlineMath math="S \succ 0"/>가 discrete Riccati
                                방정식의 해이고, 정지한 waypoint와의 오차를{" "}
                                <InlineMath math="e = x - x_{\text{ref}}"/>라 하자. control이 clamp되지
                                않으면 feedback은 <InlineMath math="u = -Ke"/>, closed loop는{" "}
                                <InlineMath math="e^{+} = (A - BK)\,e"/>이다. Lyapunov 함수 후보로{" "}
                                <InlineMath math="V(e) = e^\top S e"/>를 잡는다. Riccati 방정식은 closed loop
                                형태로 다음과 같이 쓸 수 있다.
                        </p>
                        <BlockMath math="S = Q + K^\top R K + (A - BK)^\top S\,(A - BK)"/>
                        <Terms items={[
                            ["S", "Riccati 방정식의 해. metric과 Lyapunov 행렬로 함께 쓴다"],
                            ["e", <>정지한 waypoint와의 오차 <InlineMath math="x - x_{\text{ref}}"/></>],
                            ["A - BK", "LQR feedback을 적용한 closed loop 시스템 행렬"],
                            ["Q, R", <>상태 비용과 제어 비용 가중치, <InlineMath math="Q \succ 0"/>, <InlineMath math="R \succ 0"/></>],
                            ["V(e) = e^\\top S e", <><strong>새로 추가된 항</strong>: Lyapunov 함수 후보. 오차의 cost-to-go와 같다</>],
                        ]}/>
                        <p>
                                한 스텝 동안 <InlineMath math="V"/>의 변화에 closed loop 식을 대입하고 위 식을
                                쓰면
                        </p>
                        <BlockMath math="V(e^{+}) - V(e) = e^\top\!\big[(A-BK)^\top S (A-BK) - S\big] e = -\,e^\top (Q + K^\top R K)\, e"/>
                        <Terms items={[
                            ["V(e^{+}) - V(e)", "closed loop로 한 스텝 진행했을 때 Lyapunov 값의 변화"],
                            ["Q + K^\\top R K", "한 스텝의 총 penalty. 상태 비용과 제어 비용을 합친 것"],
                        ]}/>
                        <p>
                                <InlineMath math="Q \succ 0"/>이고{" "}
                                <InlineMath math="K^\top R K \succeq 0"/>이므로{" "}
                                <InlineMath math="e \neq 0"/>이면 우변은 항상 음수다.
                        </p>
                        <BlockMath math="V(e^{+}) - V(e) \;\le\; -\,e^\top Q\, e \;<\; 0 \quad (e \neq 0)"/>
                        <Terms items={[
                            ["e^\\top Q\\, e", <>위치와 속도 penalty. <InlineMath math="e \neq 0"/>이면 양수다</>],
                        ]}/>
                        <p>
                                따라서 <InlineMath math="V"/>는 매 스텝 적어도{" "}
                                <InlineMath math="e^\top Q\, e"/>만큼 줄고 0보다 작아지지 않으므로{" "}
                                <InlineMath math="e \to 0"/>이다. feedback이 상태를 waypoint로 보내고,
                                시뮬레이션은 유한한 스텝 안에 도달 tolerance 안으로 들어온다.{" "}
                                <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>

            <h2>Demo</h2>
            <T
                en={<p>
                    The sandbox grows one LQR-RRT* tree through three offset blocks, and the car then
                    drives the trajectory it found. The buttons change the control cost{" "}
                    <InlineMath math="r"/>. At <InlineMath math="r = 0.2"/> control is cheap, so the
                    regulator accelerates hard and reaches each waypoint quickly (LQR cost about 34 at
                    seed 1). At <InlineMath math="r = 5"/> control is expensive, the motion is slower,
                    and the cost is about 57 with a tree of similar size. Because every edge goes from
                    rest to rest and both axes share the same gain, the edges are straight in{" "}
                    <InlineMath math="(x, y)"/>. The value of <InlineMath math="r"/> changes the speed
                    along them and the cost used to choose between them. The replay below shows the
                    repository demo on the benchmark grids.
                </p>}
                ko={<p>
                    sandbox는 엇갈려 놓인 블록 세 개 사이로 LQR-RRT* 트리를 키우고, 찾은 trajectory를 차량이
                    주행한다. 버튼은 제어 비용 <InlineMath math="r"/>을 바꾼다.{" "}
                    <InlineMath math="r = 0.2"/>이면 제어가 싸서 크게 가속해 waypoint에 빨리 도착한다(seed
                    1에서 LQR 비용 약 34). <InlineMath math="r = 5"/>이면 제어가 비싸 움직임이 느려지고, 비슷한
                    크기의 트리에서 비용이 약 57이 된다. edge는 모두 정지 상태에서 정지 상태로 가고 두 축의
                    gain이 같으므로 <InlineMath math="(x, y)"/>에서는 직선이다.{" "}
                    <InlineMath math="r"/>에 따라 달라지는 것은 edge 위의 속도와, edge를 고를 때 쓰는 비용이다.
                    아래 replay는 벤치마크 grid에서 저장소 demo를 실행한 기록이다.
                </p>}
            />
            <LqrRrtStarSandbox/>
            <TraceReplay vehicle algo="lqr_rrt_star" maps={["maze01", "open01"]} label={t(
                "Traces from the repository's LQR-RRT* demo. Every edge is an LQR feedback trajectory to a waypoint at rest, and the car follows the path found",
                "저장소 LQR-RRT* demo의 trace. 모든 edge가 정지한 waypoint로 가는 LQR feedback trajectory고, 차량은 찾은 경로를 따라간다",
            )}/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The planner iterates the discrete Riccati recursion once at construction and keeps a
                    tree of rest states in its own node arrays. Each edge stores its LQR cost and its
                    trajectory, so rewiring can propagate costs through a subtree without simulating
                    again. The full source in both languages follows.
                </p>}
                ko={<p>
                    planner는 생성될 때 discrete Riccati 점화식을 한 번 풀고, 정지 상태 노드의 트리를 자체 노드
                    배열로 관리한다. edge마다 LQR 비용과 trajectory를 저장해 두므로, rewire할 때 다시 시뮬레이션하지
                    않고 부분 트리에 비용을 전달한다. 두 언어의 전체 코드는 아래에 있다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [{
                            name: "python/navigation/global_planning/sampling/lqr_rrt_star.py",
                            code: lqrPy,
                            href: `${REPO}/python/navigation/global_planning/sampling/lqr_rrt_star.py`,
                        }],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [{
                            name: "cpp/src/global_planning/sampling/lqr_rrt_star.cpp",
                            code: lqrCpp,
                            href: `${REPO}/cpp/src/global_planning/sampling/lqr_rrt_star.cpp`,
                        }],
                    },
                ]}
                caption={t(
                    "The complete LQR-RRT* implementation, embedded from the repository sources",
                    "LQR-RRT* 전체 구현. 저장소 소스를 그대로 embed 한 것이다",
                )}
            />

            <h2>References</h2>
            <ol>
                <li>
                    A. Perez, R. Platt, G. Konidaris, L. Kaelbling, T. Lozano-Pérez,{" "}
                    <a href="https://doi.org/10.1109/ICRA.2012.6225177" target="_blank"
                       rel="noopener noreferrer">
                        <em>LQR-RRT*: Optimal Sampling-Based Motion Planning with Automatically
                        Derived Extension Heuristics</em>
                    </a>,
                    IEEE International Conference on Robotics and Automation (ICRA), 2012.
                </li>
                <li>
                    S. Karaman, E. Frazzoli,{" "}
                    <a href="https://doi.org/10.1177/0278364911406761" target="_blank"
                       rel="noopener noreferrer">
                        <em>Sampling-based Algorithms for Optimal Motion Planning</em>
                    </a>,
                    The International Journal of Robotics Research, 2011.
                </li>
                <li>
                    S. M. LaValle, J. J. Kuffner,{" "}
                    <a href="https://doi.org/10.1177/02783640122067453" target="_blank"
                       rel="noopener noreferrer">
                        <em>Randomized Kinodynamic Planning</em>
                    </a>,
                    The International Journal of Robotics Research, 2001.
                </li>
            </ol>
        </>
    )
}

export default LqrRrtStar
