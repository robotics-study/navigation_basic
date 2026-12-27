import {ReactNode} from "react";
import {T, useTr} from "../../../../libs/i18n";
import Terms from "../../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../../components/math/Tex";
import Pseudocode from "../../../../components/Pseudocode";
import CodeTabs from "../../../../components/CodeTabs";
import TraceReplay from "../../../../components/panels/global/TraceReplay";
import KinodynamicSandbox from "../../../../components/panels/global/kinodynamic_rrt_star/KinodynamicSandbox";
import kinoPy from "../../../../../../python/navigation/global_planning/sampling/kinodynamic_rrt_star.py?raw";
import kinoCpp from "../../../../../../cpp/src/global_planning/sampling/kinodynamic_rrt_star.cpp?raw";

const REPO = "https://github.com/robotics-study/navigation/blob/main"

// 접이식 논증 블록 — 본문은 직관 중심으로 유지하고, 형식 논증은 원할 때만 편다.
const Proof = ({title, children}: {title: string; children: ReactNode}) => (
    <details className="border border-border rounded-xl px-4 py-3 my-4 bg-surface">
        <summary className="font-semibold cursor-pointer select-none">{title}</summary>
        <div className="pt-3">{children}</div>
    </details>
)

const KinodynamicRrtStar = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    The geometric RRT* on the earlier pages draws a <em>straight</em> edge between
                    two states and uses its Euclidean length as the cost. That fits a robot that can
                    move in any direction at any time. A body with momentum cannot. A point mass
                    controlled by acceleration keeps its velocity, so the trajectory to a target
                    state is generally a curve, and its cost depends on time and control effort
                    rather than distance. Kinodynamic RRT* (Webb &amp; van den Berg, 2013) keeps the
                    structure of RRT* and replaces two parts. The straight edge becomes the
                    trajectory of a fixed-final-state, free-final-time optimal controller for a
                    controllable linear system, and the Euclidean metric becomes the cost of that
                    trajectory.
                </p>}
                ko={<p>
                    앞에서 본 기하 RRT*는 두 상태를 <em>직선</em> edge로 잇고 유클리드 길이를 비용으로
                    쓴다. 언제든 아무 방향으로나 움직일 수 있는 로봇이라면 이것으로 충분하다. 관성이 있는
                    물체는 그렇게 움직이지 못한다. 가속도로 제어하는 질점은 속도가 이어지므로 목표 상태까지의
                    trajectory가 대개 곡선이고, 비용도 거리가 아니라 시간과 제어 입력의 크기로 정해진다.
                    Kinodynamic RRT*(Webb &amp; van den Berg, 2013)는 RRT*의 구조를 유지하고 두 가지를
                    바꾼다. 직선 edge 대신, 제어 가능한 선형 시스템에서 최종 상태는 고정하고 최종 시간은
                    자유롭게 둔 최적 제어 trajectory를 쓴다. 거리 metric으로는 유클리드 거리 대신 그 trajectory의 비용을
                    쓴다.
                </p>}
            />

            <h2>{t("Fixed-Final-State, Free-Final-Time Controller", "fixed-final-state, free-final-time controller")}</h2>
            <T
                en={<>
                    <p>
                        The repository uses a 2D double integrator. The state is a position and a
                        velocity <InlineMath math="(x, y, v_x, v_y)"/>, the control is acceleration, and
                        the cost{" "}
                        <InlineMath math="J = \int_0^\tau \bigl(1 + r\,u^\top u\bigr)\,dt"/> weighs
                        time against control effort. The map knows nothing about velocity. It only
                        checks the <InlineMath math="(x, y)"/> projection of the trajectory for
                        collisions, using a disc footprint. To connect two states, the planner has to
                        find the arrival time. For a fixed final time <InlineMath math="t"/>, the
                        minimum-effort cost is a sum over the two axes:
                    </p>
                    <BlockMath math="c(t) = t + r\left(\frac{C_3}{t^3} + \frac{C_2}{t^2} + \frac{C_1}{t}\right)"/>
                    <Terms items={[
                        ["c(t)", "the cost of arriving at the target state at time t with the minimum-effort control"],
                        ["t", "the arrival time, the only free variable left to optimize"],
                        ["r", <>the control penalty (<code>control_weight</code> in the config). A larger <InlineMath math="r"/> makes control more expensive, so trajectories become smoother and slower</>],
                        ["C_1", <><strong>the new term</strong>: <InlineMath math="\sum_{\text{axes}} 4\,(v_0^2 + v_0 v_1 + v_1^2)"/>, the coefficient that depends only on the endpoint velocities</>],
                        ["C_2", <><strong>the new term</strong>: <InlineMath math="\sum_{\text{axes}} -12\,a\,(v_0 + v_1)"/>, the position-velocity coupling coefficient</>],
                        ["C_3", <><strong>the new term</strong>: <InlineMath math="\sum_{\text{axes}} 12\,a^2"/>, the position-gap coefficient</>],
                        ["a", <>the per-axis position gap <InlineMath math="p_1 - p_0"/> between the two states</>],
                        ["v_0, v_1", "the per-axis start and end velocities of the two states"],
                    ]}/>
                    <p>
                        The first term grows with the arrival time, and the terms in parentheses are the
                        control effort, which grows when the arrival is rushed. When the positions
                        differ, <InlineMath math="c(t)"/> goes to infinity at both ends and has a
                        minimum in between. Setting <InlineMath math="c'(t) = 0"/> and clearing the
                        denominator gives a depressed quartic. The optimal arrival time is the positive
                        real root with the smallest <InlineMath math="c"/>:
                    </p>
                    <BlockMath math="t^4 - r\,C_1\,t^2 - 2r\,C_2\,t - 3r\,C_3 = 0 \qquad\Longrightarrow\qquad \tau^\ast = \arg\min_{t > 0} c(t)"/>
                    <Terms items={[
                        ["t", "the arrival time being solved for. The quartic is c'(t) = 0 multiplied by t⁴"],
                        ["r", "the control penalty, which weighs control cost against time"],
                        ["C_1, C_2, C_3", <>the same velocity, coupling, and position-gap coefficients as in <InlineMath math="c(t)"/> above</>],
                        ["\\tau^\\ast", <><strong>the new term</strong>: the optimal arrival time, the positive real root of the quartic that minimizes <InlineMath math="c(t)"/></>],
                    ]}/>
                    <p>
                        The connection cost <InlineMath math="c(\tau^\ast)"/> takes the place of
                        Euclidean distance in geometric RRT*. It is used as the nearest-neighbor metric
                        and as the choose-parent and rewire cost. The trajectory with this cost is the
                        unique cubic that matches the positions and velocities at both endpoints, that
                        is, the Hermite interpolant that minimizes{" "}
                        <InlineMath math="\int\lVert u\rVert^2"/>. Collision checking runs along this
                        curve.
                    </p>
                </>}
                ko={<>
                    <p>
                        저장소는 2D double integrator를 쓴다. 상태는 위치와 속도{" "}
                        <InlineMath math="(x, y, v_x, v_y)"/>, control은 가속도이고, 비용{" "}
                        <InlineMath math="J = \int_0^\tau \bigl(1 + r\,u^\top u\bigr)\,dt"/>는 시간과 제어
                        입력의 크기를 함께 센다. 맵은 속도를 모른다. trajectory를{" "}
                        <InlineMath math="(x, y)"/>로 projection한 뒤 원판 footprint로 충돌만 검사한다. 두 상태를
                        이으려면 도달 시간을 구해야 한다. 최종 시간 <InlineMath math="t"/>를 고정하면 제어
                        입력을 최소로 쓰는 비용은 두 축의 합으로 나뉜다.
                    </p>
                    <BlockMath math="c(t) = t + r\left(\frac{C_3}{t^3} + \frac{C_2}{t^2} + \frac{C_1}{t}\right)"/>
                    <Terms items={[
                        ["c(t)", "시간 t에 목표 상태에 도달하도록 제어 입력을 최소로 쓸 때의 비용"],
                        ["t", "도달 시간. 최적화할 변수로 이것 하나만 남는다"],
                        ["r", <>제어 penalty(config의 <code>control_weight</code>). <InlineMath math="r"/>이 클수록 제어 입력의 비용이 커져 trajectory가 완만하고 느려진다</>],
                        ["C_1", <><strong>새로 추가된 항</strong>: <InlineMath math="\sum_{\text{axes}} 4\,(v_0^2 + v_0 v_1 + v_1^2)"/>, 양 끝 속도로만 정해지는 계수</>],
                        ["C_2", <><strong>새로 추가된 항</strong>: <InlineMath math="\sum_{\text{axes}} -12\,a\,(v_0 + v_1)"/>, 위치와 속도가 함께 들어가는 계수</>],
                        ["C_3", <><strong>새로 추가된 항</strong>: <InlineMath math="\sum_{\text{axes}} 12\,a^2"/>, 위치 차이로 정해지는 계수</>],
                        ["a", <>두 상태의 축별 위치 차이 <InlineMath math="p_1 - p_0"/></>],
                        ["v_0, v_1", "축별 시작 속도와 끝 속도"],
                    ]}/>
                    <p>
                        첫 항은 도달 시간이 길수록 커지고, 괄호 안은 제어 입력의 비용이라 서둘러 도착할수록
                        커진다. 두 상태의 위치가 다르면 <InlineMath math="c(t)"/>는 양 끝에서 무한대로 가고 그
                        사이에 최솟값이 있다. <InlineMath math="c'(t) = 0"/>으로 놓고 분모를 없애면 depressed
                        quartic이 된다. 그 양의 실근 중 <InlineMath math="c"/>가 가장 작은 것이 최적 도달
                        시간이다.
                    </p>
                    <BlockMath math="t^4 - r\,C_1\,t^2 - 2r\,C_2\,t - 3r\,C_3 = 0 \qquad\Longrightarrow\qquad \tau^\ast = \arg\min_{t > 0} c(t)"/>
                    <Terms items={[
                        ["t", "구하려는 도달 시간. quartic은 c'(t) = 0에 t⁴을 곱한 것이다"],
                        ["r", "시간에 대한 제어 비용의 비중을 정하는 제어 penalty"],
                        ["C_1, C_2, C_3", <>위 <InlineMath math="c(t)"/>에 나온 세 계수와 같다</>],
                        ["\\tau^\\ast", <><strong>새로 추가된 항</strong>: 최적 도달 시간. quartic의 양의 실근 중 <InlineMath math="c(t)"/>를 최소로 만드는 것</>],
                    ]}/>
                    <p>
                        연결 비용 <InlineMath math="c(\tau^\ast)"/>는 기하 RRT*의 유클리드 거리를 대신한다.
                        nearest를 고르는 metric으로도, choose-parent와 rewire의 비용으로도 쓴다. 이 비용을
                        갖는 trajectory는 양 끝의 위치와 속도를 모두 맞추는 유일한 3차식이다. 곧{" "}
                        <InlineMath math="\int\lVert u\rVert^2"/>를 최소화하는 Hermite 보간이며, collision checking은
                        이 곡선을 따라 한다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<ul>
                    <li><strong>Exact steering in closed form</strong>: for a controllable linear
                        system the fixed-final-state controller reaches any target state, so{" "}
                        <InlineMath math="x_{\text{new}}"/> is the sample itself and no{" "}
                        <InlineMath math="\eta"/>-step truncation is needed. SST avoids steering.
                        Kinodynamic RRT* keeps it and solves a quartic for every connection.</li>
                    <li><strong>Dynamically feasible edges</strong>: every edge is a double-integrator
                        trajectory with matching velocities at the nodes, so a body with momentum can
                        follow the returned path, unlike a path made of straight lines.</li>
                    <li><strong>Asymptotically optimal</strong>: Webb &amp; van den Berg (2013) extend
                        the RRT* result (Karaman &amp; Frazzoli, 2011) to this cost when the
                        neighborhood shrinks at the required rate. This implementation uses a fixed
                        position radius and caps the neighborhood at <InlineMath math="K"/> nodes, so
                        the theorem does not apply to it directly.</li>
                    <li><strong>Cost per iteration</strong>: one quartic solve per candidate
                        connection. A Euclidean prefilter keeps the <InlineMath math="K"/> nearest
                        nodes before the optimal costs are compared, and the neighborhood is also
                        capped at <InlineMath math="K"/>, so the number of solves stays bounded on
                        dense trees.</li>
                    <li><strong>Linear dynamics only</strong>: the closed form needs{" "}
                        <InlineMath math="x' = Ax + Bu"/>. Nonlinear dynamics need a linearization or a
                        numerical two-point boundary-value solve. SST avoids that cost because it does
                        not steer.</li>
                </ul>}
                ko={<ul>
                    <li><strong>closed form의 정확한 steering</strong>: 제어 가능한 선형 시스템에서는 최종
                        상태를 고정한 제어기가 어떤 목표 상태에도 도달한다. 그래서{" "}
                        <InlineMath math="x_{\text{new}}"/>는 sample 자체이고, <InlineMath math="\eta"/>{" "}
                        길이로 자르지 않는다. SST는 steering을 쓰지 않지만 Kinodynamic RRT*는 steering을
                        유지하고, 그 대신 연결마다 quartic을 푼다.</li>
                    <li><strong>dynamics적으로 실행 가능한 edge</strong>: 모든 edge가 double integrator의
                        trajectory고 노드에서 속도도 이어진다. 직선을 이은 경로와 달리 관성이 있는 물체가 따라갈 수
                        있다.</li>
                    <li><strong>asymptotically optimal</strong>: Webb &amp; van den Berg(2013)는 neighborhood가 필요한 속도로
                        줄어들 때 RRT*의 결과(Karaman &amp; Frazzoli, 2011)가 이 비용에서도 성립함을
                        보였다. 이 구현은 위치 반경을 고정하고 neighborhood를 <InlineMath math="K"/>개로 제한하므로
                        이 정리가 그대로 적용되지는 않는다.</li>
                    <li><strong>반복당 비용</strong>: 후보 연결마다 quartic을 한 번 푼다. 최적 비용을 비교하기
                        전에 유클리드 거리로 가까운 <InlineMath math="K"/>개를 추리고, neighborhood도{" "}
                        <InlineMath math="K"/>개로 제한한다. 그래서 트리가 빽빽해져도 푸는 횟수에 상한이
                        있다.</li>
                    <li><strong>선형 dynamics에만 적용</strong>: closed form을 쓰려면{" "}
                        <InlineMath math="x' = Ax + Bu"/>여야 한다. 비선형 dynamics에서는 선형화하거나
                        two-point boundary value problem을 수치적으로 풀어야 한다. SST는 steering을 하지 않으므로 이
                        비용이 없다.</li>
                </ul>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    The loop is the RRT* loop with the new cost. It samples a full state, finds the
                    parent with the lowest cost, attaches the new node, rewires, and tries to
                    connect to the goal:
                </p>}
                ko={<p>
                    루프는 RRT*와 같고 비용만 다르다. 위치와 속도를 함께 sample로 뽑고, 비용이 가장 작은
                    부모를 찾아 붙이고, rewire한 뒤 goal 연결을 시도한다.
                </p>}
            />
            <Pseudocode code={`V ← {x_start (at rest)};  best ← ∞
repeat max_iterations times:
    x_rand ← goal rest-state w.p. p, else (random position, random velocity)  # 1
    x_sel ← node of min optimal cost c*(·, x_rand) among the K nearest        # 2
    x_new ← x_rand           # optimal steering reaches the sample exactly
    N ← tree nodes within neighbor_radius of x_new                            # 3
    attach x_new to argmin over N ∪ {x_sel} of cost(v) + c*(v, x_new)         # 4
    for v in N: if cost(x_new) + c*(x_new, v) < cost(v): rewire v under x_new # 5
    if x_new within goal_tol of goal and steering to goal beats best:         # 6
        best ← that cost;  publish the improved trajectory`}/>
            <T
                en={<ol>
                    <li>Sample a full 4D state. Besides the position it has a random velocity in{" "}
                        <InlineMath math="[-v_{\max}, v_{\max}]^2"/>. When the goal is sampled, it is
                        the goal at rest (zero velocity).</li>
                    <li>Nearest is measured by the connection cost <InlineMath math="c^\ast"/>, not by
                        distance. Solving it against every node in each iteration is too slow, so a
                        Euclidean prefilter keeps the <InlineMath math="K"/> closest nodes and the one
                        with the lowest cost is chosen among them.</li>
                    <li>The neighborhood is defined by a position radius, which is cheap to test, and
                        capped at the <InlineMath math="K"/> nearest nodes to bound the work per
                        iteration.</li>
                    <li>Choose the parent. Each candidate edge is the optimal trajectory. It is
                        feasible when the curve, sampled into waypoints, is collision-free along its
                        whole length.</li>
                    <li>Rewire as in RRT*, with optimal trajectories as edges. When a node changes its
                        parent, only the accumulated costs below it change, so the new cost is
                        propagated down the subtree without solving any steering again.</li>
                    <li>The best arrival at the goal is tracked separately from the tree. When a new
                        node lands within <InlineMath math="\text{goal\_tol}"/> of the goal, it is
                        steered to the goal at rest and the cheapest collision-free arrival is kept. If
                        the new node is the goal state itself, its own cost is the arrival cost. The
                        loop uses the full iteration budget to improve the solution (anytime).</li>
                </ol>}
                ko={<ol>
                    <li>4D 상태 전체를 sample로 뽑는다. 위치와 함께{" "}
                        <InlineMath math="[-v_{\max}, v_{\max}]^2"/>에서 뽑은 random 속도를 갖는다. goal을
                        뽑을 때는 정지 상태(속도 0)로 둔다.</li>
                    <li>nearest는 거리가 아니라 연결 비용 <InlineMath math="c^\ast"/>로 고른다. 반복마다 모든
                        노드에 대해 이 비용을 풀면 너무 느리므로, 유클리드 거리로 가까운{" "}
                        <InlineMath math="K"/>개를 먼저 추리고 그 안에서 비용이 가장 작은 노드를
                        고른다.</li>
                    <li>neighborhood는 계산이 싼 위치 반경으로 정하고, 반복당 작업량을 제한하려고 가까운{" "}
                        <InlineMath math="K"/>개까지만 쓴다.</li>
                    <li>부모를 고른다. 후보 edge는 모두 최적 trajectory다. 곡선을 waypoint로 나눠 전 구간에 충돌이
                        없어야 edge로 쓸 수 있다.</li>
                    <li>RRT*처럼 rewire하고, edge로는 최적 trajectory를 쓴다. 노드의 부모가 바뀌면 그 아래의 누적
                        비용만 달라진다. 그래서 steering을 다시 풀지 않고 바뀐 비용을 부분 트리로
                        전달한다.</li>
                    <li>goal까지의 최선 도착은 트리와 따로 기록한다. 새 노드가 goal에서{" "}
                        <InlineMath math="\text{goal\_tol}"/> 이내에 들어오면 goal의 정지 상태로 steering하고,
                        충돌이 없는 도착 중 비용이 가장 작은 것을 남긴다. 새 노드가 goal 상태 자체이면 그
                        노드의 비용이 곧 도착 비용이다. 남은 반복을 모두 써서 해를 개선한다(anytime).</li>
                </ol>}
            />
            <Proof title={t("Why a finite optimal arrival time exists", "유한한 최적 도달 시간이 존재하는 이유")}>
                <T
                    en={<>
                        <p>
                            <strong>Setup.</strong> Take two states with a nonzero position gap, so{" "}
                            <InlineMath math="C_3 = \sum_{\text{axes}} 12\,a^2 > 0"/>. Also{" "}
                            <InlineMath math="C_1 = \sum_{\text{axes}} 4\,(v_0^2 + v_0 v_1 + v_1^2) \ge 0"/>,{" "}
                            because each summand can be written as a sum of squares. Consider{" "}
                            <InlineMath math="c(t)"/> on <InlineMath math="(0, \infty)"/>.
                        </p>
                        <p>
                            As <InlineMath math="t \to 0^+"/> the <InlineMath math="1/t^3"/> term, whose
                            coefficient is positive, dominates the others:
                        </p>
                        <BlockMath math="c(t) \;\ge\; \frac{r\,C_3}{t^3} - \frac{r\,\lvert C_2\rvert}{t^2} - \frac{r\,C_1}{t} \;\xrightarrow[t \to 0^+]{}\; +\infty"/>
                        <Terms items={[
                            ["c(t)", "arrival cost at fixed final time t"],
                            ["r", "the effort penalty, r > 0"],
                            ["C_1", <>velocity coefficient, <InlineMath math="\ge 0"/></>],
                            ["C_2", "position-velocity coupling coefficient, any sign"],
                            ["C_3", <>position-gap coefficient, <InlineMath math="> 0"/> here</>],
                            ["t", "the arrival time"],
                        ]}/>
                        <p>
                                As <InlineMath math="t \to \infty"/> the terms in parentheses vanish and
                                the linear term dominates:
                        </p>
                        <BlockMath math="c(t) \;=\; t + r\!\left(\frac{C_3}{t^3} + \frac{C_2}{t^2} + \frac{C_1}{t}\right) \;=\; t + o(1) \;\xrightarrow[t \to \infty]{}\; +\infty"/>
                        <Terms items={[
                            ["c(t)", "arrival cost at fixed final time t"],
                            ["t", "the linear time term, which dominates as t grows"],
                            ["o(1)", <>the bracketed terms, each <InlineMath math="\to 0"/> as <InlineMath math="t \to \infty"/></>],
                            ["r, C_1, C_2, C_3", "the effort penalty and the three cost coefficients as above"],
                        ]}/>
                        <p>
                            <InlineMath math="c"/> is continuous on{" "}
                            <InlineMath math="(0, \infty)"/> and diverges at both ends, so it
                            attains a global minimum at some interior{" "}
                            <InlineMath math="\tau^\ast > 0"/>, where{" "}
                            <InlineMath math="c'(\tau^\ast) = 0"/>. Multiplying{" "}
                            <InlineMath math="c'(t) = 0"/> by <InlineMath math="t^4"/> gives the
                            quartic, so <InlineMath math="\tau^\ast"/> is one of its positive real
                            roots, and the planner selects the root of least{" "}
                            <InlineMath math="c"/>. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>가정.</strong> 두 상태의 위치가 다르다고 하자. 그러면{" "}
                            <InlineMath math="C_3 = \sum_{\text{axes}} 12\,a^2 > 0"/>이다. 또 합의 각 항을
                            제곱의 합으로 쓸 수 있으므로{" "}
                            <InlineMath math="C_1 = \sum_{\text{axes}} 4\,(v_0^2 + v_0 v_1 + v_1^2) \ge 0"/>{" "}
                            이다. <InlineMath math="(0, \infty)"/>에서 <InlineMath math="c(t)"/>를 살펴본다.
                        </p>
                        <p>
                            <InlineMath math="t \to 0^+"/>이면 계수가 양수인{" "}
                            <InlineMath math="1/t^3"/> 항이 나머지보다 훨씬 커진다.
                        </p>
                        <BlockMath math="c(t) \;\ge\; \frac{r\,C_3}{t^3} - \frac{r\,\lvert C_2\rvert}{t^2} - \frac{r\,C_1}{t} \;\xrightarrow[t \to 0^+]{}\; +\infty"/>
                        <Terms items={[
                            ["c(t)", "최종 시간을 t로 고정했을 때의 도달 비용"],
                            ["r", "제어 penalty, r > 0"],
                            ["C_1", <>속도 계수, <InlineMath math="\ge 0"/></>],
                            ["C_2", "위치와 속도가 함께 들어가는 계수. 부호는 정해져 있지 않다"],
                            ["C_3", <>위치 차이 계수. 여기서는 <InlineMath math="> 0"/></>],
                            ["t", "도달 시간"],
                        ]}/>
                        <p>
                                <InlineMath math="t \to \infty"/>이면 괄호 안은 0으로 가고 선형 항만 커진다.
                        </p>
                        <BlockMath math="c(t) \;=\; t + r\!\left(\frac{C_3}{t^3} + \frac{C_2}{t^2} + \frac{C_1}{t}\right) \;=\; t + o(1) \;\xrightarrow[t \to \infty]{}\; +\infty"/>
                        <Terms items={[
                            ["c(t)", "최종 시간을 t로 고정했을 때의 도달 비용"],
                            ["t", "시간에 대한 선형 항. t가 커지면 이 항이 비용을 정한다"],
                            ["o(1)", <>괄호 안의 항들. <InlineMath math="t \to \infty"/>에서 각각 0으로 간다</>],
                            ["r, C_1, C_2, C_3", "위와 같은 제어 penalty와 세 계수"],
                        ]}/>
                        <p>
                                <InlineMath math="c"/>는 <InlineMath math="(0, \infty)"/>에서 연속이고 양
                                끝에서 무한대로 간다. 따라서 내부의 어떤{" "}
                                <InlineMath math="\tau^\ast > 0"/>에서 global minimum을 갖고, 그 점에서{" "}
                                <InlineMath math="c'(\tau^\ast) = 0"/>이다.{" "}
                                <InlineMath math="c'(t) = 0"/>에 <InlineMath math="t^4"/>을 곱하면 quartic이
                                되므로 <InlineMath math="\tau^\ast"/>는 그 양의 실근 중 하나다. planner는 그중{" "}
                                <InlineMath math="c"/>가 가장 작은 근을 고른다.{" "}
                                <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>

            <h2>Demo</h2>
            <T
                en={<p>
                    The sandbox grows one tree around a diagonal wall attached to the top-left corner,
                    so the only way through is around its free end in the middle. The double
                    integrator has momentum, so the car rounds that end in a wide arc instead of
                    turning a sharp corner. Raise the control penalty <InlineMath math="r"/> from 0.3
                    to 3.0 and the trajectories become smoother and slower, and the cost rises from
                    about 30 to about 56 (seed 1). The replay below shows the repository demo on the
                    benchmark grids. Every edge is an optimal double-integrator trajectory, and
                    rewiring moves nodes to cheaper parents.
                </p>}
                ko={<p>
                    sandbox는 왼쪽 위 모서리에 붙은 대각선 벽을 돌아가는 트리를 키운다. 지나갈 수 있는 곳은
                    맵 가운데 있는 벽의 끝뿐이다. double integrator에는 관성이 있어서, 차가 벽 끝을 급하게
                    꺾지 않고 넓은 arc를 그리며 돈다. 제어 penalty <InlineMath math="r"/>을 0.3에서 3.0으로
                    올리면 trajectory가 완만하고 느려지며 비용은 약 30에서 56으로 오른다(seed 1). 아래 replay는
                    벤치마크 grid에서 저장소 demo를 실행한 기록이다. 모든 edge가 double integrator의 최적
                    trajectory고, rewire는 노드를 비용이 더 작은 부모로 옮긴다.
                </p>}
            />
            <KinodynamicSandbox/>
            <TraceReplay vehicle algo="kinodynamic_rrt_star" maps={["maze01", "open01"]} label={t(
                "Traces from the repository's Kinodynamic RRT* demo. Every edge is an optimal double-integrator trajectory, and the car follows the returned path",
                "저장소 Kinodynamic RRT* demo의 trace. 모든 edge가 double integrator의 최적 trajectory고, 차는 반환된 경로를 따라간다",
            )}/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The planner implements the double-integrator dynamics and the closed-form steering
                    (quartic solve for <InlineMath math="\tau^\ast"/>, cubic Hermite for the
                    trajectory) with its own node arrays, because the shared sampling tree supports
                    only Euclidean edges. The map is queried only on the{" "}
                    <InlineMath math="(x, y)"/> projection. The full source in both languages follows.
                </p>}
                ko={<p>
                    planner는 double integrator dynamics와 closed form의 steering(
                    <InlineMath math="\tau^\ast"/>를 구하는 quartic 풀이와 trajectory를 만드는 3차 Hermite)을
                    자체 노드 배열로 구현한다. 공용 sampling 트리는 유클리드 edge만 지원하기 때문이다. 맵에는{" "}
                    <InlineMath math="(x, y)"/> projection만 넘긴다. 두 언어의 전체 코드는 아래에 있다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [{
                            name: "python/navigation/global_planning/sampling/kinodynamic_rrt_star.py",
                            code: kinoPy,
                            href: `${REPO}/python/navigation/global_planning/sampling/kinodynamic_rrt_star.py`,
                        }],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [{
                            name: "cpp/src/global_planning/sampling/kinodynamic_rrt_star.cpp",
                            code: kinoCpp,
                            href: `${REPO}/cpp/src/global_planning/sampling/kinodynamic_rrt_star.cpp`,
                        }],
                    },
                ]}
                caption={t(
                    "The complete Kinodynamic RRT* implementation, embedded from the repository sources",
                    "Kinodynamic RRT* 전체 구현. 저장소 소스를 그대로 embed 한 것이다",
                )}
            />

            <h2>References</h2>
            <ol>
                <li>
                    D. J. Webb, J. van den Berg,{" "}
                    <a href="https://doi.org/10.1109/ICRA.2013.6631299" target="_blank"
                       rel="noopener noreferrer">
                        <em>Kinodynamic RRT*: Asymptotically Optimal Motion Planning for Robots
                            with Linear Dynamics</em>
                    </a>,
                    IEEE International Conference on Robotics and Automation (ICRA), 2013.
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

export default KinodynamicRrtStar
