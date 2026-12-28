import {ReactNode} from "react";
import {T, useTr} from "../../libs/i18n";
import Terms from "../../components/math/Terms";
import {BlockMath, InlineMath} from "../../components/math/Tex";
import DiscretizeVsSample from "../../components/panels/intro/DiscretizeVsSample";
import SearchVsSampleLive from "../../components/panels/intro/SearchVsSampleLive";

// navigation stack 파이프라인 다이어그램 — 외부 자산 없이 토큰 색만으로 그린다.
const StackBox = ({label, sub, accent}: {label: string; sub: string; accent?: boolean}) => (
    <div className={`flex-1 min-w-[120px] rounded-xl border px-3 py-2 text-center ${
        accent ? "border-[var(--accent)] bg-[color-mix(in_srgb,var(--accent)_10%,transparent)]" : "border-border bg-surface"}`}>
        <div className="font-semibold text-sm">{label}</div>
        <div className="text-xs text-muted">{sub}</div>
    </div>
)

const Arrow = ({label}: {label: string}) => (
    <div className="flex flex-col items-center justify-center px-1 text-muted">
        <span className="text-xs">{label}</span>
        <span aria-hidden="true">→</span>
    </div>
)

const StackDiagram = ({children}: {children?: ReactNode}) => {
    const t = useTr()
    return (
        <div className="my-5">
            <div className="flex flex-wrap items-stretch gap-1.5">
                <StackBox label={t("Map + Goal", "Map + Goal")} sub={t("known world", "알려진 지도")}/>
                <Arrow label="plan"/>
                <StackBox label="Global Planner" sub={t("this section", "이 섹션")} accent/>
                <Arrow label="path"/>
                <StackBox label="Local Planner" sub={t("follow + avoid", "추종 + 회피")}/>
                <Arrow label="cmd"/>
                <StackBox label={t("Robot", "로봇")} sub={t("sensors feed back", "센서 feedback")}/>
            </div>
            {children}
        </div>
    )
}

const GlobalPlanning = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    Global planning finds a route from the start to the goal on a given map. Path
                    tracking, obstacle avoidance, and multi-robot coordination usually assume that
                    such a route already exists. This section covers the algorithms that produce it.
                </p>}
                ko={<p>
                    Global planning은 주어진 지도에서 시작점부터 목표까지 가는 경로를 찾는 일이다.
                    경로 추종, 장애물 회피, 다중 로봇 조율은 대개 이 경로가 이미 있다고 보고
                    동작한다. 이 섹션에서는 그 경로를 만드는 알고리즘을 다룬다.
                </p>}
            />

            <h2>{t("The Problem", "문제 정의")}</h2>
            <T
                en={<>
                    <p>
                        Given a map of the environment, a start
                        state <InlineMath math="s"/>, and a goal state <InlineMath math="g"/>, find a
                        collision-free path from <InlineMath math="s"/> to <InlineMath math="g"/>.
                        The path should minimize a cost such as length if possible, and a guarantee of
                        optimality or bounded suboptimality is desirable. Three assumptions
                        distinguish this problem from the later parts of the stack:
                    </p>
                    <ul>
                        <li>The map is <strong>known in advance</strong> as an occupancy grid, a graph,
                            or a list of geometric obstacles. D* Lite and AD* are exceptions: they start
                            without a map.</li>
                        <li>Planning happens <strong>before moving</strong>, so it can take
                            milliseconds to seconds.</li>
                        <li>The robot is simplified, usually to a point or a disk. Kinematics and
                            dynamics are mostly left to other stages. Hybrid A* and the kinodynamic
                            planners are exceptions.</li>
                    </ul>
                </>}
                ko={<>
                    <p>
                        환경 지도와 시작 상태 <InlineMath math="s"/>, 목표 상태{" "}
                        <InlineMath math="g"/>가 주어졌을 때, <InlineMath math="s"/>에서{" "}
                        <InlineMath math="g"/>로 가는 충돌 없는 경로를 찾는다. 가능하면 길이 같은
                        비용을 최소화하고, 최적성이나 suboptimality bound를 보장하면 더 좋다. 스택의
                        뒷단과 구분되는 가정이 세 가지 있다:
                    </p>
                    <ul>
                        <li>지도를 <strong>미리 알고 있다</strong>. 지도는 occupancy grid, graph, 기하
                            장애물 리스트 등으로 주어진다. 지도 없이 출발하는 D* Lite와 AD*는
                            예외다.</li>
                        <li><strong>움직이기 전에</strong> 계획한다. 그래서 밀리초에서 초 단위의
                            시간을 쓸 수 있다.</li>
                        <li>로봇을 단순화한다. 보통 점이나 원판으로 취급하고, kinematics와 dynamics는 대개
                            다른 단계에서 다룬다. Hybrid A*와 kinodynamic 계열은 예외다.</li>
                    </ul>
                </>}
            />
            <T
                en={<>
                    <p>
                        <strong>Formal statement.</strong> The set of all positions or poses of the
                        robot is its <em>configuration space</em> <InlineMath math="\mathcal{C}"/>.
                        For a robot that is a disk moving in the plane, a configuration is the
                        position of its centre. For a car it is <InlineMath math="(x, y, \theta)"/>.
                        The configurations at which the robot touches an obstacle form{" "}
                        <InlineMath math="\mathcal{C}_{\text{obs}}"/>, and the rest is the free
                        space <InlineMath math="\mathcal{C}_{\text{free}}"/>. In this space the
                        robot is a single point, whatever its shape (Lozano-Pérez, 1983). Global
                        planning then asks for a curve:
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>형식적인 정의.</strong> 로봇이 가질 수 있는 모든 위치 또는 pose의 집합을 <em>configuration
                        space</em> <InlineMath math="\mathcal{C}"/>라 한다. 평면에서 움직이는 원판형 로봇의
                        configuration은 중심의 위치이고, 자동차의 configuration은{" "}
                        <InlineMath math="(x, y, \theta)"/>다. 로봇이 장애물에 닿는 configuration의 집합이{" "}
                        <InlineMath math="\mathcal{C}_{\text{obs}}"/>, 나머지가 free space{" "}
                        <InlineMath math="\mathcal{C}_{\text{free}}"/>다. 이 공간에서 로봇은 모양과 상관없이 점 하나가
                        된다(Lozano-Pérez, 1983). global planning은 다음과 같은 곡선을 구하는 문제다.
                    </p>
                </>}
            />
            <BlockMath math="\begin{gathered} \min_{\sigma} \; \int_0^1 \mathit{cost}(\sigma(\tau))\, \lVert \dot\sigma(\tau) \rVert\, d\tau \\[6pt] \text{subject to} \quad \sigma(0) = s,\;\; \sigma(1) = g,\;\; \sigma(\tau) \in \mathcal{C}_{\text{free}} \;\;\forall \tau \in [0, 1] \end{gathered}"/>
            <Terms items={[
                ["\\sigma", <T en={<>path, a continuous curve <InlineMath math="\sigma : [0, 1] \to \mathcal{C}_{\text{free}}"/></>} ko={<>경로. 연속 곡선 <InlineMath math="\sigma : [0, 1] \to \mathcal{C}_{\text{free}}"/>다</>}/>],
                ["\\tau", t("parameter along the path. It is not time, and the path carries no speed", "경로를 따라가는 parameter. 시간이 아니며, 경로에는 속도 정보가 없다")],
                ["\\mathit{cost}", t("non-negative cost per unit length. If it is 1 everywhere, the integral is the length of the path", "단위 길이당 비용이며 음수가 아니다. 어디서나 1이면 적분값은 경로의 길이다")],
                ["s,\\ g", t("start and goal configurations", "시작과 목표의 configuration")],
                ["\\mathcal{C}_{\\text{free}}", t("configurations at which the robot touches no obstacle", "로봇이 장애물에 닿지 않는 configuration의 집합")],
            ]}/>
            <T
                en={<>
                    <p>
                        <strong>Inflation.</strong> For a disk of radius <InlineMath math="r"/>, a
                        centre position is free if its distance to every obstacle exceeds{" "}
                        <InlineMath math="r"/>. <InlineMath math="\mathcal{C}_{\text{obs}}"/> is
                        therefore the set of obstacles enlarged by <InlineMath math="r"/>, and on a
                        grid map this enlargement is called inflation. For example, a robot of
                        radius 0.25 m in a corridor 0.80 m wide leaves the centre a strip of{" "}
                        <InlineMath math="0.80 - 2 \cdot 0.25 = 0.30"/> m, which is 6 cells at a
                        resolution of 5 cm. If the corridor is only 0.52 m wide, the strip measures
                        2 cm. It is smaller than a cell, and the corridor can appear closed on the
                        grid although the robot fits. The planners on the following pages treat the
                        robot as a point and assume that the map has been inflated. Hybrid A* checks
                        a footprint explicitly.
                    </p>
                    <p>
                        <strong>What a planner may guarantee.</strong> The following terms are used
                        throughout the section.
                    </p>
                    <ul>
                        <li>
                            <em>Complete</em>: the planner returns a path in finite time if one
                            exists, and reports failure otherwise.
                        </li>
                        <li>
                            <em>Resolution complete</em>: the same holds provided that the
                            discretisation is fine enough.
                        </li>
                        <li>
                            <em>Probabilistically complete</em>: if a path with some clearance
                            exists, the probability of finding one tends to 1 as the number of
                            samples grows. Failure can never be reported with certainty.
                        </li>
                        <li>
                            <em>Optimal</em> and <em>bounded suboptimal</em>: the returned cost
                            equals the minimum <InlineMath math="C^*"/>, or is at most{" "}
                            <InlineMath math="\varepsilon C^*"/> for a known{" "}
                            <InlineMath math="\varepsilon \ge 1"/>.
                        </li>
                        <li>
                            <em>Asymptotically optimal</em>: the cost converges to the minimum with
                            probability 1 as the number of samples grows.
                        </li>
                    </ul>
                    <p>
                        <strong>Why there is no single best method.</strong> The general problem,
                        with many degrees of freedom, is PSPACE-hard (Reif, 1979), so no known
                        algorithm is exact, general, and fast in high dimensions. Each family below
                        gives up one of these properties. In the plane the shortest path among
                        polygons can be computed exactly and efficiently, and the visibility graph
                        and Anya pages show how.
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>Inflation.</strong> 반지름이 <InlineMath math="r"/>인 원판형 로봇은 중심에서 모든
                        장애물까지의 거리가 <InlineMath math="r"/>보다 크면 충돌하지 않는다. 따라서{" "}
                        <InlineMath math="\mathcal{C}_{\text{obs}}"/>는 장애물을 <InlineMath math="r"/>만큼
                        키운 집합이고, grid 지도에서 이렇게 키우는 일을 inflation이라 한다. 예를 들어 반지름 0.25 m인 로봇이 폭 0.80
                        m인 복도를 지나면 중심이 있을 수 있는 띠의 폭은 <InlineMath math="0.80 - 2 \cdot 0.25 = 0.30"/>{" "}
                        m이고, 5 cm 해상도에서 셀 6개다. 복도의 폭이 0.52 m라면 띠의 폭은 2 cm다. 셀보다 작으므로 로봇이 지나갈 수 있는데도
                        grid에서는 막힌 것으로 나타날 수 있다. 이어지는 페이지의 planner는 로봇을 점으로 취급하고 지도가 이미 inflation
                        되었다고 가정한다. Hybrid A*는 footprint를 직접 검사한다.
                    </p>
                    <p>
                        <strong>planner가 보장하는 성질.</strong> 이 섹션에서는 다음 용어를 쓴다.
                    </p>
                    <ul>
                        <li>
                            <em>complete</em>: 경로가 있으면 유한한 시간 안에 반환하고, 없으면 없다고 보고한다.
                        </li>
                        <li>
                            <em>resolution complete</em>: 이산화가 충분히 촘촘할 때 위 성질이 성립한다.
                        </li>
                        <li>
                            <em>probabilistically complete</em>: 장애물과 어느 정도 떨어진 경로가 있으면, sample 수가
                            늘어날수록 경로를 찾을 확률이 1에 가까워진다. 경로가 없다고 확정할 수는 없다.
                        </li>
                        <li>
                            <em>optimal</em>과 <em>bounded suboptimal</em>: 반환한 비용이 최솟값{" "}
                            <InlineMath math="C^*"/>와 같거나, 알려진{" "}
                            <InlineMath math="\varepsilon \ge 1"/>에 대해{" "}
                            <InlineMath math="\varepsilon C^*"/> 이하다.
                        </li>
                        <li>
                            <em>asymptotically optimal</em>: sample 수가 늘어날수록 비용이 확률 1로 최솟값에 수렴한다.
                        </li>
                    </ul>
                    <p>
                        <strong>가장 좋은 방법 하나가 없는 이유.</strong> 자유도가 많은 일반적인 문제는 PSPACE-hard다(Reif,
                        1979). 정확하고 일반적이면서 고차원에서 빠른 알고리즘은 알려져 있지 않다. 아래의 각 계열은 이 성질 중 하나를 포기한다. 평면에서
                        다각형 사이의 최단 경로는 정확하고 효율적으로 구할 수 있고, 그 방법은 visibility graph와 Anya 페이지에서 다룬다.
                    </p>
                </>}
            />

            <h2>{t("Where It Sits in the Navigation Stack", "Navigation Stack에서의 위치")}</h2>
            <StackDiagram/>
            <T
                en={<p>
                    The global planner takes the map and produces a path. The local planner takes
                    that path and produces velocity commands, reacting to obstacles that are not on
                    the map. The global planner runs rarely, so it can take its time and consider the
                    whole map. The local planner runs every control cycle, so it has to be fast and
                    looks only at the robot's surroundings. When the environment changes and the path
                    is no longer valid, the global planner replans. Incremental algorithms (LPA*, D*
                    Lite, AD*) reduce the cost of that replanning.
                </p>}
                ko={<p>
                    Global planner는 지도를 받아 경로를 만든다. local planner는 그 경로를 받아 속도
                    명령을 만들고, 지도에 없던 장애물에 반응한다. global planner는 가끔 실행되므로
                    시간을 들여 지도 전체를 살펴도 된다. local planner는 매 제어 주기마다 실행되므로
                    빨라야 하고, 로봇 주변만 본다. 환경이 변해 경로를 쓸 수 없게 되면 global
                    planner가 다시 계획한다. incremental 계열(LPA*, D* Lite, AD*)은 이 replanning의
                    비용을 줄이는 알고리즘이다.
                </p>}
            />
            <T
                en={<>
                    <p>
                        <strong>Rates.</strong> The difference in rate explains the division of
                        labour. A robot that drives at 1 m/s and replans once per second has moved 1
                        m by the time the next global path arrives. An obstacle that appears 0.5 m
                        ahead has to be handled by the local planner, which typically runs at 10–20
                        Hz and therefore reacts within 5–10 cm of travel. In the other direction, a
                        local planner that sees only a few metres cannot recognise a dead end that
                        is deeper than its window, and it needs the global path to avoid entering
                        one.
                    </p>
                    <p>
                        <strong>The interface.</strong> The global planner passes on a sequence of
                        positions and no velocities. The local planner decides how closely to follow
                        it. Two properties of the path matter to the tracker: its distance from
                        obstacles, since tracking errors use up the clearance, and its curvature,
                        since a path with sharp corners cannot be followed at speed. Paths from grid
                        search usually need inflation costs for the first and smoothing for the
                        second.
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>주기.</strong> 역할을 나누는 이유는 주기의 차이에 있다. 1 m/s로 달리면서 1초에 한 번 다시 계획하는 로봇은
                        다음 global path가 나올 때까지 1 m를 움직인다. 0.5 m 앞에 나타난 장애물은 local planner가 처리해야 한다.
                        local planner는 보통 10–20 Hz로 실행되므로 5–10 cm를 움직이기 전에 반응한다. 반대로 몇 m 앞만 보는 local
                        planner는 자기 창보다 깊은 막다른 곳을 알아볼 수 없다. 그런 곳에 들어가지 않으려면 global path가 필요하다.
                    </p>
                    <p>
                        <strong>인터페이스.</strong> global planner가 넘기는 것은 위치의 나열이고 속도는 들어 있지 않다. 얼마나
                        가깝게 따라갈지는 local planner가 정한다. 추종하는 쪽에서 중요한 경로의 성질은 두 가지다. 추종 오차만큼 여유 거리가
                        줄어들므로 장애물과의 거리가 중요하고, 급하게 꺾이는 경로는 빠르게 따라갈 수 없으므로 곡률이 중요하다. grid 탐색으로 얻은 경로에는
                        보통 앞의 문제를 위해 inflation 비용을, 뒤의 문제를 위해 smoothing을 더한다.
                    </p>
                </>}
            />

            <h2>{t("Two Families: Search and Sampling", "두 계열: Search와 Sampling")}</h2>
            <T
                en={<>
                    <p>
                        The space of positions is continuous, so it cannot be enumerated. The two
                        families in this section handle this in different ways:
                    </p>
                    <ul>
                        <li>
                            <strong>Graph search</strong> discretizes the space first, as a grid or a
                            graph, and then searches it systematically. It is complete, and can be
                            optimal, on that graph. The quality of the answer depends on the resolution,
                            and the size of a grid grows exponentially with the dimension.
                        </li>
                        <li>
                            <strong>Sampling</strong> keeps the space continuous, draws random samples
                            from it, and connects them into trees (RRT family) or roadmaps (PRM
                            family). The guarantees weaken to <em>probabilistic</em> completeness and{" "}
                            <em>asymptotic</em> optimality, but the approach extends to high-dimensional
                            spaces and complex constraints that grids cannot handle.
                        </li>
                    </ul>
                </>}
                ko={<>
                    <p>
                        위치 공간은 연속이라 모든 위치를 하나씩 살펴볼 수 없다. 이 섹션의 두 계열은 이
                        문제를 서로 다르게 다룬다:
                    </p>
                    <ul>
                        <li>
                            <strong>Graph search</strong>는 공간을 먼저 grid나 그래프로 이산화한 뒤
                            체계적으로 탐색한다. 그 그래프 위에서는 complete하고, 최적성도 보장할 수
                            있다. 대신 답의 품질이 해상도에 좌우되고, grid의 크기는 차원에 따라
                            지수적으로 커진다.
                        </li>
                        <li>
                            <strong>Sampling</strong>은 공간을 연속인 채로 두고 무작위 sample을 뽑아
                            트리(RRT 계열)나 roadmap(PRM 계열)으로 잇는다. 보장은{" "}
                            <em>probabilistic</em> completeness와 <em>asymptotic</em> optimality로 약해지지만, grid로는
                            감당할 수 없는 고차원 공간과 복잡한 제약에도 쓸 수 있다.
                        </li>
                    </ul>
                </>}
            />
            <DiscretizeVsSample/>
            <table>
                <thead>
                <tr>
                    <th></th>
                    <th>Graph Search</th>
                    <th>Sampling</th>
                </tr>
                </thead>
                <tbody>
                <tr>
                    <td>{t("space", "공간")}</td>
                    <td>{t("discretized (grid/graph)", "이산화 (grid/graph)")}</td>
                    <td>{t("continuous", "연속")}</td>
                </tr>
                <tr>
                    <td>{t("completeness", "completeness")}</td>
                    <td>{t("complete (on the graph)", "complete (그래프 위에서)")}</td>
                    <td>{t("probabilistically complete", "probabilistically complete")}</td>
                </tr>
                <tr>
                    <td>{t("optimality", "최적성")}</td>
                    <td>{t("optimal (A*, admissible h)", "최적 (A*, admissible h)")}</td>
                    <td>{t("asymptotically optimal (RRT*, BIT*)", "asymptotically optimal (RRT*, BIT*)")}</td>
                </tr>
                <tr>
                    <td>{t("hard cases", "어려운 경우")}</td>
                    <td>{t("large maps, high dimensions", "큰 맵, 높은 차원")}</td>
                    <td>{t("narrow passages", "좁은 통로")}</td>
                </tr>
                <tr>
                    <td>{t("representative", "대표 알고리즘")}</td>
                    <td>Dijkstra, A*, D* Lite, Theta*, JPS</td>
                    <td>RRT, RRT*, PRM, Informed RRT*, BIT*</td>
                </tr>
                </tbody>
            </table>

            <T
                en={<p>
                    The demo below gives A* and RRT* the same map, start, and goal. A* expands cells
                    outward from the start in order of estimated cost and returns the optimal path on
                    the grid. RRT* does not use a grid. It grows a tree through random samples and
                    keeps improving the path after a branch first reaches the goal. Compare which
                    parts of the space each one explores.
                </p>}
                ko={<p>
                    아래 demo에서는 A*와 RRT*가 같은 맵에서 같은 시작점과 목표로 경로를 찾는다. A*는
                    시작점에서부터 추정 비용이 작은 순서로 셀을 확장하고, grid 위의 최적 경로를
                    찾는다. RRT*는 grid를 쓰지 않는다. 무작위 sample로 트리를 키우고, 가지가 목표에
                    닿은 뒤에도 경로를 계속 개선한다. 각각 공간의 어느 부분을 탐색하는지 비교할 수 있다.
                </p>}
            />
            <SearchVsSampleLive/>
            <T
                en={<>
                    <p>
                        <strong>Measured on the benchmark maps.</strong> Both planners of the
                        repository were run on two maps of 10 m × 10 m, stored as 20 × 20 cells of
                        0.5 m. A* is deterministic. RRT* was run 20 times each with 500 and
                        2,000 iterations and 5 times with 8,000, with a different random sequence in
                        every run. The table gives the smallest and largest length in metres of the
                        paths found, and the number of runs that found none.
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>벤치마크 맵에서 측정한 결과.</strong> 저장소의 두 planner를 10 m × 10 m 맵 두 개에서 실행했다.
                        맵은 0.5 m 셀 20 × 20개로 저장되어 있다. A*는 결과가 항상 같다. RRT*는 매번 다른
                        난수열로 500회와 2,000회 반복은 20번씩, 8,000회 반복은 5번 실행했다. 표에는 찾은 경로 길이의 최솟값과
                        최댓값을 m 단위로 적고, 경로를 찾지 못한 실행의 수를 함께 적었다.
                    </p>
                </>}
            />
            <table>
                <thead>
                <tr><th>{t("map", "맵")}</th><th>A*</th><th>{t("RRT*, 500 iterations", "RRT*, 500회")}</th><th>{t("RRT*, 2,000 iterations", "RRT*, 2,000회")}</th><th>{t("RRT*, 8,000 iterations", "RRT*, 8,000회")}</th><th>{t("shortest path (Anya)", "최단 경로 (Anya)")}</th></tr>
                </thead>
                <tbody>
                <tr><td>open01</td><td>12.61</td><td>12.07–12.39</td><td>12.05–12.07</td><td>12.05</td><td>12.05</td></tr>
                <tr><td>maze01</td><td>14.36</td><td>{t("13.54–14.06, 6 of 20 failed", "13.54–14.06, 20번 중 6번 실패")}</td><td>{t("13.48–13.72, 1 of 20 failed", "13.48–13.72, 20번 중 1번 실패")}</td><td>13.44–13.48</td><td>13.40</td></tr>
                </tbody>
            </table>
            <T
                en={<>
                    <p>
                        The grid path keeps its error of 5–7% however long the search runs, because
                        the error lies in the graph. The RRT* path varies between runs and
                        approaches the shortest path as samples are added. The failed runs on maze01
                        show what probabilistic completeness means: a path exists, and a finite
                        number of samples may still miss it. A* finds its path on every run after
                        expanding 71 and 108 cells. In two dimensions the grid is therefore a
                        reliable choice at low cost, and RRT* gives the shorter path when it
                        succeeds. The main advantage of sampling appears when the dimension grows.
                    </p>
                </>}
                ko={<>
                    <p>
                        grid 경로의 5–7% 오차는 탐색을 오래 해도 그대로다. 오차가 그래프에 있기 때문이다. RRT* 경로는 실행할 때마다 다르고,
                        sample을 늘릴수록 최단 경로에 가까워진다. maze01에서 실패한 실행은 probabilistic completeness의 의미를 보여
                        준다. 경로가 있어도 유한한 수의 sample로는 찾지 못할 수 있다. A*는 셀 71개와 108개를 확장해 언제나 경로를
                        찾는다. 따라서 2차원에서는 grid가 적은 비용으로 확실하게 경로를 내고, RRT*는 성공하면 더 짧은 경로를 낸다.
                        sampling의 주된 이점은 차원이 커질 때 나타난다.
                    </p>
                </>}
            />

            <h2>{t("Suggested Reading Order", "권장 읽기 순서")}</h2>
            <T
                en={<>
                    <p>
                        Later pages assume the earlier ones, and the sidebar follows the same order.
                    </p>
                    <p>
                        In graph search, <strong>BFS → Dijkstra → A*</strong> introduces costs and
                        heuristics. <strong>JPS</strong> uses grid symmetry to go faster. The any-angle
                        methods (<strong>Theta* → Lazy Theta* → Visibility A* → Anya</strong>) remove
                        the 45° turns that a grid imposes. The incremental and anytime variants
                        (<strong>LPA* → D* Lite → ARA* → AD*</strong>) handle changing maps and limited
                        planning time. <strong>Hybrid A*</strong> adds vehicle kinematics.
                    </p>
                    <p>
                        In sampling, <strong>PRM → PRM*</strong> builds roadmaps and <strong>RRT →
                        RRT-Connect</strong> grows trees. <strong>RRT* → Informed RRT* →
                        Fast-RRT</strong> improves path quality and convergence. The batch family
                        (<strong>FMT* → BIT* → ABIT* → AIT* → EIT* → FCIT*</strong>) processes samples
                        in batches and orders the search over them. The kinodynamic planners
                        (<strong>SST → Kinodynamic RRT* → LQR-RRT*</strong>) take the robot's dynamics
                        into account.
                    </p>
                </>}
                ko={<>
                    <p>
                        뒤 페이지는 앞 페이지의 내용을 전제로 하고, 사이드바도 같은 순서다.
                    </p>
                    <p>
                        graph search에서는 <strong>BFS → Dijkstra → A*</strong>로 비용과 heuristic을
                        익힌다. <strong>JPS</strong>는 grid의 대칭성을 이용해 속도를 높인다. any-angle
                        계열(<strong>Theta* → Lazy Theta* → Visibility A* → Anya</strong>)은 grid
                        때문에 생기는 45° 꺾임을 없앤다. incremental·anytime 계열(<strong>LPA* → D*
                        Lite → ARA* → AD*</strong>)은 지도가 바뀌거나 계획 시간이 부족한 상황을
                        다룬다. <strong>Hybrid A*</strong>는 차량 kinematics를 더한다.
                    </p>
                    <p>
                        sampling에서는 <strong>PRM → PRM*</strong>가 roadmap을 만들고, <strong>RRT →
                        RRT-Connect</strong>가 트리를 키운다. <strong>RRT* → Informed RRT* →
                        Fast-RRT</strong>는 경로 품질과 수렴 속도를 개선한다. batch
                        계열(<strong>FMT* → BIT* → ABIT* → AIT* → EIT* → FCIT*</strong>)은 sample을
                        묶음으로 뽑아 놓고 탐색 순서를 정한다. kinodynamic 계열(<strong>SST →
                        Kinodynamic RRT* → LQR-RRT*</strong>)은 로봇의 dynamics를 고려한다.
                    </p>
                </>}
            />

            <h2>References</h2>
            <ol>
                <li>
                    T. Lozano-Pérez,{" "}
                    <a href="https://doi.org/10.1109/TC.1983.1676196" target="_blank"
                       rel="noopener noreferrer">
                        <em>Spatial Planning: A Configuration Space Approach</em>
                    </a>,
                    IEEE Transactions on Computers, C-32(2):108–120, 1983.
                </li>
                <li>
                    J. H. Reif,{" "}
                    <a href="https://doi.org/10.1109/SFCS.1979.10" target="_blank"
                       rel="noopener noreferrer">
                        <em>Complexity of the Mover's Problem and Generalizations</em>
                    </a>,
                    IEEE Symposium on Foundations of Computer Science (FOCS), pp. 421–427, 1979.
                </li>
                <li>
                    S. Karaman, E. Frazzoli,{" "}
                    <a href="https://doi.org/10.1177/0278364911406761" target="_blank"
                       rel="noopener noreferrer">
                        <em>Sampling-based Algorithms for Optimal Motion Planning</em>
                    </a>,
                    International Journal of Robotics Research, 2011.
                </li>
            </ol>
        </>
    )
}

export default GlobalPlanning
